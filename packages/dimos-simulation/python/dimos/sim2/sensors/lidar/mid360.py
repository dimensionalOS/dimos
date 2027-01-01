# Copyright 2026-2027 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Livox Mid-360 scan pattern.

Two rotors, a fast azimuth one and a slow elevation one, feeding four channels round-robin.
Each channel's direction is a 2D Fourier series in the two rotor phases.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import ClassVar

import numpy as np
from numpy.typing import NDArray

from dimos.sim2.sensors.lidar.config import NativeBackend

POINT_RATE = 200_000.0
CHANNELS = 4


class Mid360Pattern:
    def __init__(
        self,
        freq_fast: float,
        freq_slow: float,
        order_fast: int,
        order_slow: int,
        coefs: NDArray[np.float64],
    ) -> None:
        self.freq_fast = freq_fast
        self.freq_slow = freq_slow
        self.order_fast = order_fast
        self.order_slow = order_slow
        pairs = [
            (m, q)
            for m in range(order_fast + 1)
            for q in range(-order_slow, order_slow + 1)
            if not (m == 0 and q < 0)
        ]
        columns = sum(1 if pair == (0, 0) else 2 for pair in pairs)
        if columns != coefs.shape[1]:
            raise ValueError(f"pattern has {coefs.shape[1]} coefficients, orders imply {columns}")
        self._m_idx = np.array([m for m, _ in pairs])
        self._q_idx = np.array([q + order_slow for _, q in pairs])
        folded = np.zeros((len(pairs), CHANNELS * 3), dtype=np.complex128)
        col = 0
        for p, pair in enumerate(pairs):
            for c in range(CHANNELS):
                folded[p, 3 * c : 3 * c + 3] = coefs[c, col]
            col += 1
            if pair != (0, 0):
                for c in range(CHANNELS):
                    folded[p, 3 * c : 3 * c + 3] -= 1j * coefs[c, col]
                col += 1
        self._folded = folded

    @classmethod
    def load(cls, path: str | Path) -> Mid360Pattern:
        archive = np.load(path)
        return cls(
            freq_fast=float(archive["f1"]),
            freq_slow=float(archive["f2"]),
            order_fast=int(archive["m1"]),
            order_slow=int(archive["m2"]),
            coefs=np.asarray(archive["coefs"], dtype=np.float64),
        )

    def directions(self, k0: int, n: int) -> NDArray[np.float64]:
        """Unit sensor-frame directions of global point indices k0 .. k0 + n."""
        g0 = k0 // CHANNELS
        groups = np.arange(g0, (k0 + n - 1) // CHANNELS + 1)
        t = groups / (POINT_RATE / CHANNELS)
        fast = np.exp(2j * np.pi * self.freq_fast * t)
        slow = np.exp(2j * np.pi * self.freq_slow * t)
        ones = np.ones(len(groups))
        fast_pow = np.cumprod(np.column_stack([ones, *[fast] * self.order_fast]), axis=1)
        slow_pos = np.cumprod(np.column_stack([ones, *[slow] * self.order_slow]), axis=1)
        slow_pow = np.concatenate([np.conj(slow_pos[:, :0:-1]), slow_pos], axis=1)
        harmonic = fast_pow[:, self._m_idx] * slow_pow[:, self._q_idx]
        points = (harmonic @ self._folded).real.reshape(-1, 3)
        out: NDArray[np.float64] = points[k0 - g0 * CHANNELS :][:n]
        out /= np.linalg.norm(out, axis=1, keepdims=True)
        return out


@dataclass(frozen=True)
class Mid360Scan:
    """Measured four-channel sweep, sampled at 200,000 points/s before group decimation.

    Calibration owns the Fourier fit. Range noise/dropout are separate from this
    directional pattern; no claim is made about intensity or material response.
    """

    # The non-repeating pattern casts one batch at a time, faster on Embree.
    auto_backend: ClassVar[NativeBackend] = "embree"
    calibration: Path
    downsample: int = 10

    def rays(
        self, start_ns: int, duration_ns: int
    ) -> tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.uint8]]:
        if self.downsample < 1 or start_ns < 0 or duration_ns <= 0:
            raise ValueError("positive downsample/duration and nonnegative start required")
        first = start_ns // 5000
        count = duration_ns // 5000
        if duration_ns % 5000 or count % CHANNELS:
            raise ValueError("scan must contain complete four-channel groups")
        indices = (
            np.arange(0, count, CHANNELS * self.downsample)[:, None] + np.arange(CHANNELS)
        ).ravel()
        return (
            _load_pattern(str(self.calibration)).directions(first, count)[indices],
            indices * 5000,
            ((first + indices) % CHANNELS).astype(np.uint8),
        )


@lru_cache(maxsize=4)
def _load_pattern(path: str) -> Mid360Pattern:
    return Mid360Pattern.load(path)


@dataclass(frozen=True)
class Mid360Returns:
    """Andrew's #4441 range/incidence approximation, retained from the earlier sim2.

    This is not the measured G1 firing calibration or a material reflectivity
    model. A robot-specific occlusion mask must not be applied to another mount.
    """

    noise_floor_m: float = 0.0034
    noise_per_m: float = 0.00073
    incidence_exponent: float = 0.78
    dropout: bool = True

    def measure(
        self,
        ranges: NDArray[np.float64],
        cos_incidence: NDArray[np.float64],
        rng: np.random.Generator,
    ) -> NDArray[np.float64]:
        cosine = np.clip(np.abs(cos_incidence), 0.0, 1.0)
        keep = np.isfinite(ranges) & (ranges >= 0)
        if self.dropout:
            probability = np.interp(
                np.rad2deg(np.arccos(cosine)),
                (0, 78, 79.5, 82.5, 85, 88, 90),
                (1, 1, 0.76, 0.5, 0.22, 0.08, 0),
            )
            keep &= rng.random(len(ranges)) < probability
        sigma = np.hypot(self.noise_floor_m, self.noise_per_m * ranges) / (
            np.maximum(cosine, 0.05) ** self.incidence_exponent
        )
        measured = ranges + rng.standard_normal(len(ranges)) * sigma
        return np.where(keep, measured, -1.0)
