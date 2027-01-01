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

"""Simulated lidar returns: a scan pattern's directions cast into a scene with a return model."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.simulation.sensors.constants import DATASHEET_REFLECTIVITY


class Raycaster(Protocol):
    def cast(
        self, origin: NDArray[np.float64], directions: NDArray[np.float64], max_range: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Distance and hit normal per world-frame unit direction. Distance is negative on a miss."""
        ...


class ScanPattern(Protocol):
    @property
    def point_rate(self) -> float: ...

    def directions(self, k0: int, n: int) -> NDArray[np.float64]:
        """Unit sensor-frame directions of global point indices k0 .. k0 + n."""
        ...


@dataclass(frozen=True)
class ReturnModel:
    """Range limits, range noise and grazing dropout of a lidar."""

    blind_range: float
    # The farthest return on any target (m).
    max_range: float
    noise_floor_m: float
    noise_per_m: float
    incidence_exponent: float
    incidence_deg: tuple[float, ...]
    incidence_p_return: tuple[float, ...]
    # The grazing incidence cosine below which the range noise stops growing (it would grow without bound at 90 degrees); raise it to calm grazing returns.
    min_cos_incidence: float = 0.05
    # The detection range (m) on a target of reference_reflectivity; None: every target is seen out to max_range.
    reference_range_m: float | None = None
    reference_reflectivity: float = DATASHEET_REFLECTIVITY
    # The reflectivity of a surface the scene gives none: by default the datasheet's target.
    default_reflectivity: float = DATASHEET_REFLECTIVITY

    def detection_range(self, reflectivity: float | NDArray[np.float64]) -> NDArray[np.float64]:
        """How far a target of ``reflectivity`` returns: received power goes as reflectivity / range^2, so the range as sqrt(reflectivity), up to max_range."""
        if self.reference_range_m is None:
            return np.full(np.shape(reflectivity), self.max_range)
        scaled = self.reference_range_m * np.sqrt(
            np.asarray(reflectivity, dtype=float) / self.reference_reflectivity
        )
        return np.minimum(scaled, self.max_range)


@dataclass(frozen=True)
class OcclusionMap:
    """Per sensor-frame direction probability that the mount blocks the ray, on 1 degree cells."""

    probability: NDArray[np.float32]
    az0: float
    el0: float

    @classmethod
    def load(cls, path: str | Path) -> OcclusionMap:
        archive = np.load(path)
        return cls(
            archive["probability"], float(archive["az_edges"][0]), float(archive["el_edges"][0])
        )

    def lookup(self, directions: NDArray[np.float64]) -> NDArray[np.float32]:
        az = np.degrees(np.arctan2(directions[:, 1], directions[:, 0]))
        el = np.degrees(np.arcsin(np.clip(directions[:, 2], -1.0, 1.0)))
        rows, cols = self.probability.shape
        i = np.clip((el - self.el0).astype(int), 0, rows - 1)
        j = np.clip((az - self.az0).astype(int), 0, cols - 1)
        p: NDArray[np.float32] = self.probability[i, j]
        return p


@dataclass
class SimLidar:
    raycaster: Raycaster
    pattern: ScanPattern
    seed: int
    returns: ReturnModel
    occlusion: OcclusionMap | None = None
    lens_height: float = 0.0

    def __post_init__(self) -> None:
        self._rng = np.random.default_rng(self.seed)
        self._k = int(self._rng.integers(0, 2**31))
        self._p_knots = np.asarray(self.returns.incidence_deg)
        self._p_return = np.asarray(self.returns.incidence_p_return)

    def cast(
        self,
        origin: NDArray[np.float64],
        world_from_sensor: NDArray[np.float64],
        n: int,
        keep_every: int = 1,
    ) -> NDArray[np.float32]:
        """Every keep_every-th of the pattern's next n points cast, as sensor-frame returns."""
        rm = self.returns
        dirs = self.pattern.directions(self._k, n)[-self._k % keep_every :: keep_every]
        self._k += n
        n = len(dirs)
        world_dirs = dirs @ world_from_sensor.T
        lens = np.array([0.0, 0.0, self.lens_height])
        dist, normals = self.raycaster.cast(
            origin + world_from_sensor @ lens, world_dirs, rm.max_range
        )
        keep = (dist > rm.blind_range) & (dist <= rm.detection_range(rm.default_reflectivity))
        if self.occlusion is not None:
            keep &= self._rng.random(n) >= self.occlusion.lookup(dirs)
        cos_inc = np.abs(np.einsum("ij,ij->i", world_dirs, normals))
        incidence = np.degrees(np.arccos(np.clip(cos_inc, 0.0, 1.0)))
        keep &= self._rng.random(n) < np.interp(incidence, self._p_knots, self._p_return)
        sigma = (
            np.hypot(rm.noise_floor_m, rm.noise_per_m * dist)
            / np.maximum(cos_inc, rm.min_cos_incidence) ** rm.incidence_exponent
        )
        ranges = dist[keep] + self._rng.standard_normal(int(keep.sum())) * sigma[keep]
        points: NDArray[np.float32] = (dirs[keep] * ranges[:, None] + lens).astype(np.float32)
        return points
