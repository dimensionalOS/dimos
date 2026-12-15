# Copyright 2026 Dimensional Inc.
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

"""Action-chunk polynomial smoothing and acceleration safety filtering for policy serving."""

from __future__ import annotations

from collections.abc import Sequence
import math
from typing import Literal

import numpy as np
from numpy.typing import NDArray

SmoothingKind = Literal["poly2", "poly3", "c1"]

SMOOTHING_POWERS: dict[SmoothingKind, tuple[int, ...]] = {
    "poly2": (1, 2),
    "poly3": (1, 2, 3),
    "c1": (2, 3),
}


def polynomial_projector(horizon: int, powers: Sequence[int]) -> NDArray[np.float64]:
    """Least-squares projection matrix onto the polynomial basis ``{step**power}``."""
    steps = np.arange(1, horizon + 1, dtype=np.float64)[:, None]
    basis = np.hstack([steps**power for power in powers])
    return basis @ np.linalg.pinv(basis)


def smooth_chunks(
    chunks: NDArray[np.float64],
    anchor: NDArray[np.float64],
    velocity: NDArray[np.float64],
    kind: SmoothingKind,
    rate: float,
) -> NDArray[np.float64]:
    """Project ``(K, E, D)`` candidate chunks onto a smooth polynomial anchored at ``anchor``."""
    steps = np.arange(1, chunks.shape[1] + 1, dtype=np.float64)[:, None]
    start = anchor + (steps * velocity / rate if kind == "c1" else 0.0)
    proj = polynomial_projector(chunks.shape[1], SMOOTHING_POWERS[kind])
    return np.asarray(start + np.einsum("ij,kjd->kid", proj, chunks - start), dtype=np.float64)


def far_outside(chunk: NDArray[np.float64], bounds: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Return boolean mask of chunk entries that are non-finite or far outside ``bounds``.

    Uses ``0.5`` (rad) tolerance for revolute/large-span joints (span > 0.5) and
    ``0.01`` (m) for prismatic/small-span gripper joints (span <= 0.5).
    """
    lo, hi = bounds[:, 0], bounds[:, 1]
    span = hi - lo
    tol = np.where(span > 0.5, 0.5, 0.01)
    return np.asarray(
        (chunk < (lo - tol)) | (chunk > (hi + tol)) | ~np.isfinite(chunk), dtype=np.bool_
    )


def constrain_chunk(
    chunk: NDArray[np.float64],
    start: NDArray[np.float64],
    bounds: NDArray[np.float64],
    max_step: NDArray[np.float64],
) -> NDArray[np.float64]:
    """Clamp each tick to joint ``bounds`` and per-tick velocity step ``max_step``."""
    lo, hi = bounds[:, 0], bounds[:, 1]
    out = np.empty_like(chunk, dtype=np.float64)
    prev = np.asarray(start, dtype=np.float64)
    for tick in range(len(chunk)):
        nxt = np.clip(chunk[tick], lo, hi)
        nxt = np.clip(nxt, prev - max_step, prev + max_step)
        nxt = np.clip(nxt, lo, hi)
        out[tick] = nxt
        prev = nxt
    return out


def acceleration_ratio(
    chunk: NDArray[np.float64],
    start: NDArray[np.float64],
    velocity: NDArray[np.float64],
    rate: float,
    accel_limits: NDArray[np.float64],
) -> float:
    """Maximum ratio of chunk discrete second-difference acceleration to ``accel_limits``."""
    vel = np.diff(np.vstack([start[None, :], chunk]), axis=0) * rate
    accel = np.diff(np.vstack([velocity[None, :], vel]), axis=0) * rate
    return float(np.max(np.abs(accel) / np.maximum(accel_limits, 1e-6)))


def pick_candidate(
    candidates: NDArray[np.float64],
    start: NDArray[np.float64],
    velocity: NDArray[np.float64],
    bounds: NDArray[np.float64],
    max_step: NDArray[np.float64],
    rate: float,
    accel_limits: NDArray[np.float64],
) -> tuple[NDArray[np.float64], float]:
    """Return the first candidate passing bounds and acceleration limits.

    If no candidate passes ``acceleration_ratio <= 1.0``, returns the least-violating
    candidate and its ratio (``> 1.0`` or ``inf``) so the caller can reject it.
    """
    worst: list[float] = []
    for cand in candidates:
        if far_outside(cand, bounds).any():
            worst.append(float("inf"))
            continue
        ratio = acceleration_ratio(
            constrain_chunk(cand, start, bounds, max_step), start, velocity, rate, accel_limits
        )
        if ratio <= 1.0 + 1e-6:
            return cand, ratio
        worst.append(ratio)
    best_idx = int(np.argmin(worst))
    return candidates[best_idx], worst[best_idx]


def select_prefetch(
    net_rtt_ms: float,
    infer_ms: float = 12.0,
    *,
    rate: float = 20.0,
    chunk: int = 8,
    execute: int = 4,
    margin_ms: float = 15.0,
) -> int:
    """Choose the smallest prefetch lead (in control ticks) that hides ``net_rtt_ms + infer_ms``.

    Clamps cleanly to ``[1, min(execute, chunk - execute)]`` so the sliced window
    ``raw[:, delay : delay + execute]`` always stays inside the model's ``chunk`` horizon.
    """
    max_prefetch = max(0, min(execute, chunk - execute))
    if max_prefetch == 0:
        return 0
    tick_ms = 1000.0 / max(rate, 1e-6)
    needed = math.ceil(max(0.0, net_rtt_ms + infer_ms + margin_ms) / tick_ms)
    return max(1, min(needed, max_prefetch))
