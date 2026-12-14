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

"""Unit tests for ``dimos.inference.chunking`` polynomial smoothing and safety filtering."""

from __future__ import annotations

import numpy as np

from dimos.inference.chunking import (
    acceleration_ratio,
    constrain_chunk,
    far_outside,
    pick_candidate,
    select_prefetch,
    smooth_chunks,
)


def test_poly2_smoothing_anchors_to_current_target_and_preserves_quadratic() -> None:
    rate = 20.0
    anchor = np.array([0.2, -0.3], dtype=np.float64)
    velocity = np.array([0.1, 0.0], dtype=np.float64)
    steps = np.arange(1, 5, dtype=np.float64)[:, None]
    quad = anchor + 0.01 * steps + 0.002 * (steps**2)
    smoothed = smooth_chunks(quad[None, :, :], anchor, velocity, "poly2", rate)
    assert np.allclose(smoothed[0], quad, atol=1e-12)


def test_pick_candidate_rejects_far_outside_and_high_accel_chunks() -> None:
    rate = 20.0
    start = np.array([0.0, 0.0, 0.03], dtype=np.float64)
    velocity = np.zeros(3, dtype=np.float64)
    bounds = np.array([[-1.0, 1.0], [-1.0, 1.0], [0.0, 0.07]], dtype=np.float64)
    max_step = np.array([0.1, 0.1, 0.01], dtype=np.float64)
    accel_limits = np.array([30.0, 30.0, 5.0], dtype=np.float64)

    bad_oob = np.tile(np.array([5.0, 0.0, 0.03]), (4, 1))
    bad_jerk = np.array(
        [
            [0.09, 0.0, 0.03],
            [-0.09, 0.0, 0.03],
            [0.09, 0.0, 0.03],
            [-0.09, 0.0, 0.03],
        ],
        dtype=np.float64,
    )
    good = np.array(
        [
            [0.01, 0.0, 0.031],
            [0.02, 0.0, 0.032],
            [0.03, 0.0, 0.033],
            [0.04, 0.0, 0.034],
        ],
        dtype=np.float64,
    )

    assert far_outside(bad_oob, bounds).any()
    assert not far_outside(good, bounds).any()

    chosen, ratio = pick_candidate(
        np.stack([bad_oob, bad_jerk, good], axis=0),
        start,
        velocity,
        bounds,
        max_step,
        rate,
        accel_limits,
    )
    assert np.allclose(chosen, good)
    assert ratio <= 1.0 + 1e-6

    constrained = constrain_chunk(bad_jerk, start, bounds, max_step)
    assert acceleration_ratio(constrained, start, velocity, rate, accel_limits) > 1.0


def test_select_prefetch_adapts_from_local_to_cloud_and_respects_chunk_horizon() -> None:
    # Local / fast LAN: < 50 ms budget -> prefetch=1
    assert select_prefetch(1.0, 6.0, rate=20.0, chunk=8, execute=4) == 1
    assert select_prefetch(11.0, 12.0, rate=20.0, chunk=8, execute=4) == 1
    # Same-region cloud / Cortex (45 ms RTT + 15 ms GPU + 15 ms margin = 75 ms -> 2 ticks)
    assert select_prefetch(45.0, 15.0, rate=20.0, chunk=8, execute=4) == 2
    # Slow Wi-Fi / distant cloud (95 ms RTT + 15 ms GPU + 15 ms margin = 125 ms -> 3 ticks)
    assert select_prefetch(95.0, 15.0, rate=20.0, chunk=8, execute=4) == 3
    # Cross-region cloud (160 ms RTT) clamps cleanly to chunk - execute = 4
    assert select_prefetch(160.0, 20.0, rate=20.0, chunk=8, execute=4) == 4
    # Legacy chunk=5, execute=4 always clamps to 1 so delay + execute <= chunk
    assert select_prefetch(160.0, 20.0, rate=20.0, chunk=5, execute=4) == 1
