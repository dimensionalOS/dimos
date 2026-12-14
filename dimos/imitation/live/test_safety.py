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

from __future__ import annotations

import numpy as np

from dimos.imitation.live.safety import (
    acceleration_ratio,
    constrain_chunk,
    far_outside,
    pick_candidate,
    smooth_chunks,
)


def test_poly2_avoids_c1_overshoot_when_velocity_opposes_target() -> None:
    anchor = np.array([0.0], dtype=np.float64)
    velocity = np.array([-1.0], dtype=np.float64)
    chunk = np.array([[[0.02], [0.04], [0.06], [0.08]]], dtype=np.float64)

    poly2 = smooth_chunks(chunk, anchor, velocity, "poly2", rate=20.0)
    c1 = smooth_chunks(chunk, anchor, velocity, "c1", rate=20.0)
    assert np.all(np.diff(poly2[0, :, 0]) > 0.0)
    assert c1[0, 0, 0] < 0.0


def test_constrain_far_outside_and_pick_candidate() -> None:
    bounds = np.array([[-1.0, 1.0], [-1.0, 1.0]], dtype=np.float64)
    max_step = np.array([0.1, 0.1], dtype=np.float64)
    accel_limits = np.array([50.0, 50.0], dtype=np.float64)
    start = np.array([0.0, 0.0], dtype=np.float64)
    velocity = np.array([0.0, 0.0], dtype=np.float64)

    valid_first = np.array([[0.03, 0.03], [0.06, 0.06], [0.09, 0.09], [0.12, 0.12]])
    valid_second = np.array([[0.01, 0.01], [0.02, 0.02], [0.03, 0.03], [0.04, 0.04]])
    jerky_cand = np.array([[0.09, -0.09], [-0.01, 0.01], [0.09, -0.09], [0.0, 0.0]])
    oob_cand = np.full((4, 2), 5.0)
    nan_cand = np.full((4, 2), np.nan)
    assert far_outside(oob_cand, bounds).any()
    assert far_outside(nan_cand, bounds).any()

    # Stanford pick returns the FIRST passing candidate (not argmin acceleration).
    chosen, ratio = pick_candidate(
        np.stack([oob_cand, jerky_cand, valid_first, valid_second], axis=0),
        start=start,
        velocity=velocity,
        bounds=bounds,
        max_step=max_step,
        rate=20.0,
        accel_limits=accel_limits,
    )
    np.testing.assert_allclose(chosen, valid_first, atol=1e-9)
    assert ratio <= 1.0 + 1e-6
    assert acceleration_ratio(jerky_cand, start, velocity, 20.0, accel_limits) > 1.0

    # If all candidates violate limits, ratio > 1.0 so the actor rejects it.
    _, bad_ratio = pick_candidate(
        np.stack([oob_cand, jerky_cand], axis=0),
        start=start,
        velocity=velocity,
        bounds=bounds,
        max_step=max_step,
        rate=20.0,
        accel_limits=accel_limits,
    )
    assert bad_ratio > 1.0
    clamped = constrain_chunk(oob_cand, start, bounds, max_step)
    assert np.all(clamped <= 0.4 + 1e-9)
