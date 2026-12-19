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


"""Supervision only uses the carried object before release and the wrist afterwards."""

from __future__ import annotations

import numpy as np
from release_teacher import STEPS, Placement, align, correction


def placement(count: int, retained: bool = False) -> Placement:
    phase = np.repeat(STEPS, count)
    state = np.zeros((len(phase), 10))
    state[:, 5] = 1
    return Placement(
        "00000001",
        "demo",
        0,
        np.zeros(3),
        phase,
        np.tile(np.arange(count) / count, len(STEPS)),
        state,
        retained,
        True,
        True,
        {},
    )


def test_progress_aligns_within_each_phase() -> None:
    example = placement(2)
    demo = placement(4, retained=True)
    demo.state[:, 0] = np.arange(20)
    np.testing.assert_array_equal(align(example, demo)[:, 0], np.arange(0, 20, 2))


def test_release_moves_authority_from_bottle_to_fingers() -> None:
    ex = placement(2)
    target = ex.state.copy()
    target[:, 0] = 0.006
    target[:, 3] = 0.04
    target[:, 7] = -0.008
    target[:, 9] = 0.05
    out = correction(ex, target, 0.5)
    assert 0 < out[1, 0] < out[2, 0]
    assert out[2, 4] > 0
    assert out[4, 0] == out[3, 0]
    assert out[5, 0] > 0 > out[5, 1]
    assert out[6, 1] < out[9, 1] < 0
    np.testing.assert_array_equal(out[6:, 0], 0)
    np.testing.assert_array_equal(out[:, 5], 0)
    np.testing.assert_array_equal(out[:, 6] > 0, np.isin(ex.phase, ["release", "clear"]))
    # The result survives withdrawal. Incidental motions need no correction.
    ex.retained = True
    np.testing.assert_array_equal(correction(ex, target, 0.5), 0)


def test_departing_hand_does_not_follow_the_falling_object() -> None:
    ex = placement(3)
    target = ex.state.copy()
    ex.state[ex.phase == "clear", :3] = [0.2, 0, -0.5]
    np.testing.assert_array_equal(correction(ex, target, 0.5), 0)


def test_repeated_resets_never_straddle_the_validation_split() -> None:
    a = placement(2)
    b = placement(4, retained=True)
    b.signature = "retried"
    assert not a.validation and not b.validation
    a.group = b.group = "00000005"
    assert a.validation and b.validation
