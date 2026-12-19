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

"""Behavior checks for the privileged withdrawal teacher."""

from motion_relabel import withdrawal
import numpy as np


def test_withdrawal_changes_only_vertical_motion_after_opening() -> None:
    base = np.full((4, 7), 0.125)
    geometry = np.zeros((4, 12))
    geometry[2, 11] = 0.23 / 0.25
    geometry[3, 11] = 0.27 / 0.25

    result = withdrawal(np.array(["release", "clear", "clear", "retract"]), geometry, base)

    expected = base.copy()
    expected[1:, 2] = np.tanh([0.23 / 0.04, 0.0, -1.0])
    np.testing.assert_allclose(result, expected, atol=1e-14)
    np.testing.assert_array_equal(base, np.full((4, 7), 0.125))


def test_bottle_falling_without_hand_motion_does_not_change_withdrawal() -> None:
    geometry = np.zeros((2, 12))
    geometry[:, 11] = [0.20 / 0.25, 0.10 / 0.25]
    geometry[1, 2] = 0.10 / 0.05

    result = withdrawal(np.array(["clear", "clear"]), geometry, np.zeros((2, 7)))

    np.testing.assert_allclose(result[:, 2], np.tanh([0.75, 0.75]))
