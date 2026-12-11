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

"""Bounded PD representation preserves torque without relaxing command limits."""

import numpy as np
import pytest

from dimos.robot.unitree.g1.policy_commands import bounded_pd_position


def test_bounded_setpoints_preserve_torque_at_different_measured_positions():
    position = np.array([-0.74, 0.9, 0.2])
    stiffness = np.array([40.0, 20.0, 10.0])
    feedforward = np.array([1.0, -2.0, 0.0])
    bounds = np.array([[-0.52, 0.52], [-0.5, 0.5], [-1.0, 1.0]])
    efforts = np.tile([-15.0, 15.0], (3, 1))

    target, effort = bounded_pd_position(position, stiffness, feedforward, bounds, efforts)

    np.testing.assert_array_equal(target, [-0.52, 0.5, 0.2])
    np.testing.assert_allclose(effort, [-7.8, 6.0, 0.0], atol=1e-14)
    for measured in (np.zeros(3), np.array([-0.346, 0.1, -0.5])):
        np.testing.assert_allclose(
            stiffness * (target - measured) + effort,
            stiffness * (position - measured) + feedforward,
            atol=1e-14,
        )
    np.testing.assert_array_equal(position, [-0.74, 0.9, 0.2])


def test_unrepresentable_pd_command_rejects_instead_of_saturating_effort():
    with pytest.raises(ValueError, match="feed-forward effort exceeds"):
        bounded_pd_position(
            np.array([-0.74]),
            np.array([40.0]),
            np.zeros(1),
            np.array([[-0.52, 0.52]]),
            np.array([[-5.0, 5.0]]),
        )


@pytest.mark.parametrize("position", [np.array([np.nan]), np.array([[0.0]])])
def test_invalid_command_cannot_bypass_bounds(position):
    with pytest.raises(ValueError, match="matching finite arrays"):
        bounded_pd_position(
            position, np.ones(1), np.zeros(1), np.array([[-1.0, 1.0]]), np.array([[-5.0, 5.0]])
        )
