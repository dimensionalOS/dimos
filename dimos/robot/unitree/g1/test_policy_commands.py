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

from dimos.robot.unitree.g1.policy_commands import bounded_pd_command


def test_bounded_setpoints_preserve_torque_at_different_measured_positions():
    position = np.array([-0.74, 0.9, 0.2])
    stiffness = np.array([40.0, 20.0, 10.0])
    feedforward = np.array([1.0, -2.0, 0.0])
    bounds = np.array([[-0.52, 0.52], [-0.5, 0.5], [-1.0, 1.0]])
    efforts = np.tile([-15.0, 15.0], (3, 1))

    target, velocity, effort = bounded_pd_command(
        position,
        np.zeros(3),
        stiffness,
        np.ones(3),
        feedforward,
        bounds,
        np.tile([-30.0, 30.0], (3, 1)),
        efforts,
    )
    np.testing.assert_array_equal(velocity, np.zeros(3))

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
    with pytest.raises(ValueError, match="effort/velocity command limits"):
        bounded_pd_command(
            np.array([-0.74]),
            np.zeros(1),
            np.array([40.0]),
            np.zeros(1),
            np.zeros(1),
            np.array([[-0.52, 0.52]]),
            np.array([[-30.0, 30.0]]),
            np.array([[-5.0, 5.0]]),
        )


@pytest.mark.parametrize("position", [np.array([np.nan]), np.array([[0.0]])])
def test_invalid_command_cannot_bypass_bounds(position):
    with pytest.raises(ValueError, match="matching finite arrays"):
        bounded_pd_command(
            position,
            np.zeros(1),
            np.ones(1),
            np.ones(1),
            np.zeros(1),
            np.array([[-1.0, 1.0]]),
            np.array([[-30.0, 30.0]]),
            np.array([[-5.0, 5.0]]),
        )


@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_velocity_field_preserves_torque_when_position_and_effort_fields_are_full(sign):
    position = np.array([2.0 * sign])
    velocity = np.zeros(1)
    q, dq, tau = bounded_pd_command(
        position,
        velocity,
        np.array([40.0]),
        np.array([2.0]),
        np.zeros(1),
        np.array([[-1.0, 1.0]]),
        np.array([[-30.0, 30.0]]),
        np.array([[-5.0, 5.0]]),
    )
    np.testing.assert_array_equal(q, [sign])
    np.testing.assert_array_equal(dq, [17.5 * sign])
    np.testing.assert_array_equal(tau, [5.0 * sign])
    np.testing.assert_array_equal(position, [2.0 * sign])
    np.testing.assert_array_equal(velocity, [0.0])


def test_clipped_velocity_correction_fits_effort_without_changing_position():
    q, dq, tau = bounded_pd_command(
        np.array([0.2]),
        np.array([4.0]),
        np.array([40.0]),
        np.array([2.0]),
        np.array([1.0]),
        np.array([[-1.0, 1.0]]),
        np.array([[-3.0, 3.0]]),
        np.array([[-5.0, 5.0]]),
    )
    np.testing.assert_array_equal(q, [0.2])
    np.testing.assert_array_equal(dq, [3.0])
    np.testing.assert_array_equal(tau, [3.0])


@pytest.mark.parametrize("damping", [0.0, 0.1, 1e-310])
def test_infeasible_effort_cannot_bypass_velocity_bound(damping):
    with pytest.raises(ValueError, match="effort/velocity command limits"):
        bounded_pd_command(
            np.array([2.0]),
            np.zeros(1),
            np.array([40.0]),
            np.array([damping]),
            np.zeros(1),
            np.array([[-1.0, 1.0]]),
            np.array([[-3.0, 3.0]]),
            np.array([[-5.0, 5.0]]),
        )


@pytest.mark.parametrize(
    "damping, velocity_bounds",
    [
        (-1.0, [[-3.0, 3.0]]),
        (float("nan"), [[-3.0, 3.0]]),
        (1.0, [[3.0, -3.0]]),
        (1.0, [[-3.0, float("inf")]]),
    ],
)
def test_invalid_velocity_contract_rejects(damping, velocity_bounds):
    with pytest.raises(ValueError, match="matching finite arrays"):
        bounded_pd_command(
            np.zeros(1),
            np.zeros(1),
            np.ones(1),
            np.array([damping]),
            np.zeros(1),
            np.array([[-1.0, 1.0]]),
            np.array(velocity_bounds),
            np.array([[-5.0, 5.0]]),
        )
