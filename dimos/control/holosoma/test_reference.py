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

"""World reference integration, lookahead and preservation of wrist targets."""

import importlib.util

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)

from dimos.control.holosoma.policy import KeypointPoses
from dimos.control.holosoma.reference import (
    GlobalReference,
    WorldTrajectory,
    refine_wrist_positions,
)


@pytest.fixture
def reference():
    return GlobalReference(
        KeypointPoses(
            np.array(
                [
                    [0, 0, 0],
                    [0, 0, 0.3],
                    [0, -0.1, -0.7],
                    [0, 0.1, -0.7],
                    [0.3, 0.2, 0.1],
                    [0.3, -0.2, 0.1],
                ]
            ),
            np.tile([1.0, 0, 0, 0], (6, 1)),
        ),
        np.array([2.0, 3.0, 0.8]),
        Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True),
    )


def test_body_velocity_turn_and_lookahead_preserve_world_targets(reference):
    # A quarter-circle: start heading north, drive at 1 m/s and turn 1 rad/s.
    # Radius is 1 m; root moves west by 1 m and north by 1 m.
    command = np.array([1.0, 0.0, 1.0])
    initial_local = reference.local_positions.copy()
    reference.advance(command, np.pi / 2)
    np.testing.assert_allclose(reference.position, [1.0, 4.0, 0.8], atol=1e-14)
    np.testing.assert_allclose(reference.rotation.apply([1.0, 0, 0]), [-1.0, 0, 0], atol=1e-14)
    future = reference.window(command, [0, 2, 4, 6, 8])
    np.testing.assert_allclose(future.positions[0, 4], [0.7, 3.8, 0.9], atol=1e-14)
    reference.advance(command, 0.16)
    actual = reference.window(np.zeros(3), [0])
    np.testing.assert_allclose(future.positions[-1], actual.positions[0], atol=1e-14)
    np.testing.assert_allclose(future.orientations[-1], actual.orientations[0], atol=1e-14)
    np.testing.assert_array_equal(reference.local_positions, initial_local)


def test_stopping_drive_keeps_calibrated_wrists_and_prescribed_torso(reference):
    targets = np.array([[0.4, 0.2, 0.2], [0.4, -0.2, 0.2], [0.0, 0.0, 0.3]])
    orientations = Rotation.from_euler("z", [[0.1], [-0.1], [0]]).as_quat(scalar_first=True)
    reference.set_three_point(targets, orientations)
    moving = reference.window(np.array([0.2, 0, 0]), [0])
    reference.advance(np.zeros(3), 0.5)
    held = reference.window(np.zeros(3), [0, 2, 4, 6, 8])
    np.testing.assert_allclose(held.positions, np.repeat(moving.positions, 5, axis=0))
    np.testing.assert_allclose(held.orientations, np.repeat(moving.orientations, 5, axis=0))
    np.testing.assert_array_equal(reference.local_positions[[4, 5, 1]], targets)


def test_world_targets_round_trip_without_reanchoring(reference):
    position, rotation = reference.position.copy(), reference.rotation.as_quat().copy()
    targets = np.array([[1.7, 3.2, 1.0], [1.7, 2.8, 1.0], [2, 3, 1.1]])
    quaternions = Rotation.from_euler("zyx", [[0.3, 0.1, 0.2]] * 3).as_quat(scalar_first=True)

    reference.set_world_three_point(targets, quaternions)
    held = reference.window(np.zeros(3), [0])

    np.testing.assert_allclose(held.positions[0, [4, 5, 1]], targets, atol=1e-14)
    np.testing.assert_allclose(held.orientations[0, [4, 5, 1]], quaternions, atol=1e-14)
    np.testing.assert_array_equal(reference.position, position)
    np.testing.assert_array_equal(reference.rotation.as_quat(), rotation)


def test_world_trajectory_smooth_preview_clamps_and_uses_short_rotation(reference):
    initial = reference.window(np.zeros(3), [0])
    positions = initial.positions[0, [4, 5, 1]].copy()
    positions[0, 0] += 0.2
    quaternions = initial.orientations[0, [4, 5, 1]].copy()
    quaternions[0] = -(
        Rotation.from_quat(quaternions[0], scalar_first=True) * Rotation.from_euler("z", 0.4)
    ).as_quat(scalar_first=True)
    trajectory = WorldTrajectory(
        KeypointPoses(initial.positions[0], initial.orientations[0]), positions, quaternions, 2.0
    )

    # One lookahead slot is 20 ms: 50 slots is the exact halfway pose.
    window = trajectory.window(0, [0, 25, 50, 100, 150])

    np.testing.assert_allclose(window.positions[0], initial.positions[0])
    np.testing.assert_allclose(
        window.positions[1, 4], initial.positions[0, 4] + [0.020703125, 0, 0]
    )
    np.testing.assert_allclose(window.positions[2, 4], initial.positions[0, 4] + [0.1, 0, 0])
    np.testing.assert_allclose(window.positions[3, [4, 5, 1]], positions)
    np.testing.assert_allclose(window.positions[4], window.positions[3])
    relative = Rotation.from_quat(
        initial.orientations[0, 4], scalar_first=True
    ).inv() * Rotation.from_quat(window.orientations[2, 4], scalar_first=True)
    np.testing.assert_allclose(relative.as_rotvec(), [0, 0, 0.2], atol=1e-14)
    assert trajectory.peak_linear_speed == pytest.approx(0.1875)
    assert trajectory.peak_angular_speed == pytest.approx(0.375)


@pytest.mark.parametrize("duration", [0, -1, float("nan"), float("inf")])
def test_world_trajectory_rejects_nonpositive_or_unbounded_duration(reference, duration):
    initial = reference.window(np.zeros(3), [0])
    with pytest.raises(ValueError, match="duration"):
        WorldTrajectory(
            KeypointPoses(initial.positions[0], initial.orientations[0]),
            initial.positions[0, [4, 5, 1]],
            initial.orientations[0, [4, 5, 1]],
            duration,
        )


def test_wrist_refinement_preserves_physical_goal_torso_and_world_frame():
    goal = np.array([[1.0, 2.0, 1.0], [1.0, 2.2, 1.0], [1.3, 2.1, 0.8]])
    original = goal.copy()
    measured = goal[:2] + np.array([0.02, -0.01, 0.03])
    result = refine_wrist_positions(goal, goal, measured, gain=0.7, max_offset=0.08)
    np.testing.assert_allclose(result[:2], goal[:2] - [0.014, -0.007, 0.021])
    np.testing.assert_array_equal(result[2], goal[2])
    np.testing.assert_array_equal(goal, original)
    rotation = Rotation.from_euler("zyx", [0.7, 0.4, -0.6])
    shifted = refine_wrist_positions(
        rotation.apply(goal) + np.array([2, 3, 4]),
        rotation.apply(goal) + np.array([2, 3, 4]),
        rotation.apply(measured) + np.array([2, 3, 4]),
        gain=0.7,
        max_offset=0.08,
    )
    np.testing.assert_allclose(shifted, rotation.apply(result) + np.array([2, 3, 4]))
    # Reaching the physical goal keeps the required bias instead of dropping it.
    held = refine_wrist_positions(goal, result, goal[:2], gain=0.7, max_offset=0.08)
    np.testing.assert_array_equal(held, result)


def test_refinement_bounds_cumulative_offset_without_mutating_previous_reference():
    goal = np.zeros((3, 3))
    previous = goal.copy()
    previous[:2, 0] = 0.07
    with pytest.raises(ValueError, match="Cumulative"):
        refine_wrist_positions(goal, previous, np.full((2, 3), -0.03), gain=0.7, max_offset=0.08)
    np.testing.assert_array_equal(previous[:2, 0], [0.07, 0.07])


@pytest.mark.parametrize(
    "gain,bound", [(0, 0.08), (1.1, 0.08), (float("nan"), 0.08), (0.7, 0), (0.7, float("inf"))]
)
def test_refinement_rejects_invalid_gain_or_bound(gain, bound):
    with pytest.raises(ValueError):
        refine_wrist_positions(
            np.zeros((3, 3)), np.zeros((3, 3)), np.zeros((2, 3)), gain=gain, max_offset=bound
        )


def test_refinement_rejects_invalid_feedback_and_changed_torso():
    goal = np.zeros((3, 3))
    with pytest.raises(ValueError, match="finite"):
        refine_wrist_positions(goal, goal, np.full((2, 3), np.nan), gain=0.7, max_offset=0.08)
    previous = goal.copy()
    previous[2, 0] = 0.01
    with pytest.raises(ValueError, match="torso"):
        refine_wrist_positions(goal, previous, goal[:2], gain=0.7, max_offset=0.08)
