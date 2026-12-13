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
    refine_wrist_poses,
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


@pytest.fixture
def pose_refinement():
    goal = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    reference = KeypointPoses(goal.positions.copy(), goal.orientations.copy())
    reference.orientations[:2] = Rotation.from_euler("y", 0.05).as_quat(scalar_first=True)
    measured = KeypointPoses(
        np.tile([0.02, 0, 0], (2, 1)),
        np.tile(Rotation.from_euler("z", 0.2).as_quat(scalar_first=True), (2, 1)),
    )
    return goal, reference, measured


def test_pose_refinement_applies_world_rotation_and_preserves_compensation(pose_refinement):
    goal, reference, measured = pose_refinement
    original = reference.orientations.copy()
    result = refine_wrist_poses(
        goal, reference, measured, gain=0.5, max_position_offset=0.08, max_orientation_offset=0.2
    )
    expected = Rotation.from_euler("z", -0.1) * Rotation.from_euler("y", 0.05)
    np.testing.assert_allclose(
        Rotation.from_quat(result.orientations[0], scalar_first=True).as_matrix(),
        expected.as_matrix(),
    )
    np.testing.assert_allclose(result.positions[:2], np.tile([-0.01, 0, 0], (2, 1)))
    np.testing.assert_array_equal(result.positions[2], goal.positions[2])
    np.testing.assert_array_equal(result.orientations[2], goal.orientations[2])
    np.testing.assert_array_equal(reference.orientations, original)
    held = refine_wrist_poses(
        goal,
        result,
        KeypointPoses(goal.positions[:2], -goal.orientations[:2]),
        gain=0.5,
        max_position_offset=0.08,
        max_orientation_offset=0.2,
    )
    np.testing.assert_array_equal(held.positions, result.positions)
    np.testing.assert_allclose(held.orientations, result.orientations, atol=1e-15)


def test_pose_refinement_is_invariant_to_world_coordinate_choice(pose_refinement):
    goal, reference, measured = pose_refinement
    rotation = Rotation.from_euler("xyz", [0.6, -0.9, 0.7])

    def transform(poses):
        return KeypointPoses(
            rotation.apply(poses.positions) + np.array([3, -2, 1]),
            (rotation * Rotation.from_quat(poses.orientations, scalar_first=True)).as_quat(
                scalar_first=True
            ),
        )

    kwargs = dict(gain=0.5, max_position_offset=0.08, max_orientation_offset=0.2)
    expected = transform(refine_wrist_poses(goal, reference, measured, **kwargs))
    actual = refine_wrist_poses(
        transform(goal), transform(reference), transform(measured), **kwargs
    )
    np.testing.assert_allclose(actual.positions, expected.positions, atol=1e-14)
    np.testing.assert_allclose(actual.orientations, expected.orientations, atol=1e-14)


def test_pose_refinement_rejects_cumulative_rotation_and_changed_torso(pose_refinement):
    goal, reference, measured = pose_refinement
    previous = reference.orientations.copy()
    with pytest.raises(ValueError, match="Cumulative.*orientation"):
        refine_wrist_poses(
            goal,
            reference,
            measured,
            gain=0.7,
            max_position_offset=0.08,
            max_orientation_offset=0.1,
        )
    np.testing.assert_array_equal(reference.orientations, previous)
    reference.orientations[2] = Rotation.from_euler("x", 0.001).as_quat(scalar_first=True)
    with pytest.raises(ValueError, match="torso orientation"):
        refine_wrist_poses(
            goal,
            reference,
            measured,
            gain=0.7,
            max_position_offset=0.08,
            max_orientation_offset=0.2,
        )


@pytest.mark.parametrize("bound", [0.0, float("nan"), 4.0])
def test_pose_refinement_rejects_invalid_rotation_bound(pose_refinement, bound):
    with pytest.raises(ValueError, match="Orientation correction bound"):
        refine_wrist_poses(
            *pose_refinement, gain=0.7, max_position_offset=0.08, max_orientation_offset=bound
        )


def _stance(reference: GlobalReference) -> KeypointPoses:
    held = reference.window(np.zeros(3), [0])
    stance = KeypointPoses(held.positions[0], held.orientations[0])
    stance.positions[2:4, 2] = 0.035
    return stance


@pytest.mark.parametrize(
    "command", [(0.2, 0, 0), (0, 0.2, 0), (-0.2, 0, 0), (0, 0, -0.25), (0.18, 0, 0.1)]
)
def test_steps_overlap_and_planted_ankles_stay_in_world(
    reference: GlobalReference, command: tuple[float, float, float]
) -> None:
    stance = _stance(reference)
    velocity = np.array(command, dtype=np.float64)
    offsets = [0, 1, 2, 4, 8]
    peak = np.zeros(2)
    last = None
    for _ in range(110):
        now = reference.drive(velocity, 0.02, offsets, stance=stance)
        if now.mode == "five_point":
            if last is not None and last.mode == "five_point":
                np.testing.assert_allclose(now.positions[0], last.positions[1], atol=1e-12)
                np.testing.assert_allclose(now.orientations[0], last.orientations[1], atol=1e-12)
            heels = now.positions[0, 2:4, 2]
            assert min(heels) == pytest.approx(0.035)
            peak = np.maximum(peak, heels)
        last = now
    assert min(peak) > 0.10
    assert last is not None
    before = reference.position.copy()
    described = reference.describe(stance, "episode")
    assert described["body_names"][-2:] == ["right_ankle", "left_ankle"]
    np.testing.assert_allclose(described["positions"][-2:], last.positions[0, 2:4])
    np.testing.assert_array_equal(reference.position, before)


def test_wrist_updates_during_carry_preserve_swing_and_reduce_load_sway(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    command = np.array([0.14, 0.0, 0.0])
    indices = [4, 5, 1]
    peak = 0.0
    last = None
    for _ in range(40):
        target = reference.local_positions[indices]
        target[1, 2] += 0.001
        reference.set_three_point(target, reference.local_orientations[indices])
        now = reference.drive(command, 0.02, [0, 1], stance=stance, carrying=True)
        if now.mode == "five_point":
            if last is not None:
                np.testing.assert_allclose(now.positions[0, 2:4], last.positions[1, 2:4])
            peak = max(peak, float(now.positions[0, 2:4, 2].max()))
            local = reference.window(command, [0])
            shift = now.positions[0] - local.positions[0]
            assert np.linalg.norm(shift[5]) < np.linalg.norm(shift[1])
            last = now
    assert peak > 0.10
    # Changing to a world trajectory supersedes the last walking window.
    reference.set_world_three_point(stance.positions[indices], stance.orientations[indices])
    assert reference.describe(stance, "episode")["reference_mode"] == "three_point"


def test_steady_stick_variation_preserves_both_ankle_plans(reference: GlobalReference) -> None:
    stance = _stance(reference)
    for _ in range(14):
        issued = reference.drive(np.array([0.20, 0.0, 0.0]), 0.02, [0, 1, 7], stance=stance)
    assert issued.mode == "five_point"
    stance.positions[2, 0] += 0.04
    moved = reference.drive(np.array([0.19, 0.008, 0.0]), 0.02, [0, 6], stance=stance)
    assert moved.mode == "five_point"
    np.testing.assert_allclose(moved.positions[:, 2:4], issued.positions[[1, 2], 2:4])
    np.testing.assert_allclose(moved.orientations[:, 2:4], issued.orientations[[1, 2], 2:4])


def test_reversal_keeps_input_and_drops_incompatible_steps(reference: GlobalReference) -> None:
    stance = _stance(reference)
    forward = np.array([0.2, 0.0, 0.0])
    for _ in range(16):
        issued = reference.drive(forward, 0.02, [0, 3, 8], stance=stance)
    assert issued.mode == "five_point"
    original = reference.position.copy()
    # The reversal is immediate. If a foot is raised, do not latch that
    # height as a foothold even when the new direction is already steady.
    stance.positions[2, 2] += 0.045
    for tick in range(1, 33):
        previous = reference.position.copy()
        assert reference.drive(-forward, 0.02, [0, 3, 8], stance=stance).mode == "three_point"
        # Start moving in the new direction on the same tick, from zero
        # speed. Do not retain momentum from the old reference.
        assert previous[1] - reference.position[1] == pytest.approx(0.30 * tick * 0.02**2)
    np.testing.assert_allclose(reference.position, original - [0, 0.06336, 0])
    stance.positions[2, 2] = 0.035
    stance.positions[2, 1] -= 0.10
    for _ in range(3):
        changed = reference.drive(-forward, 0.02, [0, 3, 8], stance=stance)
    assert changed.mode == "five_point"
    np.testing.assert_allclose(changed.positions[0, 2:4], stance.positions[2:4])
    # A short release never reintroduces the discarded foot plan.
    reference.drive(np.zeros(3), 0.02, [0], stance=stance)
    for _ in range(6):
        assert reference.drive(forward, 0.02, [0], stance=stance).mode == "three_point"
    stopped = reference.position.copy()
    for _ in range(28):
        assert reference.drive(np.zeros(3), 0.02, [0], stance=stance).mode == "three_point"
    np.testing.assert_array_equal(reference.position, stopped)
    stance.positions[3, 0] += 0.04
    for _ in range(4):
        again = reference.drive(forward, 0.02, [0], stance=stance)
    assert again.mode == "five_point"
    np.testing.assert_allclose(again.positions[0, 2:4], stance.positions[2:4])


@pytest.mark.parametrize("command", [(0.02, 0, 0), (0, 0.035, -0.08)])
def test_small_inputs_keep_original_integration(
    reference: GlobalReference, command: tuple[float, float, float]
) -> None:
    stance = _stance(reference)
    velocity = np.array(command, dtype=np.float64)
    target = reference.window(velocity, [20])
    for _ in range(20):
        issued = reference.drive(velocity, 0.02, [0], stance=stance)
        assert issued.mode == "three_point"
    np.testing.assert_allclose(issued.positions, target.positions)
    np.testing.assert_allclose(issued.orientations, target.orientations, atol=1e-12)


@pytest.mark.parametrize(
    ("command", "limit"),
    [
        ((0.2, 0.2, 0), 0.20),
        ((0.18, 0, -0.25), 0.18),
        ((0, -0.2, 0), 0.15),
        ((0.12, 0.19, 0.15), 0.15 * np.hypot(0.12, 0.19) / 0.19),
    ],
)
def test_walk_accelerates_through_a_consistent_preview_then_stops_on_release(
    reference: GlobalReference, command: tuple[float, float, float], limit: float
) -> None:
    stance = _stance(reference)
    requested = np.array(command, dtype=np.float64)
    offsets = [0, 1, 2, 4, 8]
    last = None
    for _ in range(50):
        before = reference.position.copy()
        middle = reference.rotation * Rotation.from_rotvec([0.0, 0.0, 0.01 * command[2]])
        issued = reference.drive(requested, 0.02, offsets, stance=stance)
        travel = np.linalg.norm(reference.position - before)
        direction = middle.inv().apply(reference.position - before)[:2] / travel
        np.testing.assert_allclose(
            direction, requested[:2] / np.linalg.norm(requested[:2]), atol=1e-10
        )
        if last is not None:
            np.testing.assert_allclose(issued.positions[0, 0], last.positions[1, 0], atol=1e-12)
            if last.mode == "five_point":
                assert issued.mode == "five_point"
                np.testing.assert_allclose(issued.positions[0], last.positions[1], atol=1e-12)
        else:
            assert 0 < travel < 0.001
        last = issued
    assert issued.mode == "five_point"
    assert travel / 0.02 == pytest.approx(limit, abs=1e-6)
    np.testing.assert_array_equal(requested, command)
    before = reference.position.copy()
    released = reference.drive(np.zeros(3), 0.02, offsets, stance=stance)
    assert released.mode == "three_point"
    np.testing.assert_array_equal(reference.position, before)
    np.testing.assert_allclose(released.positions[:, 0], np.tile(before, (len(offsets), 1)))


@pytest.mark.parametrize("direction", [1.0, -1.0])
def test_first_stride_keeps_the_leading_foot_planted(
    reference: GlobalReference, direction: float
) -> None:
    stance = _stance(reference)
    # This fixture faces north. Put the right ankle ahead in the commanded direction.
    stance.positions[2, 1] += 0.08 * direction
    for _ in range(17):
        step = reference.drive(np.array([0.2 * direction, 0, 0]), 0.02, [0, 8], stance=stance)
    assert step.mode == "five_point"
    np.testing.assert_allclose(step.positions[0, 2], stance.positions[2])
    assert step.positions[0, 3, 2] > 0.095


def test_free_wrists_counter_swing_then_settle_to_calibrated_pose(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    calibrated = reference.local_positions.copy()
    velocity = np.array([0.2, 0, 0])
    for _ in range(32):
        step = reference.drive(velocity, 0.02, [0, 1], stance=stance)
    rest = reference.window(np.zeros(3), [0, 1])
    offset = step.positions[0, 4:6] - rest.positions[0, 4:6]
    assert offset[0, 1] > 0.03 and offset[1, 1] < -0.03
    stopped = reference.drive(np.zeros(3), 0.02, [0, 1], stance=stance)
    assert stopped.mode == "three_point"
    np.testing.assert_allclose(stopped.positions[0, 4:6, 1], step.positions[0, 4:6, 1], atol=0.001)
    for _ in range(11):
        stopped = reference.drive(np.zeros(3), 0.02, [0, 1], stance=stance)
    np.testing.assert_allclose(stopped.positions, rest.positions)
    np.testing.assert_array_equal(reference.local_positions, calibrated)
