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
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.motion_trajectory import (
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


def test_learned_carry_conditions_steps_without_speeding_up_the_load(reference):
    command = np.array([0.13, 0.0, -0.2])
    np.testing.assert_allclose(reference.carry_planner_command(command), [0.39, 0, -0.2])
    np.testing.assert_array_equal(command, [0.13, 0.0, -0.2])
    offsets = [0, 2, 4, 6, 8]
    expected = reference.window(command, [i + 1 for i in offsets])
    now = _stance(reference)
    future = _stance(reference)
    future.positions[:] += [0.6, -0.4, 0.15]
    future.orientations[0] = Rotation.from_euler("xyz", [0.2, -0.1, np.pi]).as_quat(
        scalar_first=True
    )
    future.positions[4:] = 0  # The planner has unrelated arm swing.

    window = reference.follow_lower_body([now] + [future] * 4, command, offsets)

    assert window.mode == "five_point"
    np.testing.assert_allclose(
        window.positions[:, [0, 1, 4, 5]], expected.positions[:, [0, 1, 4, 5]]
    )
    np.testing.assert_allclose(window.orientations[:, 4:], expected.orientations[:, 4:])
    np.testing.assert_allclose(reference.position, expected.positions[0, 0])
    assert reference.describe(now, "world")["reference_mode"] == "five_point"
    stopped = reference.follow_lower_body([future] * 5, np.zeros(3), offsets)
    np.testing.assert_allclose(
        stopped.positions[:, 4:], np.repeat(window.positions[:1, 4:], 5, axis=0)
    )


def test_learned_carry_lifts_one_foot_and_transfers_weight_without_twisting_load(reference):
    now = _stance(reference)
    step = _stance(reference)
    step.positions[2, 2] += 0.08
    step.orientations[2] = Rotation.from_euler("y", 0.3).as_quat(scalar_first=True)

    window = reference.follow_lower_body([now, step, step], np.zeros(3), [0, 2, 4])

    np.testing.assert_allclose(window.positions[:, 3, 2], 0.035)
    assert np.all(np.diff(window.positions[:, 2, 2]) > 0)
    # Facing north, the left support lies west. Transfer begins before lift.
    assert window.positions[0, 1, 0] < now.positions[1, 0]
    np.testing.assert_allclose(window.orientations[:, 2:4, 1:3], 0, atol=1e-12)
    hand_shift = window.positions[:, 4:] - now.positions[4:]
    np.testing.assert_allclose(hand_shift[:, 0], hand_shift[:, 1], atol=1e-12)
    np.testing.assert_allclose(hand_shift[:, :, 2], 0)
    np.testing.assert_allclose(
        hand_shift[:, 0, 0], 0.25 * (window.positions[:, 1, 0] - now.positions[1, 0])
    )


def test_learned_carry_preview_does_not_consume_future_steps(reference):
    now = _stance(reference)
    step = _stance(reference)
    step.positions[2] += [0.15, 0.2, 0.08]
    offsets = [0, 4, 8]
    still = [now] * 3

    preview = reference.follow_lower_body([now, step, now], np.zeros(3), offsets)
    steady = reference.follow_lower_body(still, np.zeros(3), offsets)

    assert preview.positions[1, 2, 2] > now.positions[2, 2]
    np.testing.assert_allclose(steady.positions[:, 2:4], np.tile(now.positions[2:4], (3, 1, 1)))
    np.testing.assert_allclose(steady.positions[:, 1], np.tile(now.positions[1], (3, 1)))


@pytest.mark.parametrize("offsets", [[], [2], [0, 2], [0, 0], [0, -1]])
def test_learned_carry_rejects_bad_preview_before_moving(reference, offsets):
    start = reference.position.copy()
    plan = [_stance(reference)] * (1 if offsets == [0, 2] else len(offsets))

    with pytest.raises(ValueError, match="Carry plan"):
        reference.follow_lower_body(plan, np.ones(3), offsets)

    np.testing.assert_array_equal(reference.position, start)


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


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_gradual_steering_keeps_the_support_foot_and_the_step_clock(
    reference: GlobalReference, direction: float
) -> None:
    # Each correction is small. Together they cross the original stick
    # position several times. Restarting at each crossing loses most steps.
    stance = _stance(reference)
    previous = None
    swings = [0, 0]
    for tick in range(250):
        u = (tick // 3 * 3) / 250
        command = np.array([0.18 * direction, 0.06 * np.sin(19 * u), 0.17 * np.sin(11 * u)])
        step = reference.drive(command, 0.02, [0, 1, 8], stance=stance)
        if tick < 3:
            continue
        assert step.mode == "five_point"
        ankles = step.positions[0, 2:4]
        if previous is not None:
            for foot in range(2):
                if previous[foot, 2] < 0.05 <= ankles[foot, 2]:
                    swings[foot] += 1
                if max(previous[foot, 2], ankles[foot, 2]) <= 0.0350001:
                    np.testing.assert_allclose(ankles[foot], previous[foot], atol=1e-6)
        previous = ankles
    assert min(swings) >= 3
    anchor = reference.position.copy()
    assert reference.drive(np.zeros(3), 0.02, [0], stance=stance).mode == "three_point"
    np.testing.assert_array_equal(reference.position, anchor)


def test_reversal_limits_the_first_step_while_the_body_is_still_coasting(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    forward = np.array([0.2, 0.0, 0.0])
    for _ in range(18):
        reference.drive(forward, 0.02, [0, 8], stance=stance)
    start = reference.position.copy()
    stance.positions[2, 2] += 0.045
    for tick in range(32):
        # Continued body travel in the rejected direction used to leave
        # the reference over 12 cm away when foot planning resumed.
        stance.positions[0] = start + np.array([0, min(0.06, tick * 0.005), 0])
        before = reference.position.copy()
        issued = reference.drive(-forward, 0.02, [0, 8], stance=stance)
        assert issued.mode == "three_point"
        assert reference.position[1] < before[1]
        assert reference.position[1] >= start[1] - 0.016
        # The diagnostics must follow the actual window after arm swing
        # has settled, even if a foot is still in the air.
        report = reference.describe(stance, "episode")
        np.testing.assert_allclose(report["positions"], issued.positions[0, [4, 5, 1]])
    stopped = reference.position.copy()
    reference.drive(np.zeros(3), 0.02, [0, 8], stance=stance)
    np.testing.assert_array_equal(reference.position, stopped)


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
        # A following pelvis permits the ordinary acceleration even
        # while the old swing is airborne.
        stance.positions[0] = reference.position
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


@pytest.mark.parametrize(
    ("direction", "stagger", "planted"),
    [
        (1.0, 0.0, 3),
        (-1.0, 0.0, 2),
        (-1.0, 0.01, 2),
        (-1.0, 0.08, 2),
        (-1.0, -0.08, 3),
        (1.0, -0.08, 2),
    ],
)
def test_start_and_reverse_load_opposite_feet_unless_already_staggered(
    reference: GlobalReference, direction: float, stagger: float, planted: int
) -> None:
    stance = _stance(reference)
    stance.positions[3, 1] += stagger
    for _ in range(17):
        step = reference.drive(np.array([0.2 * direction, 0, 0]), 0.02, [0, 8], stance=stance)
    assert step.mode == "five_point"
    np.testing.assert_allclose(step.positions[0, planted], stance.positions[planted])
    swinging = 3 if planted == 2 else 2
    assert step.positions[0, swinging, 2] > 0.095


def test_forward_swing_slows_before_touchdown(reference: GlobalReference) -> None:
    stance = _stance(reference)
    # This fixture faces +Y. The right foot swings first.
    steps = [reference.drive(np.array([0.20, 0, 0]), 0.02, [0], stance=stance) for _ in range(44)]
    path = np.array([step.positions[0, 2] for step in steps if step.mode == "five_point"])
    high = path[:, 2] > 0.036
    first, last = np.flatnonzero(high)[[0, -1]]
    swing = path[first - 1 : last + 2]
    travel = np.diff(swing[:, 1])
    assert np.min(travel) >= -1e-10
    assert np.max(swing[:, 2]) == pytest.approx(0.115, abs=0.001)
    # At maximum clearance the foot has already covered more than
    # half its distance. It can settle without another forward surge.
    peak = np.isclose(swing[:, 2], np.max(swing[:, 2]))
    fraction = (swing[peak, 1].mean() - swing[0, 1]) / travel.sum()
    assert 0.55 < fraction < 0.65
    assert travel[-5:].sum() < travel[:5].sum()


def test_forward_weight_transfer_stays_inside_the_delayed_tracking_envelope(
    reference: GlobalReference,
) -> None:
    # The simulation sweeps include 18 ms of command delay. Excursions
    # reaching 40 mm let the tracker unload both feet on a long stride.
    stance = _stance(reference)
    transfers = []
    for _ in range(84):
        step = reference.drive(np.array([0.20, 0, 0]), 0.02, [0, 8], stance=stance)
        if step.mode == "five_point":
            delta = step.positions[0, 1] - reference.window(np.zeros(3), [0]).positions[0, 1]
            transfers.append(reference.rotation.inv().apply(delta)[1])
    assert 0.03 < max(transfers) < 0.04
    assert -0.04 < min(transfers) < -0.03


def test_small_stick_change_does_not_jump_the_wrist_across_the_preview(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    for _ in range(34):
        step = reference.drive(np.array([0.0999, 0, 0]), 0.02, [0, 1], stance=stance)
    changed = reference.drive(np.array([0.1001, 0, 0]), 0.02, [0, 1], stance=stance)
    assert changed.mode == step.mode == "five_point"
    np.testing.assert_allclose(changed.positions[0, 4:6], step.positions[1, 4:6], atol=0.0001)


def test_sustained_forward_walk_relaxes_the_arms_without_moving_their_calibration(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    rest = reference.local_positions.copy()
    forward = np.array([0.2, 0.0, 0.0])
    swing = []
    for tick in range(160):
        now = reference.drive(forward, 0.02, [0, 1, 8], stance=stance)
        if tick < 100:
            continue
        pose = now.positions[0]
        offset = reference.rotation.inv().apply(pose[4:6] - pose[1]) - (rest[4:6] - rest[1])
        swing.append(offset[0, 0] - offset[1, 0])
        assert pose[1, 2] >= reference.position[2] + rest[1, 2] + 0.029
        # Both wrists drop relative to the torso. The trailing hand
        # swings farther out so the open fingers can pass the thigh.
        assert np.all(offset[:, 2] < -0.040)
        if abs(swing[-1]) > 0.08:
            behind = int(swing[-1] > 0)
            assert abs(offset[behind, 1]) > abs(offset[1 - behind, 1]) + 0.020
    assert min(swing) < -0.12 and max(swing) > 0.12

    position = reference.position.copy()
    for _ in range(20):
        stopped = reference.drive(np.zeros(3), 0.02, [0], stance=stance)
        np.testing.assert_array_equal(reference.position, position)
    np.testing.assert_array_equal(reference.local_positions, rest)
    np.testing.assert_allclose(stopped.positions, reference.window(np.zeros(3), [0]).positions)


def test_turning_a_forward_stride_into_a_sidestep_eases_the_arms_back(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    previous = None
    for theta in [0.0] * 100 + list(np.linspace(0, np.pi / 2, 20)) + [np.pi / 2] * 65:
        command = 0.20 * np.array([np.cos(theta), np.sin(theta), 0])
        now = reference.drive(command, 0.02, [0, 1, 8], stance=stance)
        height = now.positions[0, 4, 2] - now.positions[0, 1, 2]
        if previous is not None:
            assert abs(height - previous) < 0.002
        previous = height
    assert now.mode == "five_point"
    rest = reference.local_positions
    assert height == pytest.approx(rest[4, 2] - rest[1, 2])


def test_reversing_keeps_lowering_the_shoulders_through_the_first_backstep(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    forward = np.array([0.2, 0.0, 0.0])
    for _ in range(150):
        stance.positions[0] = reference.position
        reference.drive(forward, 0.02, [0, 1, 8], stance=stance)

    rest = reference.position[2] + reference.local_positions[1, 2]
    # The new feet start before the old upper-body motion has finished.
    # Check the queued shoulder height on both sides of that transition.
    forecast = None
    stepping = False
    for _ in range(23):
        stance.positions[0] = reference.position
        back = reference.drive(-forward, 0.02, [0, 1, 8], stance=stance)
        height = back.positions[0, 1, 2]
        if forecast is not None:
            assert abs(height - forecast) < 0.002
        if not stepping and back.mode == "five_point":
            assert height > rest + 0.004
            stepping = True
        forecast = back.positions[1, 1, 2]
    assert stepping and height <= rest + 0.0101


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


@pytest.mark.parametrize(
    ("yaw", "stagger", "swing"),
    [(-0.25, -0.06, 3), (0.25, 0.06, 2), (-0.25, -0.02, 2), (0.25, 0.02, 3)],
)
def test_loaded_pivot_brings_a_trailing_foot_through_before_turning_across_it(
    reference: GlobalReference, yaw: float, stagger: float, swing: int
) -> None:
    stance = _stance(reference)
    stance.positions[3, 1] += stagger
    command = np.array([0.0, 0.0, yaw])
    for _ in range(22):
        step = reference.drive(command, 0.02, [0, 8], stance=stance, carrying=True)
    assert step.positions[0, swing, 2] > 0.14
    planted = 3 if swing == 2 else 2
    np.testing.assert_array_equal(step.positions[0, planted], stance.positions[planted])


@pytest.mark.parametrize("side", [-0.20, 0.20])
def test_sidestep_shortens_the_leading_swing_and_responds_to_high_steps(
    reference: GlobalReference, side: float
) -> None:
    stance = _stance(reference)
    velocity = np.array([0.0, side, 0.0])
    leading, trailing = (3, 2) if side > 0 else (2, 3)
    heights = []
    widths = []
    sway = []
    previous = None
    for _ in range(225):
        step = reference.drive(velocity, 0.02, range(9), stance=stance)
        if step.mode != "five_point":
            continue
        if previous is not None:
            np.testing.assert_allclose(step.positions[:-1], previous.positions[1:], atol=1e-10)
        previous = step
        heights.append(step.positions[0, [leading, trailing], 2])
        feet = step.positions[0, leading] - step.positions[0, trailing]
        widths.append(np.sign(side) * reference.rotation.inv().apply(feet)[1])
        neutral = reference.window(velocity, [0])
        shift = step.positions[0, 1] - neutral.positions[0, 1]
        sway.append(reference.rotation.inv().apply(shift)[1])
        # Start with two settled cycles and then exaggerate only the leading swing.
        stance.positions[leading, 2] = 0.062 if len(sway) < 112 else 0.095
        stance.positions[trailing, 2] = 0.062
        stance.orientations[2:4] = [1.0, 0, 0, 0]

    lead, trail = np.max(heights, axis=0)
    assert 0.095 < lead < trail - 0.02
    # 13 cm to the leading ankle, 12 cm to the trailing one, plus one step of travel.
    assert max(widths[56:]) == pytest.approx(0.13 + 0.12 + 0.56 * 0.15, abs=0.001)
    # Excess clearance reduces transfer on the next swing of that foot.
    toward_support = -np.sign(side) * np.asarray(sway)
    settled = toward_support[56:112]
    assert toward_support[-56:].max() < settled.max() - 0.004
    assert toward_support[-56:].min() == pytest.approx(settled.min(), abs=0.001)


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_first_sidestep_out_of_a_wide_stance_limits_reach_from_the_planted_foot(
    reference: GlobalReference, direction: float
) -> None:
    # After reversing, the planted ankle can be 22 cm behind the
    # reference. The other foot should not take a full step from there.
    stance = _stance(reference)
    leading, planted = (3, 2) if direction > 0 else (2, 3)
    stance.positions[planted, 0] += direction * 0.12
    command = np.array([0.0, direction * 0.2, 0.0])
    spans = []
    for _ in range(32):
        step = reference.drive(command, 0.02, (0, 2, 4, 6, 8), stance=stance)
        if step.mode != "five_point":
            continue
        feet = step.positions[0]
        np.testing.assert_array_equal(feet[planted], stance.positions[planted])
        spans.append(direction * (feet[planted, 0] - feet[leading, 0]))

    assert spans[0] == pytest.approx(0.32)
    assert spans[-1] == pytest.approx(0.13 + 0.12 + 1.5 * 0.56 * 0.15)
    assert np.min(np.diff(spans)) >= -1e-10


@pytest.mark.parametrize("side", [-0.13, 0.14])
def test_loaded_sidestep_transfers_before_lift_and_keeps_the_load_level(
    reference: GlobalReference, side: float
) -> None:
    stance = _stance(reference)
    command = np.array([0.0, side, 0.0])
    swing = 3 if side > 0.0 else 2
    heights = []
    shifts = []
    for _ in range(110):
        step = reference.drive(command, 0.02, [0, 1, 8], stance=stance, carrying=True)
        if step.mode != "five_point":
            continue
        neutral = reference.window(command, [0])
        delta = step.positions[0] - neutral.positions[0]
        np.testing.assert_allclose(delta[4:6], [delta[1] * 0.55] * 2, atol=1e-10)
        heights.append(step.positions[0, swing, 2])
        shifts.append(np.sign(side) * delta[1, 0])
        # Feed back a trailing toe that never clears the floor.
        stance.positions[swing, 2] = 0.060
        stance.orientations[2:4] = [1.0, 0, 0, 0]
    assert np.argmax(shifts[:25]) < np.argmax(heights[:25])
    assert max(heights) == pytest.approx(0.133, abs=0.001)
    # The next swing of the dragging foot gets more support.
    assert min(shifts[73:]) < min(shifts[:60]) - 0.005


@pytest.mark.parametrize(("yaw", "dragging"), [(0.20, 2), (-0.20, 3)])
def test_loaded_pivot_uses_the_lowest_sole_and_corrects_only_the_next_swing(
    reference: GlobalReference, yaw: float, dragging: int
) -> None:
    stance = _stance(reference)
    command = np.array([0.0, 0.0, yaw])
    previous = None
    sway = []
    for _ in range(285):
        step = reference.drive(command, 0.02, [0, 1, 8], stance=stance, carrying=True)
        if step.mode != "five_point":
            continue
        if previous is not None:
            np.testing.assert_allclose(step.positions[0], previous.positions[1], atol=1e-10)
        previous = step
        neutral = reference.window(command, [0])
        shift = step.positions[0, 1] - neutral.positions[0, 1]
        sway.append(reference.rotation.inv().apply(shift)[1])
        # Feed the same ankle height for both feet. On one side a 12°
        # toe-down pitch puts the front contact nearly on the floor.
        stance.positions[2:4, 2] = 0.069
        stance.orientations[dragging] = Rotation.from_euler("y", 12, degrees=True).as_quat(
            scalar_first=True
        )
    toward_support = np.asarray(sway) * (1 if dragging == 2 else -1)
    assert np.max(toward_support[:60]) == pytest.approx(0.062, abs=0.001)
    # Stay conservative through the first pair before compensating
    # for a persistently dragging toe on the same side.
    assert np.max(toward_support[:120]) <= 0.0731
    assert np.max(toward_support[-90:]) == pytest.approx(0.084, abs=0.001)
    assert np.min(toward_support[:60]) == pytest.approx(-0.062, abs=0.001)
    # A release still drops the feet and any correction learnt in this turn.
    stopped = reference.drive(np.zeros(3), 0.02, [0], stance=stance, carrying=True)
    assert stopped.mode == "three_point"
    stance = _stance(reference)
    for _ in range(30):
        restarted = reference.drive(command, 0.02, [0], stance=stance, carrying=True)
        if restarted.mode == "five_point":
            neutral = reference.window(command, [0])
            assert np.linalg.norm((restarted.positions - neutral.positions)[0, 1, :2]) <= 0.0621


@pytest.mark.parametrize("braking_time", [0.78, 1.25])
def test_loaded_approach_keeps_placing_feet_while_braking(
    reference: GlobalReference, braking_time: float
) -> None:
    stance = _stance(reference)
    for _ in range(24):
        lift = reference.drive(np.array([0.06, 0, 0]), 0.02, [0], stance=stance, carrying=True)
        assert lift.mode == "three_point"
    for _ in range(60):
        walk = reference.drive(np.array([0.14, 0, 0]), 0.02, [0], stance=stance, carrying=True)
    assert walk.mode == "five_point"
    # The fixture faces north. The approach used to drop both ankle
    # targets while the wrists still had 10–16 cm to travel.
    feet = walk.positions[0, 2:4, 1].copy()
    speed = 0.14
    while speed >= 0.060:
        step = reference.drive(np.array([speed, 0, 0]), 0.02, [0], stance=stance, carrying=True)
        assert step.mode == "five_point"
        speed -= 0.02 * speed / braking_time
    assert np.max(step.positions[0, 2:4, 1] - feet) > 0.05
    fine = reference.drive(np.array([0.037, 0, 0]), 0.02, [0], stance=stance, carrying=True)
    assert fine.mode == "three_point"
    stopped = reference.position.copy()
    reference.drive(np.zeros(3), 0.02, [0, 8], stance=stance, carrying=True)
    np.testing.assert_array_equal(reference.position, stopped)


def test_loaded_release_stops_travel_without_jumping_the_torso(reference: GlobalReference) -> None:
    stance = _stance(reference)
    velocity = np.array([0.14, 0.0, 0.0])
    for _ in range(75):
        issued = reference.drive(velocity, 0.02, [0, 1], stance=stance, carrying=True)
        neutral = reference.window(velocity, [0])
        if np.linalg.norm(issued.positions[0, 1] - neutral.positions[0, 1]) > 0.04:
            break
    else:
        pytest.fail("No loaded weight transfer")
    anchor = reference.position.copy()
    last = issued.positions[0, [1, 4, 5]]
    previous = None
    for _ in range(15):
        stopped = reference.drive(np.zeros(3), 0.02, [0, 1], stance=stance, carrying=True)
        assert stopped.mode == "three_point"
        np.testing.assert_array_equal(reference.position, anchor)
        current = stopped.positions[0, [1, 4, 5]]
        if previous is None:
            np.testing.assert_allclose(current, last, atol=0.001)
        else:
            np.testing.assert_allclose(current, previous.positions[1, [1, 4, 5]], atol=1e-10)
        previous = stopped
    np.testing.assert_allclose(current, neutral.positions[0, [1, 4, 5]])


@pytest.mark.parametrize(
    ("stagger", "transfer"), [(0.075, 0.054), (0.015, 0.056), (-0.025, 0.067), (-0.075, 0.073)]
)
def test_loaded_reverse_keeps_the_first_transfer_bounded_with_staggered_feet(
    reference: GlobalReference, stagger: float, transfer: float
) -> None:
    stance = _stance(reference)
    facing = Rotation.from_quat(stance.orientations[0], scalar_first=True)
    stance.positions[3] = stance.positions[2] + facing.apply([stagger, 0.20, 0.0])
    stance.positions[3, 2] = 0.035
    command = np.array([-0.14, 0.0, 0.0])
    shifts = []
    first = None
    last = None
    for _ in range(90):
        step = reference.drive(command, 0.02, [0, 1, 8], stance=stance, carrying=True)
        if step.mode != "five_point":
            continue
        if last is not None:
            np.testing.assert_allclose(step.positions[0], last.positions[1], atol=1e-10)
        last = step
        neutral = reference.window(command, [0])
        shift = step.positions[0, 1] - neutral.positions[0, 1]
        shifts.append(reference.rotation.inv().apply(shift)[1])
        stance.positions[2:4, 2] = 0.060
        stance.orientations[2:4] = [1.0, 0, 0, 0]
        height = step.positions[0, 2:4, 2]
        if first is None and np.max(height) > 0.05:
            first = int(height.argmax())
    assert first == 1
    assert min(shifts) == pytest.approx(-transfer, abs=0.001)
    assert max(shifts) == pytest.approx(transfer, abs=0.001)
    assert last is not None
    # Toe and heel stay level at the end of the swing.
    ankle = Rotation.from_quat(last.orientations[0, 2:4], scalar_first=True)
    np.testing.assert_allclose(ankle.apply([0, 0, 1]), [[0, 0, 1]] * 2, atol=1e-10)


@pytest.mark.parametrize(
    ("left_clearance", "expected"), [(0.025, 0.072), (0.070, 0.063), (0.105, 0.038)]
)
def test_loaded_reverse_backs_off_if_the_other_sole_is_already_high(
    reference: GlobalReference, left_clearance: float, expected: float
) -> None:
    stance = _stance(reference)
    command = np.array([-0.14, 0.0, 0.0])
    shifts = []
    for _ in range(188):
        issued = reference.drive(command, 0.02, [0, 1, 8], stance=stance, carrying=True)
        if issued.mode != "five_point":
            continue
        # The right foot drags in each run. Once the opposite step
        # is high enough to threaten support, brake both transfers.
        stance.positions[2:4, 2] = [0.035, 0.035 + left_clearance]
        stance.orientations[2:4] = [1.0, 0, 0, 0]
        shift = issued.positions[0, 1] - reference.window(command, [0]).positions[0, 1]
        shifts.append(reference.rotation.inv().apply(shift)[1])
    assert max(shifts[-70:]) == pytest.approx(expected, abs=0.001)


def test_pivot_avoids_more_weight_shift_if_opposite_foot_is_already_high(
    reference: GlobalReference,
) -> None:
    stance = _stance(reference)
    velocity = np.array([0.0, 0.0, 0.2])
    shifts = []
    for _ in range(260):
        issued = reference.drive(velocity, 0.02, [0], stance=stance, carrying=True)
        if issued.mode != "five_point":
            continue
        # The right toe drags, but the left sole already clears 5 cm.
        # Increasing the weight transfer here caused a hop under delay.
        stance.positions[2:4, 2] = [0.035, 0.085]
        stance.orientations[2:4] = [1.0, 0, 0, 0]
        neutral = reference.window(velocity, [0])
        shift = issued.positions[0, 1] - neutral.positions[0, 1]
        shifts.append(reference.rotation.inv().apply(shift)[1])
    assert np.max(np.abs(shifts)) == pytest.approx(0.062, abs=0.001)
    # The first high left step must reduce the very next transfer
    # to the right, even before observing the first dragging right toe.
    assert max(shifts[:58]) == pytest.approx(0.051, abs=0.001)
    assert min(shifts[-90:]) == pytest.approx(-0.051, abs=0.001)
    assert max(shifts[-90:]) == pytest.approx(0.051, abs=0.001)


@pytest.mark.parametrize("yaw", [-0.25, 0.135])
def test_unloaded_turn_reduces_transfer_on_high_swings_and_keeps_the_lookahead(
    reference: GlobalReference, yaw: float
) -> None:
    # Under a delayed command both feet could successively clear 5 cm
    # and the whole robot started hopping halfway through a long turn.
    stance = _stance(reference)
    velocity = np.array([0.0, 0.0, yaw])
    previous = None
    lateral = []
    for _ in range(220):
        issued = reference.drive(velocity, 0.02, range(9), stance=stance)
        if issued.mode != "five_point":
            continue
        if previous is not None:
            np.testing.assert_allclose(issued.positions[:-1], previous.positions[1:], atol=1e-10)
        previous = issued
        stance.positions[2:4, 2] = 0.095
        stance.orientations[2:4] = [1.0, 0, 0, 0]
        neutral = reference.window(velocity, [0])
        shift = issued.positions[0, 1] - neutral.positions[0, 1]
        lateral.append(reference.rotation.inv().apply(shift)[1])
    for sign in (-1, 1):
        peak = sign * np.asarray(lateral)
        assert 0.034 < peak[-90:].max() < peak[:60].max() - 0.004
    before = reference.position.copy()
    released = reference.drive(np.zeros(3), 0.02, [0], stance=stance)
    assert released.mode == "three_point"
    np.testing.assert_array_equal(reference.position, before)


@pytest.mark.parametrize("side", [-1.0, 1.0])
def test_neighbouring_reverse_diagonals_do_not_choose_different_landing_patterns(
    reference: GlobalReference, side: float
) -> None:
    initial = _stance(reference)
    commands = [np.asarray([-0.16, side * speed, 0.0]) for speed in [0.1599, 0.1601]]
    traces = []
    for command in commands:
        anchor = GlobalReference(
            KeypointPoses(reference.local_positions, reference.local_orientations),
            reference.position,
            reference.rotation.as_quat(scalar_first=True),
        )
        frames = [
            anchor.drive(command, 0.02, [0], stance=initial).positions[0].copy() for _ in range(90)
        ]
        traces.append(np.asarray(frames))
    # A sub-millimetre stick change used to change the weight-transfer
    # timing and move the landing foot over a centimetre.
    np.testing.assert_allclose(traces[0], traces[1], atol=0.001)
