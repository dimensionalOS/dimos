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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.sonic.webxr._test_helpers import body_snapshot
from dimos.control.sonic.webxr.reference import WebXRReference
from dimos.control.sonic.webxr.three_point import ThreePointReference
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons

ROBOT = np.array(
    [[0.3, 0.2, 0.1, 0, 0, 0, 1], [0.3, -0.2, 0.1, 0, 0, 0, 1], [0, 0, 0.4, 0, 0, 0, 1]]
)
POSITIONS = {"left": [-0.25, 1.2, -0.3], "right": [0.25, 1.2, -0.3], "head": [0, 1.6, 0]}


def sample(tracker, now=10.0, yaw=0.0, delta=None):
    rotation = Rotation.from_euler("y", yaw, degrees=True)
    for name, position in POSITIONS.items():
        position = np.asarray(position) + (
            np.asarray(delta) if name == "left" and delta is not None else 0
        )
        pose = PoseStamped(
            ts=now,
            frame_id=name,
            position=Vector3(*rotation.apply(position)),
            orientation=Quaternion(*rotation.as_quat()),
        )
        tracker.pose(pose, now)


def click(reference, now):
    reference.buttons(Buttons(), now, enabled=True)
    buttons = Buttons()
    buttons.left_thumbstick = True
    reference.buttons(buttons, now, enabled=True)
    return buttons


@pytest.mark.parametrize("yaw", [0.0, 90.0, 180.0, -90.0])
@pytest.mark.parametrize(
    "delta,expected",
    [([0, 0, -0.1], [0.1, 0, 0]), ([-0.1, 0, 0], [0, 0.1, 0]), ([0, 0.1, 0], [0, 0, 0.1])],
)
def test_controller_movement_tracks_operator_heading_not_room_heading(yaw, delta, expected):
    tracker = ThreePointReference()
    sample(tracker, yaw=yaw)
    tracker.calibrate(ROBOT, 10.0)
    sample(tracker, now=10.02, yaw=yaw, delta=delta)
    positions, orientations = tracker.targets()
    np.testing.assert_allclose(positions.reshape(3, 3)[0], ROBOT[0, :3] + expected, atol=1e-6)
    np.testing.assert_allclose(positions.reshape(3, 3)[1:], ROBOT[1:, :3], atol=1e-6)
    np.testing.assert_allclose(orientations.reshape(3, 4), [[1, 0, 0, 0]] * 3, atol=1e-6)


def test_controller_rotation_is_a_robot_frame_delta_not_a_joint_target():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10.0)
    tracker.pose(
        PoseStamped(
            ts=10.02,
            frame_id="left",
            position=Vector3(*POSITIONS["left"]),
            orientation=Quaternion(*Rotation.from_euler("z", 30, degrees=True).as_quat()),
        ),
        10.02,
    )
    for name in ("right", "head"):
        tracker.pose(
            PoseStamped(ts=10.02, frame_id=name, position=Vector3(*POSITIONS[name])), 10.02
        )
    _, orientations = tracker.targets()
    target = Rotation.from_quat(orientations.reshape(3, 4)[0], scalar_first=True)
    np.testing.assert_allclose(target.as_rotvec(), [-np.pi / 6, 0, 0], atol=1e-6)


@pytest.mark.parametrize("axis", ["x", "y", "z"])
def test_looking_around_does_not_command_the_torso_or_wrists(axis):
    tracker = ThreePointReference()
    robot = ROBOT.copy()
    robot[2, 3:] = Rotation.from_euler("xyz", [5, -10, 15], degrees=True).as_quat()
    sample(tracker)
    tracker.calibrate(robot, 10)
    for name, position in POSITIONS.items():
        rotation = (
            Rotation.from_euler(axis, 45, degrees=True) if name == "head" else Rotation.identity()
        )
        tracker.pose(
            PoseStamped(ts=10.02, frame_id=name, position=position, orientation=rotation.as_quat()),
            10.02,
        )
    positions, orientations = tracker.targets()
    np.testing.assert_allclose(positions.reshape(3, 3), robot[:, :3], atol=1e-6)
    np.testing.assert_allclose(
        Rotation.from_quat(orientations.reshape(3, 4), scalar_first=True).as_matrix(),
        Rotation.from_quat(robot[:, 3:]).as_matrix(),
        atol=1e-6,
    )


@pytest.mark.parametrize("translation", [[0.4, 0, 0], [0, 0.2, 0], [0, 0, -0.3]])
def test_moving_the_operator_in_the_room_does_not_move_robot_targets(translation):
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10)
    for name, position in POSITIONS.items():
        tracker.pose(
            PoseStamped(ts=10.02, frame_id=name, position=np.asarray(position) + translation),
            10.02,
        )
    positions, orientations = tracker.targets()
    np.testing.assert_allclose(positions.reshape(3, 3), ROBOT[:, :3], atol=1e-6)
    np.testing.assert_allclose(orientations.reshape(3, 4), [[1, 0, 0, 0]] * 3, atol=1e-6)


def test_head_translation_is_a_root_proxy_not_an_independent_neck_target():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10)
    for name, position in POSITIONS.items():
        tracker.pose(
            PoseStamped(
                ts=10.02,
                frame_id=name,
                position=np.asarray(position) + ([0, 0.2, 0] if name == "head" else [0, 0, 0]),
            ),
            10.02,
        )
    positions, _ = tracker.targets()
    # With no pelvis sensor, head translation estimates root translation.
    # Stationary hands move down relative to that root; the torso stays fixed.
    expected = ROBOT[:, :3].copy()
    expected[:2, 2] -= 0.2
    np.testing.assert_allclose(positions.reshape(3, 3), expected, atol=1e-6)


@pytest.mark.parametrize("yaw", [0, 70, -130])
def test_wrist_rotation_keeps_world_axes_with_nonidentity_grip_and_robot_frames(yaw):
    tracker = ThreePointReference()
    room = Rotation.from_euler("y", yaw, degrees=True)
    grip = Rotation.from_euler("xyz", [35, -20, 75], degrees=True)
    robot = ROBOT.copy()
    robot[0, 3:] = Rotation.from_euler("xyz", [-40, 15, 90], degrees=True).as_quat()
    for stamp, movement in [
        (10, Rotation.identity()),
        (10.02, Rotation.from_euler("x", 30, degrees=True)),
    ]:
        for name, position in POSITIONS.items():
            rotation = room * movement * grip if name == "left" else room
            tracker.pose(
                PoseStamped(
                    ts=stamp,
                    frame_id=name,
                    position=room.apply(position),
                    orientation=rotation.as_quat(),
                ),
                stamp,
            )
        if stamp == 10:
            tracker.calibrate(robot, stamp)
    _, orientations = tracker.targets()
    # WebXR +X (right) is robot -Y; a 30-degree extrinsic turn must retain
    # that physical axis regardless of the two different initial frames.
    expected = Rotation.from_euler("y", -30, degrees=True) * Rotation.from_quat(robot[0, 3:])
    actual = Rotation.from_quat(orientations.reshape(3, 4)[0], scalar_first=True)
    np.testing.assert_allclose(actual.as_matrix(), expected.as_matrix(), atol=1e-6)


def test_duplicate_poses_do_not_extend_tracking_lease():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.pose(PoseStamped(ts=10.0, frame_id="head", position=Vector3(*POSITIONS["head"])), 10.2)
    assert not tracker.fresh(10.2)


def test_unmatched_or_invalid_points_cannot_calibrate():
    tracker = ThreePointReference()
    for i, name in enumerate(POSITIONS):
        tracker.pose(
            PoseStamped(ts=10 + i * 0.01, frame_id=name, position=Vector3(*POSITIONS[name])), 10.02
        )
    with pytest.raises(ValueError, match="tracked head"):
        tracker.calibrate(ROBOT, 10.1)
    sample(tracker, now=10.11)
    tracker.pose(
        PoseStamped(ts=10.12, frame_id="head", position=Vector3(float("nan"), 0, 0)), 10.12
    )
    with pytest.raises(ValueError, match="tracked head"):
        tracker.calibrate(ROBOT, 10.12)


def test_in_flight_frames_never_mix_points_or_interrupt_fresh_tracking():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10.0)
    # Head runs ahead while two controller packets from the earlier capture
    # arrive late. The newest-per-source implementation dropped out here.
    for stamp in (10.02, 10.04, 10.06, 10.08):
        tracker.pose(PoseStamped(ts=stamp, frame_id="head", position=Vector3(0, 1.7, 0)), stamp)
    assert tracker.fresh(10.08)
    np.testing.assert_allclose(tracker.targets()[0], ROBOT[:, :3].reshape(9))
    for name in ("right", "left"):
        tracker.pose(
            PoseStamped(ts=10.02, frame_id=name, position=Vector3(*POSITIONS[name])), 10.09
        )
    assert tracker.fresh(10.09)
    expected = ROBOT[:, :3].copy()
    expected[:2, 2] -= 0.1
    np.testing.assert_allclose(tracker.targets()[0], expected.reshape(9), atol=1e-6)
    # Delayed completion does not restart the earliest point's lease.
    assert not tracker.fresh(10.18)


def test_partial_new_frames_and_duplicates_cannot_hide_a_missing_controller():
    tracker = ThreePointReference()
    sample(tracker)
    for step in range(1, 12):
        now = 10 + step * 0.02
        for name in ("head", "left"):
            tracker.pose(
                PoseStamped(ts=now, frame_id=name, position=Vector3(*POSITIONS[name])), now
            )
        tracker.pose(
            PoseStamped(ts=10, frame_id="right", position=Vector3(*POSITIONS["right"])), now
        )
    assert not tracker.fresh(10.22)


def test_out_of_order_complete_frames_never_roll_back_targets():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10)
    sample(tracker, now=10.04, delta=[0, 0.1, 0])
    sample(tracker, now=10.02, delta=[0, -0.1, 0])
    np.testing.assert_allclose(tracker.targets()[0][:3], [0.3, 0.2, 0.2], atol=1e-6)


def test_three_point_tracks_without_grips_and_expires_without_automatic_resume(mocker):
    reference = WebXRReference()
    policy = mocker.Mock()
    sample(reference.three_point)
    held = click(reference, 10.0)
    command = np.array([0.1, 0, 0], dtype=np.float32)
    np.testing.assert_array_equal(reference.tick(policy, command, 10.0, ROBOT), command)
    assert reference.mode == "three_point"
    positions, orientations = policy.set_vr_3point.call_args.args
    np.testing.assert_allclose(positions, ROBOT[:, :3].reshape(9))
    np.testing.assert_allclose(orientations, np.tile([1, 0, 0, 0], 3))
    # An unavailable optional skeleton cannot cancel controller-only tracking.
    reference.body(
        BodyTrackingSnapshot(
            type="body_tracking_snapshot", capture_time_s=10.02, frame_id="xr", joints=None
        ),
        10.02,
    )
    sample(reference.three_point, now=10.02, delta=[0, 0.1, 0])
    reference.buttons(Buttons(), 10.02, enabled=True)
    reference.tick(policy, command, 10.02)
    assert reference.mode == "three_point"
    np.testing.assert_allclose(
        policy.set_vr_3point.call_args.args[0][:3], [0.3, 0.2, 0.2], atol=1e-6
    )
    reference.tick(policy, command, 10.2)
    assert reference.mode == "planner"
    policy.clear_vr_3point.assert_called_once()
    sample(reference.three_point, now=10.22)
    reference.buttons(held, 10.22, enabled=True)
    reference.tick(policy, command, 10.22, ROBOT)
    assert reference.mode == "planner"
    click(reference, 10.24)
    reference.tick(policy, command, 10.24, ROBOT)
    assert reference.mode == "three_point"


def test_three_point_can_stop_with_a_second_stick_click(mocker):
    reference = WebXRReference()
    policy = mocker.Mock()
    sample(reference.three_point)
    click(reference, 10.0)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.0, ROBOT)
    click(reference, 10.02)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.02)
    assert reference.mode == "planner"
    policy.clear_vr_3point.assert_called_once()


def test_a_x_switches_three_point_to_full_body_only_with_complete_body_data(mocker):
    reference = WebXRReference()
    policy = mocker.Mock(reference_transition_active=False)
    sample(reference.three_point)
    click(reference, 10.0)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.0, ROBOT)
    body_button = Buttons()
    body_button.left_primary = body_button.right_primary = True
    reference.buttons(body_button, 10.01, enabled=True)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.01)
    assert reference.mode == "three_point"
    assert reference.reason == "Need a fresh complete body window and controllers"
    policy.begin_pose_transition.assert_not_called()
    for i in range(10):
        reference.body(body_snapshot(capture_time_s=9.84 + i * 0.02), 9.84 + i * 0.02)
    reference.buttons(Buttons(), 10.03, enabled=True)
    reference.buttons(body_button, 10.04, enabled=True)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.04)
    assert reference.mode == "pose"
    policy.clear_vr_3point.assert_called_once()
    policy.begin_pose_transition.assert_called_once_with(1.0)
