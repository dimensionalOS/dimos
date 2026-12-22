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
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.three_point import (
    ENTRY_RAMP_SECONDS,
    EXIT_RAMP_SECONDS,
    HAND_SCALE,
    THREE_POINT_TIMEOUT,
    ThreePointReference,
)

ROBOT = np.array(
    [[0.3, 0.2, 0.1, 0, 0, 0, 1], [0.3, -0.2, 0.1, 0, 0, 0, 1], [0, 0, 0.4, 0, 0, 0, 1]]
)
POSITIONS = {"left": [-0.25, 1.2, -0.3], "right": [0.25, 1.2, -0.3], "head": [0, 1.6, 0]}


def _expected_hand(pos, head_origin=POSITIONS["head"]):
    dx, dy, dz = np.asarray(pos) - np.asarray(head_origin)
    # WEBXR_TO_ROBOT: x=-z, y=-x, z=+y
    return ROBOT[2, :3] + HAND_SCALE * np.array([-dz, -dx, dy])


def sample(tracker, now=10.0, yaw=0.0, delta=None, head_delta=None):
    rotation = Rotation.from_euler("y", yaw, degrees=True)
    for name, position in POSITIONS.items():
        offset = np.zeros(3)
        if name == "left" and delta is not None:
            offset = np.asarray(delta)
        elif name == "head" and head_delta is not None:
            offset = np.asarray(head_delta)
        pose = PoseStamped(
            ts=now,
            frame_id=name,
            position=Vector3(*rotation.apply(np.asarray(position) + offset)),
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
    "delta,expected_robot_delta",
    [([0, 0, -0.1], [0.1, 0, 0]), ([-0.1, 0, 0], [0, 0.1, 0]), ([0, 0.1, 0], [0, 0, 0.1])],
)
def test_controller_movement_tracks_operator_heading_with_anatomical_scale(
    yaw, delta, expected_robot_delta
):
    tracker = ThreePointReference()
    sample(tracker, yaw=yaw)
    tracker.calibrate(ROBOT, 10.0)
    sample(tracker, now=10.02, yaw=yaw, delta=delta)
    positions, orientations = tracker.targets()
    expected_left = _expected_hand(POSITIONS["left"]) + HAND_SCALE * np.asarray(expected_robot_delta)
    expected_right = _expected_hand(POSITIONS["right"])
    np.testing.assert_allclose(positions.reshape(3, 3)[0], expected_left, atol=1e-6)
    np.testing.assert_allclose(positions.reshape(3, 3)[1], expected_right, atol=1e-6)
    np.testing.assert_allclose(positions.reshape(3, 3)[2], ROBOT[2, :3], atol=1e-6)
    np.testing.assert_allclose(orientations.reshape(3, 4), [[1, 0, 0, 0]] * 3, atol=1e-6)


def test_controller_rotation_maps_canonically_to_robot_wrist_axes():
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
    np.testing.assert_allclose(positions.reshape(3, 3)[0], _expected_hand(POSITIONS["left"]), atol=1e-6)
    np.testing.assert_allclose(positions.reshape(3, 3)[1], _expected_hand(POSITIONS["right"]), atol=1e-6)
    np.testing.assert_allclose(positions.reshape(3, 3)[2], robot[2, :3], atol=1e-6)
    np.testing.assert_allclose(
        Rotation.from_quat(orientations.reshape(3, 4)[2], scalar_first=True).as_matrix(),
        Rotation.from_quat(robot[2, 3:]).as_matrix(),
        atol=1e-6,
    )


def test_leaning_head_forward_moves_torso_without_pulling_stationary_hands_backward():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10.0)
    # Operator leans head 10cm forward and crouches 10cm down while hands stay fixed in space.
    sample(tracker, now=10.02, head_delta=[0.0, -0.10, -0.10])
    positions, _ = tracker.targets()
    pts = positions.reshape(3, 3)
    # Hands stay locked at their anatomical targets instead of retracting backward.
    np.testing.assert_allclose(pts[0], _expected_hand(POSITIONS["left"]), atol=1e-6)
    np.testing.assert_allclose(pts[1], _expected_hand(POSITIONS["right"]), atol=1e-6)
    # Torso/head point follows bounded lean & crouch.
    expected_head = ROBOT[2, :3] + HAND_SCALE * np.array([0.10, 0.0, -0.10])
    np.testing.assert_allclose(pts[2], expected_head, atol=1e-6)


def test_entry_and_exit_ramps_blend_smoothly_without_jumps():
    tracker = ThreePointReference()
    sample(tracker, now=10.0)
    tracker.calibrate(ROBOT, 10.0)

    # At t == calibrated_at, target equals entry FK exactly (zero jump).
    pos0, orn0 = tracker.targets(now=10.0)
    np.testing.assert_allclose(pos0.reshape(3, 3), ROBOT[:, :3], atol=1e-6)
    np.testing.assert_allclose(orn0.reshape(3, 4), [[1, 0, 0, 0]] * 3, atol=1e-6)

    # At midpoint, smoothly interpolated halfway.
    pos_mid, _ = tracker.targets(now=10.0 + ENTRY_RAMP_SECONDS * 0.5)
    full_pos, _ = tracker.targets(now=10.0 + ENTRY_RAMP_SECONDS + 0.1)
    np.testing.assert_allclose(pos_mid, 0.5 * (pos0 + full_pos), atol=1e-5)

    # Smooth exit ramp returns from full_pos back to entry FK.
    assert tracker.begin_exit(now=11.0)
    ep0, _, done0 = tracker.exit_targets(now=11.0)
    assert not done0
    np.testing.assert_allclose(ep0, full_pos, atol=1e-5)
    ep_end, _, done_end = tracker.exit_targets(now=11.0 + EXIT_RAMP_SECONDS + 0.01)
    assert done_end
    np.testing.assert_allclose(ep_end.reshape(3, 3), ROBOT[:, :3], atol=1e-5)


def test_duplicate_poses_do_not_extend_tracking_lease():
    tracker = ThreePointReference()
    sample(tracker)
    t_expire = 10.0 + THREE_POINT_TIMEOUT + 0.05
    tracker.pose(PoseStamped(ts=10.0, frame_id="head", position=Vector3(*POSITIONS["head"])), t_expire)
    assert not tracker.fresh(t_expire)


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
    for stamp in (10.02, 10.04, 10.06, 10.08):
        tracker.pose(PoseStamped(ts=stamp, frame_id="head", position=Vector3(0, 1.7, 0)), stamp)
    assert tracker.fresh(10.08)
    for name in ("right", "left"):
        tracker.pose(
            PoseStamped(ts=10.02, frame_id=name, position=Vector3(*POSITIONS[name])), 10.09
        )
    assert tracker.fresh(10.09)
    # Delayed completion does not restart the earliest point's lease (10.02).
    assert not tracker.fresh(10.02 + THREE_POINT_TIMEOUT + 0.01)


def test_partial_new_frames_and_duplicates_cannot_hide_a_missing_controller():
    tracker = ThreePointReference()
    sample(tracker)
    for step in range(1, 25):
        now = 10 + step * 0.02
        for name in ("head", "left"):
            tracker.pose(
                PoseStamped(ts=now, frame_id=name, position=Vector3(*POSITIONS[name])), now
            )
        tracker.pose(
            PoseStamped(ts=10, frame_id="right", position=Vector3(*POSITIONS["right"])), now
        )
    assert not tracker.fresh(10.0 + THREE_POINT_TIMEOUT + 0.05)


def test_out_of_order_complete_frames_never_roll_back_targets():
    tracker = ThreePointReference()
    sample(tracker)
    tracker.calibrate(ROBOT, 10)
    sample(tracker, now=10.04, delta=[0, 0.1, 0])
    sample(tracker, now=10.02, delta=[0, -0.1, 0])
    expected = _expected_hand(POSITIONS["left"]) + HAND_SCALE * np.array([0.0, 0.0, 0.1])
    np.testing.assert_allclose(tracker.targets()[0][:3], expected, atol=1e-6)


def test_three_point_tracks_without_grips_and_ramps_out_cleanly_on_timeout(mocker):
    reference = WebXRReference()
    policy = mocker.Mock()
    sample(reference.three_point)
    held = click(reference, 10.0)
    command = np.array([0.1, 0, 0], dtype=np.float32)
    np.testing.assert_array_equal(reference.tick(policy, command, 10.0, ROBOT), command)
    assert reference.mode == "three_point"
    # Entry frame matches ROBOT FK exactly (t=10.0, alpha=0).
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
    # Advance past entry ramp so targets reach full anatomical pose.
    for step in range(1, 35):
        t = 10.0 + step * 0.02
        sample(reference.three_point, now=t, delta=[0, 0.1, 0])
        reference.buttons(Buttons(), t, enabled=True)
        reference.tick(policy, command, t)
    assert reference.mode == "three_point"
    from dimos.control.sonic.webxr.reference import (
        SONIC_HAND_SCALE,
        SONIC_HAND_Z_OFFSET,
        SONIC_VR_WRIST_OFFSETS,
    )

    dx, dy, dz = np.asarray(POSITIONS["left"]) - np.asarray(POSITIONS["head"])
    expected_left = (
        ROBOT[2, :3]
        + np.array([0.0, 0.0, SONIC_HAND_Z_OFFSET])
        + SONIC_HAND_SCALE * (np.array([-dz, -dx, dy]) + np.array([0.0, 0.0, 0.1]))
        + np.asarray(SONIC_VR_WRIST_OFFSETS[0])
    )
    np.testing.assert_allclose(
        policy.set_vr_3point.call_args.args[0][:3], expected_left, atol=1e-5
    )

    # Timeout enters smooth exit ramp instead of snapping immediately.
    t_timeout = 10.68 + THREE_POINT_TIMEOUT + 0.05
    reference.tick(policy, command, t_timeout)
    assert reference.mode == "three_point_returning"
    reference.tick(policy, command, t_timeout + EXIT_RAMP_SECONDS + 0.05)
    assert reference.mode == "planner"
    policy.clear_vr_3point.assert_called_once()

    # Held click does not auto-resume; fresh click re-enters.
    t_resume = t_timeout + EXIT_RAMP_SECONDS + 0.1
    sample(reference.three_point, now=t_resume)
    reference.buttons(held, t_resume, enabled=True)
    reference.tick(policy, command, t_resume, ROBOT)
    assert reference.mode == "planner"
    click(reference, t_resume + 0.02)
    reference.tick(policy, command, t_resume + 0.02, ROBOT)
    assert reference.mode == "three_point"


def test_three_point_can_stop_with_a_second_stick_click_and_ramps_smoothly(mocker):
    reference = WebXRReference()
    policy = mocker.Mock()
    sample(reference.three_point)
    click(reference, 10.0)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.0, ROBOT)
    click(reference, 10.02)
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.02)
    assert reference.mode == "three_point_returning"
    reference.tick(policy, np.zeros(3, dtype=np.float32), 10.02 + EXIT_RAMP_SECONDS + 0.05)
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


def test_operator_walking_and_sitting_down_leashes_and_recenters_anchor():
    """Walking ~5 m across the room and sitting down after calibrating must
    never pin hands/torso to clip rails; head_origin leashes immediately and
    smoothly recenters to the operator's new seated head position."""
    tracker = ThreePointReference()
    sample(tracker, now=10.0)
    tracker.calibrate(ROBOT, 10.0)

    # Walk 5 m back/left and sit 0.55 m lower (reproducing the real G1 session).
    room_shift = np.array([-3.0, -0.55, 4.5], dtype=np.float64)
    now = 11.0
    for step in range(200):  # 4.0 s at 50 Hz
        now = 11.0 + step * 0.02
        for name, base_pos in POSITIONS.items():
            tracker.pose(
                PoseStamped(
                    ts=now,
                    frame_id=name,
                    position=Vector3(*(np.asarray(base_pos) + room_shift)),
                    orientation=Quaternion(0, 0, 0, 1),
                ),
                now,
            )
        positions, _ = tracker.targets(now)
        pts = positions.reshape(3, 3)
        # Hands must stay comfortably inside workspace bounds, never rail-pinned.
        assert np.all(pts[0] > np.array([-0.14, -0.54, -0.24]))
        assert np.all(pts[0] < np.array([0.57, 0.54, 0.57]))
        assert np.all(pts[1] > np.array([-0.14, -0.54, -0.24]))
        assert np.all(pts[1] < np.array([0.57, 0.54, 0.57]))

    # After settling seated, torso head target returns to neutral entry FK and
    # both hands return to their canonical neutral anatomical offsets.
    np.testing.assert_allclose(pts[2], ROBOT[2, :3], atol=0.02)
    np.testing.assert_allclose(pts[0], _expected_hand(POSITIONS["left"]), atol=0.02)
    np.testing.assert_allclose(pts[1], _expected_hand(POSITIONS["right"]), atol=0.02)

    # Once recentered, leaning 10 cm forward from the new chair moves torso
    # without pulling stationary hands backward.
    lean_now = now + 0.02
    for name, base_pos in POSITIONS.items():
        offset = np.array([0.0, 0.0, -0.10]) if name == "head" else np.zeros(3)
        tracker.pose(
            PoseStamped(
                ts=lean_now,
                frame_id=name,
                position=Vector3(*(np.asarray(base_pos) + room_shift + offset)),
                orientation=Quaternion(0, 0, 0, 1),
            ),
            lean_now,
        )
    lean_pts = tracker.targets(lean_now)[0].reshape(3, 3)
    np.testing.assert_allclose(lean_pts[0], pts[0], atol=1e-6)
    np.testing.assert_allclose(lean_pts[1], pts[1], atol=1e-6)
    assert lean_pts[2, 0] - pts[2, 0] == pytest.approx(HAND_SCALE * 0.10, abs=1e-4)


def test_sonic_webxr_three_point_projects_vr_wrist_offsets_and_full_reach():
    """SONIC mode-1 virtual landmarks sit 18 cm forward of wrist_yaw_link;
    projecting by R_wrist @ [0.18, -/+0.025, 0] puts the physical wrist at the
    operator's full reach and pivots cleanly during top-down grasps."""
    from dimos.control.sonic.webxr.reference import (
        SONIC_HAND_SCALE,
        SONIC_HAND_Z_OFFSET,
        SONIC_VR_WRIST_OFFSETS,
    )

    ref = WebXRReference()
    tracker = ref.three_point
    sample(tracker, now=10.0)
    tracker.calibrate(ROBOT, 10.0)

    # Operator stretches both arms fully forward (+0.55 m in front of headset = WebXR -Z).
    t_reach = 11.0
    for name, pos in (
        ("head", [0.0, 1.60, 0.0]),
        ("left", [-0.22, 1.42, -0.55]),
        ("right", [0.22, 1.42, -0.55]),
    ):
        tracker.pose(PoseStamped(ts=t_reach, frame_id=name, position=Vector3(*pos)), t_reach)
    pts = tracker.targets(t_reach)[0].reshape(3, 3)
    # Physical wrist target X = 0.80 * 0.55 = 0.44 m; SONIC VR landmark = 0.44 + 0.18 = 0.62 m
    # (must NOT be clipped at the old 0.58 m rail!).
    expected_x = ROBOT[2, 0] + SONIC_HAND_SCALE * 0.55 + SONIC_VR_WRIST_OFFSETS[0][0]
    expected_z = ROBOT[2, 2] + SONIC_HAND_Z_OFFSET + SONIC_HAND_SCALE * (-0.18)
    assert pts[0, 0] == pytest.approx(expected_x, abs=1e-5)
    assert pts[1, 0] == pytest.approx(expected_x, abs=1e-5)
    assert pts[0, 2] == pytest.approx(expected_z, abs=1e-5)

    # Pitching the left controller down 70 deg (WebXR -X pitch) rotates the +18 cm
    # offset downward along wrist +X rather than leaving it horizontal.
    t_pitch = 11.02
    pitch_down_webxr = Rotation.from_euler("x", -70, degrees=True).as_quat()
    tracker.pose(
        PoseStamped(
            ts=t_pitch,
            frame_id="left",
            position=Vector3(-0.22, 1.42, -0.55),
            orientation=Quaternion(*pitch_down_webxr),
        ),
        t_pitch,
    )
    for name, pos in (("right", [0.22, 1.42, -0.55]), ("head", [0.0, 1.60, 0.0])):
        tracker.pose(PoseStamped(ts=t_pitch, frame_id=name, position=Vector3(*pos)), t_pitch)
    pts_down = tracker.targets(t_pitch)[0].reshape(3, 3)
    # Virtual point drops by ~0.18 * sin(70 deg) ~= 0.169 m relative to horizontal.
    assert pts_down[0, 2] - pts[0, 2] == pytest.approx(-0.18 * np.sin(np.radians(70)), abs=1e-4)
    assert pts_down[0, 0] - pts[0, 0] == pytest.approx(
        0.18 * (np.cos(np.radians(70)) - 1.0), abs=1e-4
    )


def test_leaning_head_forward_tilts_torso_orientation_consistently():
    tracker = ThreePointReference()
    sample(tracker, now=10.0)
    tracker.calibrate(ROBOT, 10.0)
    sample(tracker, now=11.0, head_delta=[0.0, -0.05, -0.20])
    _, orn = tracker.targets(11.0)
    torso_rot = Rotation.from_quat(orn.reshape(3, 4)[2], scalar_first=True)
    roll, pitch, yaw = torso_rot.as_euler("xyz", degrees=True)
    assert abs(roll) < 1e-4
    assert abs(yaw) < 1e-4
    expected_pitch_deg = np.degrees(np.arctan2(HAND_SCALE * 0.20, 0.35))
    assert pitch == pytest.approx(expected_pitch_deg, abs=1e-3)
