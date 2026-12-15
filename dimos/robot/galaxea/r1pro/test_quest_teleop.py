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

"""The Quest rules: calibrated reach, grip, fine motion, the jump guard, chassis control, the torso
and the arm driver's resume."""

import json
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation, Slerp

from dimos.control.motion_limits import MotionLimiter
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.std_msgs.String import String
from dimos.robot.galaxea.r1pro._connection_test_fakes import LocalTransport
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_quest_teleop import quest_teleop_blueprint
from dimos.robot.galaxea.r1pro.config import R1PRO_HOME_POSE
from dimos.robot.galaxea.r1pro.joylo import TORSO, UPPER
from dimos.robot.galaxea.r1pro.motion import motion_groups
from dimos.robot.galaxea.r1pro.quest_teleop import HOME_SPEED, R1ProQuestTeleop
from dimos.teleop.joystick import JoystickTeleopMapper
from dimos.teleop.webxr.controller_types import Hand

# The operator faces the headset world's +y (robot axes): 90 deg left of its forward.
FACING = Rotation.from_euler("z", 90, degrees=True)
FORWARD, LEFT, UP = FACING.apply([1.0, 0, 0]), FACING.apply([0, 1.0, 0]), np.array([0, 0, 1.0])
MIDDLE = np.array([0.3, -0.2, 1.4])
SHOULDER = {"left": MIDDLE + 0.18 * LEFT, "right": MIDDLE - 0.18 * LEFT}
REACH_M = 0.6
WEBXR_FROM_ROBOT = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
JOINTS = {name: R1PRO_HOME_POSE[name.removeprefix("r1pro/")] for name in UPPER}
X = np.array([1.0, 0, 0])


class Operator:
    """Both Quest controllers and the robot's joints, sent to the module at each tick."""

    def __init__(self, module: R1ProQuestTeleop) -> None:
        self.m = module
        self.clock = 0.0
        self.hands = {s: (SHOULDER[s] + 0.3 * FORWARD - 0.3 * UP, FACING) for s in SHOULDER}
        self.joy = {
            s: {"trigger": 0.0, "grip": 0.0, "stick": 0, "stick_y": 0.0, "x": 0, "y": 0}
            for s in SHOULDER
        }
        self.joints = dict(JOINTS)  # what the robot reports, rad
        self.joy_offset = 0.0  # the headset's clock minus the robot's, s

    def tick(self, count: int = 1) -> None:
        m = self.m
        for _ in range(count):
            self.clock += 0.02
            m._on_feedback(
                JointState(
                    ts=time.time(), name=list(self.joints), position=list(self.joints.values())
                )
            )
            for side, (position, turn) in self.hands.items():
                # Back to the browser's axes, undoing the module's +-90 deg grip turn.
                grip = Rotation.from_euler("z", 90 if side == "left" else -90, degrees=True)
                webxr = Rotation.from_matrix(WEBXR_FROM_ROBOT @ turn.as_matrix()) * grip.inv()
                m._on_pose(
                    PoseStamped(
                        ts=time.time(),
                        frame_id=side,
                        position=(WEBXR_FROM_ROBOT @ position).tolist(),
                        orientation=webxr.as_quat().tolist(),
                    )
                )
                j = self.joy[side]
                pressed = [j["trigger"] > 0.5, j["grip"] > 0.5, 0, j["stick"], j["x"], j["y"]]
                m._on_joy(
                    Joy(
                        ts=time.time() + self.joy_offset,
                        frame_id=side,
                        axes=[0.0, j["stick_y"], j["trigger"], j["grip"]],
                        buttons=[int(b) for b in pressed],
                    )
                )
            with m._lock:  # one pass of the module's 50 Hz loop
                m._expire_stale_state(time.monotonic())
                m._handle_engage()
                for hand in Hand:
                    if m._should_publish(hand):
                        pose = m._get_output_pose(hand)
                        if pose is not None:
                            m._publish_msg(hand, pose)
                m._publish_button_state(m._controllers[Hand.LEFT], m._controllers[Hand.RIGHT])

    def silence(self, seconds: float = 0.5) -> None:
        """Both controllers silent for seconds, past input_timeout_s: one loop pass without input."""
        m = self.m
        self.clock += seconds
        with m._lock:
            m._expire_stale_state(time.monotonic() + 1.0)
            m._handle_engage()
            m._publish_button_state(m._controllers[Hand.LEFT], m._controllers[Hand.RIGHT])

    def drive_bit(self) -> bool:
        """The right stick bit the coordinator passes chassis and torso commands on."""
        return bool(self.m.teleop_buttons.transport.sent[-1].right_thumbstick)

    def arms(self) -> dict[str, float]:
        """The last arm joint targets sent, rad by joint name."""
        command = self.m.webxr_arm_command.transport.sent[-1]
        return dict(zip(command.name, command.position, strict=True))

    def torso(self) -> list[float]:
        """The last torso target sent: joints 1-4 in rad."""
        command = self.m.webxr_torso_command.transport.sent[-1]
        assert command.name == list(TORSO)
        return list(command.position)

    def move(self, side: str, position: np.ndarray, turn: Rotation | None = None) -> None:
        """Move a hand in steps of at most 5 cm, as a real hand moves between samples."""
        start, start_turn = self.hands[side]
        slerp = Slerp([0, 1], Rotation.concatenate([start_turn, turn or start_turn]))
        steps = max(1, int(np.ceil(np.linalg.norm(position - start) / 0.05)))
        for i in range(1, steps + 1):
            self.hands[side] = (start + i / steps * (position - start), slerp(i / steps))
            self.tick()

    def calibrate(self) -> None:
        self.joy["left"]["stick"] = 1
        self.tick()
        self.joy["left"]["stick"] = 0
        for pose in (SHOULDER, {s: SHOULDER[s] + REACH_M * FORWARD for s in SHOULDER}):
            for side in SHOULDER:
                self.move(side, pose[side], FACING)
            self.tick(12)  # still for 0.24 s
            for side in SHOULDER:
                self.joy[side]["trigger"] = 1.0
            self.tick()
            for side in SHOULDER:
                self.joy[side]["trigger"] = 0.0
        assert self.status()["calibration"] == "calibrated"

    def engage(self, side: str = "left") -> tuple[np.ndarray, Rotation]:
        """Bring the hand to where the calibration puts the robot's tool, then grip."""
        g, tool = self.m._geometry[side], self.measured(side)
        turn = Rotation.from_matrix(tool[:3, :3])
        wrist = tool[:3, 3] + turn.apply(g.tool_to_wrist)
        out = (wrist - np.asarray(g.shoulder)) / self.m._calibration.scale[side]
        hand = (
            SHOULDER[side] + FACING.apply(out),
            FACING * turn * Rotation.from_quat(g.neutral_orientation).inv(),
        )
        self.move(side, *hand)
        self.joy[side]["grip"] = 1.0
        self.tick()
        assert self.status()[side] == "following"
        return hand

    def status(self) -> dict:
        return json.loads(self.m.quest_teleop_status.transport.sent[-1].data)

    def target(self, side: str = "left") -> np.ndarray:
        """The tool pose the arm was last sent, in the robot's body frame."""
        output = self.m.left_controller_output if side == "left" else self.m.right_controller_output
        pose = output.transport.sent[-1]
        target = np.eye(4)
        target[:3, :3] = Rotation.from_quat(pose.orientation.to_list()).as_matrix()
        target[:3, 3] = pose.position.to_list()
        return np.linalg.inv(self.m._fk(self.m._body_chain, JOINTS)) @ target

    def measured(self, side: str = "left") -> np.ndarray:
        m = self.m
        return np.linalg.inv(m._fk(m._body_chain, JOINTS)) @ m._fk(m._tool_chains[side], JOINTS)

    def wrist(self, tool: np.ndarray, side: str = "left") -> np.ndarray:
        turn = Rotation.from_matrix(tool[:3, :3])
        return tool[:3, 3] + turn.apply(self.m._geometry[side].tool_to_wrist)


@pytest.fixture
def operator(mocker):
    (atom,) = quest_teleop_blueprint().blueprints
    module = R1ProQuestTeleop(**{**atom.kwargs, "calibrate_hold_s": 0.0})
    for name in {**module.inputs, **module.outputs}:
        module.set_transport(name, LocalTransport())
    op = Operator(module)
    # The module's clock moves 20 ms per tick, as its 50 Hz loop does.
    mocker.patch(
        "dimos.robot.galaxea.r1pro.quest_teleop.time",
        SimpleNamespace(time=time.time, monotonic=lambda: op.clock),
    )
    try:
        yield op
    finally:
        module.stop()


def test_full_reach_maps_to_robot_reach_and_moves_turn_with_the_operator(operator):
    op = operator
    op.calibrate()
    g, scale = op.m._geometry["left"], op.m._calibration.scale["left"]
    assert op.status()["scale"]["left"] == pytest.approx(g.reach_m / REACH_M, abs=1e-3)
    op.engage()
    op.move("left", SHOULDER["left"] + REACH_M * FORWARD, FACING)
    full = op.target()
    assert op.wrist(full) == pytest.approx(np.asarray(g.shoulder) + g.reach_m * X, abs=1e-6)
    neutral = Rotation.from_quat(g.neutral_orientation)
    assert (Rotation.from_matrix(full[:3, :3]) * neutral.inv()).magnitude() < 1e-6
    # Back 6 cm, left 4 cm, up 4 cm and 10 deg about the operator's forward.
    hand = SHOULDER["left"] + REACH_M * FORWARD - 0.06 * FORWARD + 0.04 * LEFT + 0.04 * UP
    op.move("left", hand, Rotation.from_rotvec(np.radians(10) * FORWARD) * FACING)
    moved = op.target()
    step = op.wrist(moved) - op.wrist(full)
    assert step == pytest.approx(scale * np.array([-0.06, 0.04, 0.04]), abs=1e-6)
    turn = Rotation.from_matrix(moved[:3, :3]) * Rotation.from_matrix(full[:3, :3]).inv()
    assert turn.as_rotvec() == pytest.approx([np.radians(10), 0, 0], abs=1e-6)


def test_a_grip_press_starts_the_arm_from_where_the_tool_is(operator):
    op = operator
    op.calibrate()
    scale = op.m._calibration.scale["left"]
    # Far from the tool, inside the reach sphere.
    start = SHOULDER["left"] + 0.3 * FORWARD - 0.1 * UP
    op.move("left", start)
    op.joy["left"]["grip"] = 1.0
    op.tick()
    assert op.status()["left"] == "following"
    assert op.target() == pytest.approx(op.measured(), abs=1e-6)
    buttons = op.m.teleop_buttons.transport.sent[-1]
    assert buttons.left_grip and buttons.right_grip  # the IK's deadman wants both
    assert op.target("right") == pytest.approx(op.measured("right"), abs=1e-6)
    op.move("left", start - 0.05 * FORWARD)
    expected = op.measured()
    expected[:3, 3] -= scale * 0.05 * X
    assert op.target() == pytest.approx(expected, abs=1e-6)
    op.joy["left"]["grip"] = 0.0
    op.move("left", start - 0.2 * FORWARD)
    op.joy["left"]["grip"] = 1.0
    op.tick()
    assert op.status()["left"] == "following"
    assert op.target() == pytest.approx(op.measured(), abs=1e-6)


def test_a_grip_ties_the_hand_wherever_the_operator_stands(operator):
    op = operator
    op.calibrate()
    scale = op.m._calibration.scale["left"]
    # The operator stepped 0.5 m forward since calibrating: the hand is past the calibrated reach.
    start = SHOULDER["left"] + 0.8 * FORWARD - 0.1 * UP
    op.move("left", start)
    op.joy["left"]["grip"] = 1.0
    op.tick()
    op.move("left", start - 0.05 * FORWARD)
    expected = op.measured()
    expected[:3, 3] -= scale * 0.05 * X
    assert op.target() == pytest.approx(expected, abs=1e-6)


def test_reset_forward_turns_the_robots_forward_to_the_head_without_a_jump(operator):
    op = operator

    def reset(head: Rotation) -> str:  # the head's turn, sent in the browser's axes
        webxr = WEBXR_FROM_ROBOT @ head.as_matrix() @ WEBXR_FROM_ROBOT.T
        return op.m.reset_forward(Rotation.from_matrix(webxr).as_quat().tolist())

    assert reset(FACING) == "calibrate first; nothing changed"
    op.calibrate()
    start, turn = op.engage()
    scale, before = op.m._calibration.scale["left"], op.target()
    # The operator turned 40 deg right of the calibration; the head also looks 30 deg down.
    assert reset(Rotation.from_euler("ZY", [50, 30], degrees=True)) == "turned 40° right"
    op.tick()
    assert op.status()["forward"] == "turned 40° right"
    assert op.target() == pytest.approx(before, abs=1e-6)
    # Back 5 cm and 10 deg about the new forward: the tool goes back and turns about the robot's.
    forward = Rotation.from_euler("z", 50, degrees=True).apply(X)
    op.move("left", start - 0.05 * forward, Rotation.from_rotvec(np.radians(10) * forward) * turn)
    moved = op.target()
    assert op.wrist(moved) - op.wrist(before) == pytest.approx(-scale * 0.05 * X, abs=1e-6)
    turned = Rotation.from_matrix(moved[:3, :3]) * Rotation.from_matrix(before[:3, :3]).inv()
    assert turned.as_rotvec() == pytest.approx([np.radians(10), 0, 0], abs=1e-6)


def test_a_target_past_the_arms_reach_is_pulled_in_to_it(operator):
    op = operator
    op.calibrate()
    # Tied 0.3 m out with the elbow bent, then out to full reach: the target passes the arm's.
    op.move("left", SHOULDER["left"] + 0.3 * FORWARD - 0.1 * UP)
    op.joy["left"]["grip"] = 1.0
    op.tick()
    op.move("left", SHOULDER["left"] + REACH_M * FORWARD)
    shoulder, (tool_to_centre, _) = np.asarray(op.m._geometry["left"].shoulder), op.m._reach["left"]

    def centre(tool: np.ndarray) -> np.ndarray:  # the wrist centre, from the shoulder
        return tool[:3, :3] @ tool_to_centre + tool[:3, 3] - shoulder

    wanted, sent = op.m._arms["left"].target, op.target()
    # The R1 Pro's straight arm, shoulder to wrist centre: 0.31 m upper arm, 0.258 m forearm.
    reach = 0.56805
    assert np.linalg.norm(centre(wanted)) > reach + 0.05
    assert np.linalg.norm(centre(sent)) == pytest.approx(reach, abs=1e-6)
    assert np.cross(centre(sent), centre(wanted)) == pytest.approx(np.zeros(3), abs=1e-9)
    assert sent[:3, :3] == pytest.approx(wanted[:3, :3], abs=1e-9)


def test_fine_scales_position_from_the_press_without_jumps(operator):
    op = operator
    op.calibrate()
    start, _ = op.engage()
    scale, fine = op.m._calibration.scale["left"], op.m.config.fine_scale
    at_press = op.target()
    op.joy["left"]["x"] = 1
    op.tick()
    assert op.status()["left"] == "fine"
    assert op.target() == pytest.approx(at_press, abs=1e-6)
    # Back toward the body, inside the reach sphere, so nothing is clipped.
    op.move("left", start - 0.08 * FORWARD)
    expected = at_press.copy()
    expected[:3, 3] -= fine * scale * 0.08 * X
    assert op.target() == pytest.approx(expected, abs=1e-6)
    op.joy["left"]["x"] = 0
    op.tick()
    assert op.target() == pytest.approx(expected, abs=1e-6)
    op.move("left", start - 0.12 * FORWARD)
    expected[:3, 3] -= scale * 0.04 * X
    assert op.target() == pytest.approx(expected, abs=1e-6)


def test_a_hand_jump_pauses_the_arm_until_the_grip_is_pressed_again(operator):
    op = operator
    op.calibrate()
    start, turn = op.engage()
    op.hands["left"] = (start + 0.2 * UP, turn)
    op.tick()
    assert op.status()["left"] == "paused: hand jumped, let go of the grip"
    assert not op.m.teleop_buttons.transport.sent[-1].left_grip
    op.move("left", start)
    assert op.status()["left"].startswith("paused")
    op.joy["left"]["grip"] = 0.0
    op.tick()
    op.joy["left"]["grip"] = 1.0
    op.tick()
    assert op.status()["left"] == "following"


def test_sticks_move_the_body_only_while_chassis_control_is_on(operator):
    op = operator
    op.joy["right"]["stick_y"] = -1.0  # right stick held forward throughout
    op.joy["right"]["stick"] = 1  # pressed in, the old drive clutch
    op.tick(3)
    assert op.status()["drive"] == "off" and not op.drive_bit()
    assert not op.m.webxr_torso_command.transport.sent
    op.joy["right"]["stick"] = 0
    op.joy["right"]["y"] = 1  # B is the arms' home, not chassis control
    op.tick()
    op.joy["right"]["y"] = 0
    op.tick()
    assert op.status()["drive"] == "off" and not op.drive_bit()
    op.joy["left"]["y"] = 1  # Y
    op.tick()
    assert op.status()["drive"] == "on: torso lift" and op.drive_bit()
    assert op.m.webxr_torso_command.transport.sent
    # A gap under 2 s: the chassis and torso stop, chassis control stays on, and Y still
    # held when input returns is not a new tap.
    sent = len(op.m.webxr_torso_command.transport.sent)
    op.silence(1.9)
    assert op.status()["drive"] == "on: torso lift" and not op.drive_bit()
    assert len(op.m.webxr_torso_command.transport.sent) == sent
    op.tick()
    assert op.status()["drive"] == "on: torso lift" and op.drive_bit()
    # Silent for over 2 s: off. Input returns with Y still held: nothing until Y is tapped again.
    op.silence(2.05)
    assert op.status()["drive"] == "off" and not op.drive_bit()
    sent = len(op.m.webxr_torso_command.transport.sent)
    op.tick(3)
    assert op.status()["drive"] == "off" and not op.drive_bit()
    assert len(op.m.webxr_torso_command.transport.sent) == sent
    op.joy["left"]["y"] = 0
    op.tick()
    op.joy["left"]["y"] = 1
    op.tick()
    assert op.status()["drive"] == "on: torso lift" and op.drive_bit()


def test_a_held_with_chassis_control_on_boosts_the_drive_and_turn_speeds_until_it_ends(operator):
    op = operator
    limiter = MotionLimiter(motion_groups())  # the coordinator's shared speeds: 0.3 m/s, 0.6 rad/s
    op.m._motion_limits = SimpleNamespace(
        get_motion_limits=lambda: {n: g.model_dump() for n, g in limiter.settings().items()},
        set_motion_limits=lambda r: {n: g.model_dump() for n, g in limiter.set_rates(r).items()},
    )

    def tick(count: int = 1) -> tuple[float, float]:
        op.tick(count)
        for thread in threading.enumerate():
            if thread.name == "r1pro-quest-boost":
                thread.join(timeout=5)
        speeds = limiter.settings()
        return speeds["base_speed"].rate, speeds["yaw_speed"].rate

    op.calibrate()
    op.engage("right")
    op.joy["right"]["x"] = 1  # A, chassis control off: fine for the right arm
    assert tick() == (0.3, 0.6) and op.status()["right"] == "fine"
    op.joy["left"]["y"] = 1  # Y: chassis control on, A now boosts and is not fine
    assert tick() == (0.5, 1.2) and op.status()["right"] == "following"
    op.joy["left"]["y"] = 0
    op.joy["right"]["x"] = 0
    assert tick() == (0.3, 0.6)
    op.joy["right"]["x"] = 1
    assert tick() == (0.5, 1.2)
    op.silence()  # a short gap ends boost; A still held after it boosts again
    assert tick(0) == (0.3, 0.6) and op.status()["drive"] == "on: torso lift"
    assert tick() == (0.5, 1.2)
    op.joy["left"]["y"] = 1  # Y: chassis control off
    assert tick() == (0.3, 0.6) and op.status()["right"] == "fine"
    op.joy["left"]["y"] = 0
    tick()
    op.joy["left"]["y"] = 1
    assert tick() == (0.5, 1.2)
    op.joy["left"]["stick"] = 1  # calibration starts: chassis control off
    assert tick() == (0.3, 0.6) and op.status()["drive"] == "off"


def test_sticks_stamped_by_a_headset_clock_far_from_the_robots_still_drive(operator):
    op = operator
    mapper = JoystickTeleopMapper(enable_button=None)  # as R1ProWebXRJoystick in the entry
    joys = {"left_joy": op.m.left_joy.transport, "right_joy": op.m.right_joy.transport}
    for name in (*mapper.inputs, *mapper.outputs):
        mapper.set_transport(name, joys.get(name) or LocalTransport())
    mapper.start()
    try:
        op.joy_offset = -5.0
        op.joy["left"]["stick_y"] = -1.0  # left stick forward
        op.tick()
        twist = mapper.base_twist.transport.sent[-1]
        assert twist.linear.x == pytest.approx(mapper.config.base_linear_speed)
    finally:
        mapper.stop()


def test_b_held_brings_the_arms_home_and_letting_go_stops_them(operator):
    op = operator
    j1, j4 = "r1pro/left_arm_joint1", "r1pro/left_arm_joint4"
    op.joints[j1] += 0.5
    op.joints[j4] -= 0.2
    step = HOME_SPEED * 0.02  # the farthest joint's move per 20 ms tick, rad
    op.joy["right"]["y"] = 1  # B held
    op.tick()
    assert (op.status()["left"], op.status()["right"]) == ("moving home", "at home")
    assert len(op.m.driver_resume.transport.sent) == 1
    # From the measured joints, the farthest at HOME_SPEED and the others in step with it.
    assert op.arms()[j1] == pytest.approx(op.joints[j1] - step)
    assert op.arms()[j4] == pytest.approx(op.joints[j4] + 0.4 * step)
    op.tick(4)
    assert op.arms()[j1] == pytest.approx(op.joints[j1] - 5 * step)
    op.joy["right"]["y"] = 0
    sent = len(op.m.webxr_arm_command.transport.sent)
    op.tick(3)
    assert len(op.m.webxr_arm_command.transport.sent) == sent
    assert op.status()["left"] != "moving home"
    # Held again: from the measured joints again, then on to home, where it stays.
    op.joy["right"]["y"] = 1
    op.tick()
    assert op.arms()[j1] == pytest.approx(op.joints[j1] - step)
    op.tick(80)
    assert op.status()["left"] == "at home"
    assert op.arms()[j1] == JOINTS[j1] and op.arms()[j4] == JOINTS[j4]


def test_right_stick_click_switches_torso_lift_and_tilt(operator):
    op = operator
    rates, (l1, l2) = op.m._joylo, op.m.config.torso_link_lengths
    op.tick()  # Y is seen released first; a Y held at the first sample is not a tap
    op.joy["left"]["y"] = 1
    op.tick()  # chassis control on: the torso target starts at the measured torso, straight up
    op.joy["left"]["y"] = 0
    op.joy["right"]["stick_y"] = 1.0  # back: lower
    op.tick(10)
    a, b, c, yaw = op.torso()
    assert l1 * np.cos(a) + l2 * np.cos(a + b) == pytest.approx(
        l1 + l2 - 10 * rates.height_rate * 0.02
    )
    assert a + b - c == pytest.approx(0.0, abs=1e-9)  # the upper body keeps its pitch
    op.joy["right"]["stick_y"] = 0.0
    op.joy["right"]["stick"] = 1
    op.tick()
    op.joy["right"]["stick"] = 0
    assert op.status()["drive"] == "on: torso tilt"
    op.joy["right"]["stick_y"] = -1.0  # forward: lean forward
    op.tick(10)
    tilted = op.torso()
    assert tilted[:2] == pytest.approx([a, b], abs=1e-12) and tilted[3] == yaw
    assert tilted[0] + tilted[1] - tilted[2] == pytest.approx(10 * rates.pitch_rate * 0.02)
    op.joy["right"]["stick_y"] = 0.0
    op.joy["right"]["stick"] = 1
    op.tick()
    assert op.status()["drive"] == "on: torso lift"


def test_a_driver_hold_for_a_gap_in_targets_is_resumed_while_the_grip_is_held(operator):
    op = operator
    op.calibrate()
    op.engage()
    resumes = op.m.driver_resume.transport.sent
    assert len(resumes) == 1  # the grip press
    op.tick(30)

    def driver(status: str, ticks: int) -> None:
        for _ in range(ticks):  # the driver reports at least every 0.25 s
            op.m._on_driver_status(String(status))
            op.tick()

    gap = "torso=active,left=target-timeout,right=active"
    driver(gap, 1)
    assert len(resumes) == 2
    driver(gap, 20)  # at most one resume per RESUME_INTERVAL_S
    assert len(resumes) == 2
    driver(gap, 10)
    assert len(resumes) == 3
    # A hold for anything else, on any part, waits for the operator's next grip press.
    driver("torso=active,left=target-timeout,right=invalid-feedback", 30)
    assert len(resumes) == 3
    op.joy["left"]["grip"] = 0.0
    driver(gap, 30)
    assert len(resumes) == 3
