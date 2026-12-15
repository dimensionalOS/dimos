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

"""Quest controllers move the R1 Pro's arms, each arm on its own grip, and drive its chassis and torso.

A two-pose calibration ties the operator's shoulders and reach to the robot's,
so the operator's full reach is the robot's full reach. Each grip then moves
its own arm while the other arm holds where it is.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field, replace
import json
import math
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from reactivex.disposable import Disposable
from scipy.spatial.transform import Rotation

from dimos.control.motion_limits import MotionLimitsSpec
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.std_msgs.String import String
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.galaxea.r1pro.config import r1pro_home_joints
from dimos.robot.galaxea.r1pro.joylo import ARMS, TORSO, JoyloConfig, torso_step
from dimos.robot.galaxea.r1pro.motion import SpeedBoost
from dimos.teleop.joycon.mapping import apply_deadzone
from dimos.teleop.utils.teleop_transforms import WEBXR_TO_ROBOT_FRAME
from dimos.teleop.webxr.arm_calibration import (
    INPUT_MAX_AGE_S,
    SIDES,
    ArmAnchors,
    CalibrationPose,
    RobotArmGeometry,
    Side,
    arm_targets,
    head_frame,
    reach_scale,
    relative_pose,
)
from dimos.teleop.webxr.controller_types import Buttons, Hand, WebXRControllerState
from dimos.teleop.webxr.extensions import ArmTeleopModule, push_jpeg_bytes
from dimos.teleop.webxr.module import WebXRTeleopConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

POSE_WINDOW_S = 0.2  # a calibration pose is each hand's mean over this time (s)
POSE_MIN_SAMPLES = 3
FOLLOWING = ("following", "fine")
# Chassis control, as the status shows it: off, or on with what right stick up/down does.
DRIVE_OFF, DRIVE_LIFT, DRIVE_TILT = "off", "on: torso lift", "on: torso tilt"
# While B is held each arm goes to its home pose, its farthest joint at HOME_SPEED (rad/s).
HOME_SPEED = 0.35
ARM_JOINTS: dict[Side, tuple[str, ...]] = {"left": ARMS[:7], "right": ARMS[7:]}
HOME = {side: np.array(r1pro_home_joints(joints)) for side, joints in ARM_JOINTS.items()}
MOVING_HOME, AT_HOME = "moving home", "at home"
# The arm driver's word for an arm it holds because its targets stopped for 100 ms.
GAP_HOLD = "target-timeout"
# The driver reports its state at least every 0.25 s; an older report is not used (s).
DRIVER_STATUS_MAX_AGE_S = 0.5
# While a gap hold lasts, a resume goes out at most this often (s).
RESUME_INTERVAL_S = 0.5


class R1ProQuestTeleopConfig(WebXRTeleopConfig):
    """The robot's arm geometry and how the hands drive it.

    model and the frame names describe the robot as CalibratedArmConfig does;
    shoulder_offsets are in metres in each shoulder link, and reach_joints (rad)
    put each arm straight forward, which sets the robot's reach and tool turn.
    wrist_offsets put each wrist centre (where the last three joint axes meet),
    in metres in each wrist link.
    """

    model: RobotModel
    body_frame: str
    base_frame: str = "base_link"
    tool_frames: dict[Side, str]
    shoulder_frames: dict[Side, str]
    wrist_frames: dict[Side, str]
    shoulder_offsets: dict[Side, tuple[float, float, float]] = Field(default_factory=dict)
    wrist_offsets: dict[Side, tuple[float, float, float]] = Field(default_factory=dict)
    reach_joints: dict[str, float]
    # Hand-to-tool position scale is multiplied by this while X (left) / A (right) is held;
    # A only while chassis control is off.
    fine_scale: float = Field(default=0.25, gt=0, le=1)
    # A hand sample this far from the last one (m) pauses its arm until the grip is pressed again.
    jump_guard_m: float = Field(default=0.10, gt=0)
    # How long the left stick is held in to start or cancel calibration (s).
    calibrate_hold_s: float = Field(default=1.0, ge=0)
    # Chassis control goes off once a controller has been silent this long (s). Over a
    # shorter gap it stays on, while the chassis and torso stop until both are back.
    drive_gap_s: float = Field(default=2.0, gt=0)
    # The torso's two lower link lengths (m), as JoyloConfig.torso_link_lengths: the
    # torso lifts and tilts as JoyLo moves it, at JoyLo's rates and joint limits.
    torso_link_lengths: tuple[float, float]


@dataclass
class _Arm:
    """One arm's tie from hand to tool; positions in metres in the body frame."""

    state: str = "not calibrated"  # the word shown in the status
    # Target wrist = wrist_ref + scale x (calibrated wrist of the hand now - hand_ref).
    hand_ref: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))
    wrist_ref: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))
    turn: Rotation = field(default_factory=Rotation.identity)  # added after the calibrated turn
    scale: float = 1.0
    fine: bool = False
    need_release: bool = True  # the grip must be let go before a press counts
    jumped: bool = False
    hold: NDArray[np.float64] | None = None  # 4x4 tool pose this arm holds while not following
    target: NDArray[np.float64] | None = None  # 4x4 tool pose sent this tick
    sent: bool = False  # following with the deadman on at the last tick


@dataclass(frozen=True)
class _Calibration:
    frame: NDArray[np.float64]  # operator frame in the headset's world: x forward, z up
    anchors: dict[Side, ArmAnchors]
    scale: dict[Side, float]


def _side(hand: Hand) -> Side:
    return "left" if hand == Hand.LEFT else "right"


class R1ProQuestTeleop(ArmTeleopModule):
    """Quest controllers drive the R1 Pro's arms through the coordinator's IK, and its chassis and torso.

    Left stick held in starts calibration: hands on shoulders, then arms straight
    forward, each pose taken by pulling both triggers. Then a held grip moves its
    arm from where the tool is; X held (A for the right arm, only while chassis
    control is off) is fine motion, the trigger moves the jaw.
    Sends both tool targets in base_frame while any grip is held, as the IK wants,
    each pulled in to the arm's reach.

    Y tapped switches chassis control on or off; it starts off, and goes off once a
    controller has been silent for drive_gap_s. While on, the left stick drives and
    right stick sideways turns (both through R1ProWebXRJoystick), right stick
    up/down lifts the torso, or tilts it after a right stick click, and A held
    raises the shared Drive and Turn speeds to JoyLo's boost speeds. The right stick
    bit of teleop_buttons is chassis control with both controllers present: the
    coordinator passes the headset's chassis and torso commands only while it is set.

    B held brings both arms to their home pose in joint space, through the arm
    spring; letting go stops them where they are.

    reset_forward, called by the headset page, turns the calibrated forward to
    where the operator's head faces.
    """

    config: R1ProQuestTeleopConfig
    _motion_limits: MotionLimitsSpec
    robot_feedback: In[JointState]
    color_image: In[CompressedImage]
    # The arm driver's state per part, such as "torso=active,left=target-timeout,right=active".
    driver_status: In[String]
    driver_resume: Out[Header]
    quest_teleop_status: Out[String]
    webxr_pose_observed: Out[PoseStamped]
    webxr_joy_observed: Out[Joy]
    # Torso joint targets (rad), sent each tick while chassis control is on.
    webxr_torso_command: Out[JointState]
    # Arm joint targets (rad), sent each tick while B is held.
    webxr_arm_command: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        parents = {j.child_link: j for j in self.config.model.load().joints}

        def chain(link: str) -> tuple[JointDescription, ...]:
            joints = []
            while link != self.config.base_frame:
                joints.append(parents[link])
                link = parents[link].parent_link
            return tuple(reversed(joints))

        self._body_chain = chain(self.config.body_frame)
        self._tool_chains = {s: chain(self.config.tool_frames[s]) for s in SIDES}
        self._geometry = {s: self._arm_geometry(s, chain) for s in SIDES}
        self._reach = {s: self._reach_limit(s, chain) for s in SIDES}
        # When the arm driver's last status came (monotonic s), and its state per part.
        self._driver_status: tuple[float, dict[str, str]] = (-math.inf, {})
        self._resumed_at = -math.inf
        self._feedback: dict[str, tuple[float, float]] = {}
        self._samples: dict[Side, deque[tuple[float, NDArray[np.float64], NDArray[np.float64]]]]
        self._samples = {s: deque(maxlen=90) for s in SIDES}
        self._arms = {s: _Arm() for s in SIDES}
        self._calibration: _Calibration | None = None
        self._calibration_step = 0  # 1: hands on shoulders, 2: arms forward
        self._shoulders: dict[Side, NDArray[np.float64]] = {}
        self._calibration_word = "not calibrated"
        self._forward = "as calibrated"  # the status's word for the last reset_forward
        self._stick_down_at: float | None = None
        self._stick_used = False
        self._triggers_released = False
        self._body: NDArray[np.float64] | None = None
        self._session = False
        self._status_text = ""
        self._status_at = -math.inf
        self._drive = DRIVE_OFF
        # Whether Y and the right stick click were down last tick; True until seen released.
        self._drive_buttons = (True, True)
        self._joy_at = dict.fromkeys(Hand, -math.inf)  # when each controller's input last came
        self._torso: list[float] | None = None  # torso target (rad) while chassis control is on
        # Each arm's joint targets (rad) while B is held; None while it is not.
        self._home: dict[Side, NDArray[np.float64]] | None = None
        # JoyLo's settings: the torso's rates and limits, and the boost speeds.
        self._joylo = JoyloConfig(torso_link_lengths=self.config.torso_link_lengths)
        self._boost = SpeedBoost(
            "r1pro-quest-boost",
            {"base_speed": self._joylo.boost_base_speed, "yaw_speed": self._joylo.boost_yaw_speed},
            speeds=lambda: self._motion_limits.get_motion_limits(),
            change=lambda rates: self._motion_limits.set_motion_limits(rates),
        )
        joints = {j.name: j for j in self._joylo.model.load().joints}
        self._torso_limits: list[tuple[float, float]] = []
        for name in TORSO:
            lower, upper = joints[name].lower, joints[name].upper
            if lower is None or upper is None:
                raise ValueError(f"{name} has no position limits in JoyLo's model")
            self._torso_limits.append((lower, upper))

    def _arm_geometry(
        self, side: Side, chain: Callable[[str], tuple[JointDescription, ...]]
    ) -> RobotArmGeometry:
        """Shoulder point, reach (m) and tool turn of one robot arm stretched forward."""
        joints = self.config.reach_joints
        body = np.linalg.inv(self._fk(self._body_chain, joints))
        shoulder = body @ self._fk(chain(self.config.shoulder_frames[side]), joints)
        offset = np.asarray(self.config.shoulder_offsets.get(side, (0.0, 0.0, 0.0)))
        point = shoulder[:3, 3] + shoulder[:3, :3] @ offset
        tool = body @ self._fk(self._tool_chains[side], joints)
        wrist = body @ self._fk(chain(self.config.wrist_frames[side]), joints)
        return RobotArmGeometry(
            shoulder=tuple(point),
            reach_m=float(np.linalg.norm(wrist[:3, 3] - point)),
            neutral_orientation=tuple(Rotation.from_matrix(tool[:3, :3]).as_quat()),
            tool_to_wrist=tuple((np.linalg.inv(tool) @ wrist)[:3, 3]),
        )

    def _reach_limit(
        self, side: Side, chain: Callable[[str], tuple[JointDescription, ...]]
    ) -> tuple[NDArray[np.float64], float]:
        """The wrist centre in the tool frame, and its distance (m) from the shoulder, arm straight."""
        # Every joint at zero: the arm hangs straight.
        body = np.linalg.inv(self._fk(self._body_chain, {}))
        offset = (*self.config.wrist_offsets.get(side, (0.0, 0.0, 0.0)), 1.0)
        centre = body @ self._fk(chain(self.config.wrist_frames[side]), {}) @ offset
        tool = body @ self._fk(self._tool_chains[side], {})
        straight = float(np.linalg.norm(centre[:3] - self._geometry[side].shoulder))
        return (np.linalg.inv(tool) @ centre)[:3], straight

    def _within_reach(self, side: Side, tool: NDArray[np.float64]) -> NDArray[np.float64]:
        """The tool pose (body frame) moved toward the shoulder until its wrist centre is in reach."""
        tool_to_centre, reach = self._reach[side]
        out = tool[:3, :3] @ tool_to_centre + tool[:3, 3] - self._geometry[side].shoulder
        distance = float(np.linalg.norm(out))
        if distance <= reach:
            return tool
        moved = tool.copy()
        moved[:3, 3] -= out * (1.0 - reach / distance)
        return moved

    @staticmethod
    def _fk(
        chain: tuple[JointDescription, ...], positions: dict[str, float]
    ) -> NDArray[np.float64]:
        matrix = np.eye(4)
        for joint in chain:
            matrix = matrix @ joint.parent_from_child(positions.get(joint.name, 0.0))
        return matrix

    @rpc
    def start(self) -> None:
        self.register_disposable(Disposable(self.robot_feedback.subscribe(self._on_feedback)))
        self.register_disposable(Disposable(self.driver_status.subscribe(self._on_driver_status)))
        super().start()

    @rpc
    def stop(self) -> None:
        # Boost's speeds go back after the last tick, while the coordinator still answers.
        self._stop_control_loop()
        self._boost.stop()
        super().stop()

    @rpc
    def reset_forward(self, head_orientation: list[float]) -> str:
        """Make the robot's forward the way the operator's head faces now, and say what changed.

        head_orientation is the headset's turn as (x, y, z, w), in the WebXR space the
        controller poses come in (y up, -z ahead); only its level heading counts. Scale
        and shoulder marks stay, and an arm that follows is tied afresh, so it does not
        jump. Before calibration nothing changes. The answer is also the status's "forward".
        """
        # Where the head looks, turned into the robot's axes as the hand poses are.
        ahead = Rotation.from_quat(head_orientation).apply([0, 0, -1])
        ahead = WEBXR_TO_ROBOT_FRAME[:3, :3] @ ahead
        with self._lock:
            c = self._calibration
            if c is None:
                self._forward = "calibrate first; nothing changed"
                return self._forward
            yaw = math.atan2(ahead[1], ahead[0])
            was = math.atan2(c.frame[1, 0], c.frame[0, 0])
            turned = math.degrees(math.remainder(yaw - was, math.tau))
            self._calibration = replace(c, frame=head_frame(tuple(c.frame[:3, 3]), yaw))
            for hand, pose in self._current_poses.items():
                side = _side(hand)
                target = self._arms[side].target
                if self._arms[side].state in FOLLOWING and pose is not None and target is not None:
                    # Tie the hand to the target sent last, so it stays where it is.
                    self._tie(side, self._map(side, pose), target)
            self._forward = f"turned {abs(turned):.0f}° {'left' if turned >= 0 else 'right'}"
            logger.info("Quest teleop forward reset", turned_deg=round(turned, 1))
            return self._forward

    async def handle_color_image(self, image: CompressedImage) -> None:
        push_jpeg_bytes(self, bytes(image.data))

    def _on_feedback(self, sample: JointState) -> None:
        if (
            len(sample.name) != len(sample.position)
            or not math.isfinite(sample.ts)
            or abs(time.time() - sample.ts) > INPUT_MAX_AGE_S
        ):
            return
        with self._lock:
            for name, value in zip(sample.name, sample.position, strict=True):
                if math.isfinite(value) and sample.ts > self._feedback.get(name, (0, -math.inf))[1]:
                    self._feedback[name] = (value, sample.ts)

    def _on_driver_status(self, msg: String) -> None:
        pairs = (part.partition("=") for part in msg.data.split(","))
        states = {name: state for name, _, state in pairs}
        with self._lock:
            self._driver_status = (time.monotonic(), states)

    def _on_pose(self, msg: PoseStamped) -> None:
        p, q = msg.position, msg.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or abs(np.linalg.norm(values[3:]) - 1) > 0.01:
            return
        self.webxr_pose_observed.publish(msg)
        super()._on_pose(msg)
        hand = self._resolve_hand(msg.frame_id)
        side, now = _side(hand), time.monotonic()
        with self._lock:
            pose, controller, arm = (
                self._current_poses[hand],
                self._controllers[hand],
                self._arms[side],
            )
            if pose is None:
                return
            position = np.array([pose.position.x, pose.position.y, pose.position.z])
            orientation = np.array([getattr(pose.orientation, k) for k in "xyzw"])
            samples = self._samples[side]
            if samples and controller is not None and controller.grip > 0.5 and not arm.jumped:
                jump = float(np.linalg.norm(position - samples[-1][1]))
                if jump > self.config.jump_guard_m:
                    arm.jumped = True
                    logger.warning(
                        "Quest teleop jump guard tripped", arm=side, jump_m=round(jump, 3)
                    )
            samples.append((now, position, orientation))

    def _on_joy(self, msg: Joy) -> bool:
        # The headset stamps by its own clock; the stick mapper judges age by the robot's.
        arrived = Joy(ts=time.time(), frame_id=msg.frame_id, axes=msg.axes, buttons=msg.buttons)
        valid = super()._on_joy(arrived)
        if valid:
            with self._lock:
                self._joy_at[self._resolve_hand(msg.frame_id)] = time.monotonic()
            self.webxr_joy_observed.publish(msg)
        return valid

    def _fresh_feedback(self) -> dict[str, float]:
        """Each joint's measured position (rad) from feedback under 0.3 s old."""
        now = time.time()
        return {n: v for n, (v, ts) in self._feedback.items() if now - ts <= INPUT_MAX_AGE_S}

    def _measured(self) -> tuple[NDArray[np.float64] | None, dict[Side, NDArray[np.float64]]]:
        """The body in base_frame and each tool in the body, from feedback under 0.3 s old."""
        fresh = self._fresh_feedback()

        def known(chain: tuple[JointDescription, ...]) -> bool:
            return all(j.type == "fixed" or j.name in fresh for j in chain)

        if not known(self._body_chain):
            return None, {}
        body = self._fk(self._body_chain, fresh)
        inverse = np.linalg.inv(body)
        return body, {
            s: inverse @ self._fk(c, fresh) for s, c in self._tool_chains.items() if known(c)
        }

    def _map(self, side: Side, pose: PoseStamped) -> tuple[NDArray[np.float64], Rotation]:
        """The robot wrist point (m, body frame) and tool turn the calibration gives a hand."""
        assert self._calibration is not None
        p, q = pose.position, pose.orientation
        hand = CalibrationPose(position=(p.x, p.y, p.z), orientation=(q.x, q.y, q.z, q.w))
        # The unclipped pose: a grip ties hand to tool, so only the robot's reach limits it.
        tool = arm_targets(
            relative_pose(hand, self._calibration.frame),
            self._calibration.anchors[side],
            self._geometry[side],
        )[0]
        turn = Rotation.from_quat(tool.orientation)
        return np.asarray(tool.position) + turn.apply(self._geometry[side].tool_to_wrist), turn

    def _target(
        self, side: Side, mapped: tuple[NDArray[np.float64], Rotation]
    ) -> NDArray[np.float64]:
        arm, (wrist, turn) = self._arms[side], mapped
        rotation = turn * arm.turn
        target = np.eye(4)
        target[:3, :3] = rotation.as_matrix()
        target[:3, 3] = (
            arm.wrist_ref
            + arm.scale * (wrist - arm.hand_ref)
            - rotation.apply(self._geometry[side].tool_to_wrist)
        )
        return target

    def _tie(
        self, side: Side, mapped: tuple[NDArray[np.float64], Rotation], tool: NDArray[np.float64]
    ) -> None:
        """Tie the hand as it is now to the tool as it is now."""
        arm, (wrist, turn) = self._arms[side], mapped
        held = Rotation.from_matrix(tool[:3, :3])
        arm.turn = turn.inv() * held
        arm.wrist_ref = tool[:3, 3] + held.apply(self._geometry[side].tool_to_wrist)
        arm.hand_ref = wrist

    def _handle_engage(self) -> None:
        """Run calibration, chassis control, the torso, B's homing and each arm's rules once a tick."""
        now = time.monotonic()
        left, right = self._controllers[Hand.LEFT], self._controllers[Hand.RIGHT]
        self._step_calibration(now, left, right)
        self._step_drive(now, left, right)
        self._step_torso(left, right)
        self._step_home(right)
        self._body, tools = self._measured()
        for hand in Hand:
            side = _side(hand)
            self._step_arm(
                side, self._controllers[hand], self._current_poses[hand], tools.get(side)
            )
        arms = self._arms.values()
        self._session = (
            self._body is not None
            and any(arm.state in FOLLOWING for arm in arms)
            and all(arm.target is not None for arm in arms)
        )
        resume = False
        for arm in arms:
            sent = self._session and arm.state in FOLLOWING
            resume |= sent and not arm.sent
            arm.sent = sent
        # The arm driver holds after a gap in targets and moves again only on resume: sent at
        # a grip press, and while a grip is held and the driver holds that arm for a gap.
        if resume or (self._gap_hold(now) and now - self._resumed_at >= RESUME_INTERVAL_S):
            self.driver_resume.publish(Header.now())
            self._resumed_at = now
        self._publish_status(now)

    def _gap_hold(self, now: float) -> bool:
        """Whether the arm driver holds a following arm only because its targets stopped.

        A resume reaches both arms and the torso, so none may be held for anything else.
        """
        at, states = self._driver_status
        if now - at > DRIVER_STATUS_MAX_AGE_S or not set(states.values()) <= {"active", GAP_HOLD}:
            return False
        return any(arm.sent and states.get(side) == GAP_HOLD for side, arm in self._arms.items())

    def _step_arm(
        self,
        side: Side,
        controller: WebXRControllerState | None,
        pose: PoseStamped | None,
        tool: NDArray[np.float64] | None,
    ) -> None:
        arm = self._arms[side]
        grip = controller is not None and controller.grip > 0.5
        if not grip:
            arm.need_release = arm.jumped = False
        mapped = self._map(side, pose) if self._calibration and pose is not None else None
        # X is fine for the left arm; A is fine for the right only while chassis control is off.
        fine = controller is not None and controller.primary
        fine &= side == "left" or self._drive == DRIVE_OFF
        if mapped is not None and controller is not None and fine != arm.fine:
            # Keep the target where it is; only the scale of further motion changes.
            arm.wrist_ref = arm.wrist_ref + arm.scale * (mapped[0] - arm.hand_ref)
            arm.hand_ref, arm.fine = mapped[0], fine
            arm.scale = self.config.fine_scale if arm.fine else 1.0
        target = None
        if self._home is not None:
            goal = self._home.get(side)
            if goal is None:
                state = "waiting for robot feedback"
            else:
                state = AT_HOME if np.array_equal(goal, HOME[side]) else MOVING_HOME
            arm.need_release = True  # a grip held through B starts the arm only on a new press
        elif self._calibration is None:
            state = "not calibrated"
        elif self._calibration_step or not grip or arm.need_release or mapped is None:
            state = "holding"
        elif arm.jumped:
            state = "paused: hand jumped, let go of the grip"
        elif tool is None:
            state = "waiting for robot feedback"
        else:
            state = "fine" if arm.fine else "following"
            if arm.state not in FOLLOWING:
                # A grip press ties the hand to the measured tool: the first target is the tool.
                self._tie(side, mapped, tool)
            target = self._target(side, mapped)
        if state not in FOLLOWING and (
            arm.state in FOLLOWING or arm.hold is None or not self._session
        ):
            arm.hold = tool  # stay where the tool is now; refreshed while nothing is sent
        arm.target = target if state in FOLLOWING else arm.hold
        if state != arm.state:
            logger.info("Quest teleop arm", arm=side, state=state)
            arm.state = state

    def _step_drive(
        self, now: float, left: WebXRControllerState | None, right: WebXRControllerState | None
    ) -> None:
        """A tap of Y switches chassis control; a right stick click switches lift and tilt.

        While chassis control is on, A held boosts the drive and turn speeds. While a
        controller is missing nothing moves the chassis or torso, chassis control goes
        off once one has been silent for drive_gap_s, and a button held across the gap
        counts as pressed only after it is let go.
        """
        drive, boost = self._drive, False
        if left is None or right is None:
            toggle = click = True
            if now - min(self._joy_at.values()) >= self.config.drive_gap_s:
                drive = DRIVE_OFF
        else:
            toggle, click = left.secondary, right.thumbstick_press
            if toggle and not self._drive_buttons[0]:
                drive = DRIVE_LIFT if drive == DRIVE_OFF else DRIVE_OFF
            elif click and not self._drive_buttons[1] and drive != DRIVE_OFF:
                drive = DRIVE_TILT if drive == DRIVE_LIFT else DRIVE_LIFT
            boost = right.primary and drive != DRIVE_OFF
        self._drive_buttons = (toggle, click)
        self._set_drive(drive)
        self._boost.set(boost)

    def _set_drive(self, drive: str) -> None:
        if drive != self._drive:
            logger.info("Quest teleop chassis control", drive=drive)
            self._drive = drive

    def _step_torso(
        self, left: WebXRControllerState | None, right: WebXRControllerState | None
    ) -> None:
        """While chassis control is on, right stick up/down lifts or tilts the torso as JoyLo does.

        The target starts from the measured torso each time chassis control comes on
        and after a gap in either controller's input.
        """
        if self._drive == DRIVE_OFF or left is None or right is None:
            self._torso = None
            return
        if self._torso is None:
            fresh = self._fresh_feedback()
            if any(name not in fresh for name in TORSO):
                return
            self._torso = [fresh[name] for name in TORSO]
        # Stick forward (y < 0) raises the torso, or tilts it forward.
        stick = -apply_deadzone(right.thumbstick.y, self._joylo.deadzone)
        lift, pitch = (stick, 0.0) if self._drive == DRIVE_LIFT else (0.0, stick)
        self._torso = torso_step(
            self._torso,
            lift,
            pitch,
            1.0 / self.config.control_loop_hz,
            self._torso_limits,
            self._joylo,
        )
        self.webxr_torso_command.publish(
            JointState(ts=time.time(), name=list(TORSO), position=self._torso)
        )

    def _step_home(self, right: WebXRControllerState | None) -> None:
        """While B is held, step each arm's joint targets toward home and send them.

        Each move starts from the measured joints; an arm's joints arrive together,
        the one with the farthest to go at HOME_SPEED. Letting go of B, losing the
        right controller or starting calibration ends the move where it is.
        """
        if right is None or not right.secondary or self._calibration_step:
            self._home = None
            return
        home, fresh = dict(self._home or {}), self._fresh_feedback()
        step = HOME_SPEED / self.config.control_loop_hz
        names: list[str] = []
        positions: list[float] = []
        for side, joints in ARM_JOINTS.items():
            goal = home.get(side)
            if goal is None:
                if any(name not in fresh for name in joints):
                    continue
                goal = np.array([fresh[name] for name in joints])
            to_go = HOME[side] - goal
            farthest = float(np.max(np.abs(to_go)))
            home[side] = HOME[side] if farthest <= step else goal + to_go * (step / farthest)
            names += joints
            positions += home[side].tolist()
        if names and not self._home:
            # The arm driver holds after a gap in targets and moves again only on resume.
            self.driver_resume.publish(Header.now())
        self._home = home
        if names:
            self.webxr_arm_command.publish(
                JointState(ts=time.time(), name=names, position=positions)
            )

    def _publish_safe_command(self) -> None:
        # A controller silent for input_timeout_s, or the page connecting or closing. While a
        # controller is missing, the chassis bit is clear and no torso target goes out.
        logger.info("Quest teleop controller input reset")

    def _step_calibration(
        self, now: float, left: WebXRControllerState | None, right: WebXRControllerState | None
    ) -> None:
        """Left stick held in starts or cancels calibration; both triggers take each pose."""
        if left is not None and left.thumbstick_press:
            if self._stick_down_at is None:
                self._stick_down_at = now
            if not self._stick_used and now - self._stick_down_at >= self.config.calibrate_hold_s:
                self._stick_used = True
                if self._calibration_step:
                    self._calibration_step = 0
                    self._set_calibration_word(
                        "calibrated" if self._calibration else "not calibrated",
                        "cancelled; the previous calibration stays",
                    )
                else:
                    self._calibration_step, self._triggers_released = 1, False
                    self._set_drive(DRIVE_OFF)  # the operator stands still to calibrate
                    self._set_calibration_word(
                        "calibrating: hands on your shoulders, pull both triggers", "started"
                    )
        else:
            self._stick_down_at, self._stick_used = None, False
        if not self._calibration_step or left is None or right is None:
            return
        if left.trigger <= 0.5 and right.trigger <= 0.5:
            self._triggers_released = True
        elif left.trigger > 0.5 and right.trigger > 0.5 and self._triggers_released:
            self._triggers_released = False
            self._take_pose(now)

    def _take_pose(self, now: float) -> None:
        poses: dict[Side, tuple[NDArray[np.float64], Rotation]] = {}
        for side in SIDES:
            recent = [s for s in self._samples[side] if now - s[0] <= POSE_WINDOW_S]
            if len(recent) < POSE_MIN_SAMPLES:
                self._refuse(f"no tracking from the {side} controller")
                return
            poses[side] = (
                np.mean([s[1] for s in recent], axis=0),
                Rotation.from_quat([s[2] for s in recent]).mean(),
            )
        if self._calibration_step == 1:
            self._take_shoulders(poses["left"][0], poses["right"][0])
        else:
            self._take_reach(poses)

    def _take_shoulders(self, left: NDArray[np.float64], right: NDArray[np.float64]) -> None:
        apart, off_level = math.hypot(*(left - right)[:2]), abs(float(left[2] - right[2]))
        if not 0.2 <= apart <= 0.7 or off_level > 0.12:
            self._refuse(
                f"hands on shoulders were {apart:.2f} m apart and {off_level:.2f} m off level;"
                " they must be 0.2-0.7 m apart and level within 0.12 m"
            )
            return
        self._shoulders = {"left": left, "right": right}
        self._calibration_step = 2
        self._set_calibration_word(
            "calibrating: arms straight forward, pull both triggers", "shoulders taken"
        )

    def _take_reach(self, poses: dict[Side, tuple[NDArray[np.float64], Rotation]]) -> None:
        for side in SIDES:
            out = float(np.linalg.norm(poses[side][0] - self._shoulders[side]))
            if out < 0.25:
                self._refuse(
                    f"{side} hand was {out:.2f} m from its shoulder; stretch both arms"
                    " straight forward, at least 0.25 m"
                )
                return
        middle = (self._shoulders["left"] + self._shoulders["right"]) / 2
        forward = (poses["left"][0] + poses["right"][0]) / 2 - middle
        frame = head_frame(tuple(middle), math.atan2(forward[1], forward[0]))
        marks = {
            side: relative_pose(
                CalibrationPose(position=tuple(self._shoulders[side]), orientation=(0, 0, 0, 1)),
                frame,
            ).position
            for side in SIDES
        }
        if not 0.2 <= marks["left"][1] - marks["right"][1] <= 0.7:
            self._calibration_step = 1
            self._refuse(
                "the left hand was not on the left shoulder; start again with hands on shoulders"
            )
            return
        anchors: dict[Side, ArmAnchors] = {}
        for side in SIDES:
            shoulder = marks[side]
            hand, turn = poses[side]
            reach = relative_pose(
                CalibrationPose(position=tuple(hand), orientation=tuple(turn.as_quat())), frame
            )
            # arm_targets uses neutral for its turn only; this position passes the bent-elbow check.
            neutral = tuple((np.asarray(shoulder) + reach.position) / 2)
            anchors[side] = ArmAnchors(
                shoulder=shoulder,
                reach=reach,
                neutral=CalibrationPose(position=neutral, orientation=reach.orientation),
            )
        scale: dict[Side, float] = {}
        for side in SIDES:
            try:
                scale[side] = reach_scale(anchors[side], self._geometry[side])
            except ValueError as error:
                self._refuse(f"{side} arm: {error}")
                return
        self._calibration, self._calibration_step = _Calibration(frame, anchors, scale), 0
        self._forward = "as calibrated"
        for side in SIDES:
            self._arms[side] = _Arm(state=self._arms[side].state, hold=self._arms[side].hold)
        self._set_calibration_word(
            "calibrated",
            "done",
            scale_left=round(scale["left"], 3),
            scale_right=round(scale["right"], 3),
            forward_deg=round(math.degrees(math.atan2(forward[1], forward[0])), 1),
        )

    def _refuse(self, reason: str) -> None:
        self._calibration_word = f"calibration refused: {reason}"
        logger.warning("Quest teleop calibration refused", reason=reason)

    def _set_calibration_word(self, word: str, event: str, **details: Any) -> None:
        self._calibration_word = word
        logger.info(f"Quest teleop calibration {event}", **details)

    def _publish_status(self, now: float) -> None:
        c = self._calibration
        text = json.dumps(
            {
                "calibration": self._calibration_word,
                **{side: self._arms[side].state for side in SIDES},
                "scale": {side: round(c.scale[side], 3) if c else None for side in SIDES},
                "drive": self._drive,
                "forward": self._forward,
            }
        )
        if text != self._status_text or now - self._status_at >= 1.0:
            self._status_text, self._status_at = text, now
            self.quest_teleop_status.publish(String(text))

    def _should_publish(self, hand: Hand) -> bool:
        return self._session and self._arms[_side(hand)].target is not None

    def _get_output_pose(self, hand: Hand) -> PoseStamped | None:
        side = _side(hand)
        target = self._arms[side].target
        if self._body is None or target is None:
            return None
        pose = self._body @ self._within_reach(side, target)
        return PoseStamped(
            ts=time.time(),
            frame_id=self.config.base_frame,
            position=pose[:3, 3].tolist(),
            orientation=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
        )

    def _publish_button_state(
        self, left: WebXRControllerState | None, right: WebXRControllerState | None
    ) -> None:
        """Both grip bits are on while any arm follows; the right stick bit is chassis control.

        Jaw commands go out only for the arms that follow.
        """
        session = self._session and (left is not None or right is not None)
        buttons = Buttons.from_controllers(left, right)
        buttons.left_grip = buttons.right_grip = session
        buttons.right_thumbstick = self._drive != DRIVE_OFF and None not in (left, right)
        buttons.pack_analog_triggers(
            left=left.trigger if left is not None else 0.0,
            right=right.trigger if right is not None else 0.0,
        )
        self._publish_buttons(buttons)
        for hand, controller, output in (
            (Hand.LEFT, left, self.left_gripper_command),
            (Hand.RIGHT, right, self.right_gripper_command),
        ):
            if session and controller is not None and self._arms[_side(hand)].state in FOLLOWING:
                output.publish(Float32(data=1.0 - float(controller.trigger)))
