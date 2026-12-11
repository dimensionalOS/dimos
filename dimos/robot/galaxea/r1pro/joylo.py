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

"""OpenArm leaders with the seven-joint R1 Pro JoyLo control layout.

Stick axes follow StanfordVL/BEHAVIOR-1K joylo at b544acbbb76b; the buttons are in BUTTONS.
Calibrated leader angles set fixed joint targets; starting an arm never changes their origin.
A stopped arm holds its follower targets in software; nothing energizes the leader motors.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
import math
from typing import TYPE_CHECKING, Literal

import numpy as np
from pydantic import Field, model_validator

from dimos.core.module import ModuleConfig
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.galaxea.r1pro.config import R1PRO_GRIPPER_OPENING_RANGE, R1PRO_MODEL
from dimos.robot.galaxea.r1pro.joints import UPPER_BODY_JOINTS
from dimos.teleop.joycon.mapping import (
    LEFT_JOYCON_BUTTONS,
    RIGHT_JOYCON_BUTTONS,
    GripperState,
    JoyConReading,
    JoyConSide,
    apply_deadzone,
    step_gripper,
)

if TYPE_CHECKING:
    from numpy.typing import NDArray

    from dimos.robot.galaxea.r1pro.fine_ee import FineEE

SIDES = ("left", "right")
UPPER = tuple(f"r1pro/{name}" for name in UPPER_BODY_JOINTS)
ARMS = UPPER[4:]
TORSO = UPPER[:4]
JAWS = tuple(f"r1pro/{side}_gripper" for side in SIDES)


@dataclass(frozen=True)
class JoyloButtons:
    """Which Joy-Con button does what, by the label printed on it. Pairs are (left, right)."""

    arm: tuple[str, str]
    chassis_torso: str
    stop: str
    wrist_hold: tuple[str, str]
    gripper: tuple[str, str]
    torso_lift: tuple[str, str]
    mode: str
    boost: str


# Every button the controller reads; in fine EE mode, FineEE reads the sticks,
# L/R and the face buttons itself. A press is the moment a button goes down.
BUTTONS = JoyloButtons(
    # A press starts or stops that side's arm following.
    arm=("minus", "plus"),
    # A press switches the chassis and the torso on or off.
    chassis_torso="capture",
    # A press of either thumbstick stops both arms, the chassis and the torso.
    stop="stick",
    # Held: that arm's three wrist joints stay where they are.
    wrist_hold=("L", "R"),
    # A press opens or closes that side's jaw.
    gripper=("ZL", "ZR"),
    # Held, on the left Joy-Con: raise or lower the torso.
    torso_lift=("up", "down"),
    # A press switches between leader mode and fine EE mode.
    mode="home",
    # Held, on the right Joy-Con, while the chassis and torso are on: they move at
    # their boost speeds (JoyloConfig.boost_*). Released, the earlier speeds return.
    boost="B",
)
Mode = Literal["leader", "fine_ee"]
# What the controller takes as held after a stop: every button must be seen
# released before its press can start anything.
_EVERY_BUTTON = (frozenset(LEFT_JOYCON_BUTTONS), frozenset(RIGHT_JOYCON_BUTTONS))


class JoyloConfig(ModuleConfig):
    model: RobotModel = R1PRO_MODEL
    torso_link_lengths: tuple[float, float] = (0.35, 0.35)
    enabled_sides: tuple[JoyConSide, ...] = ("left", "right")
    arm_only: bool = False
    # Release the impedance task to the simulated servo's measured-position hold on pause.
    release_arm_impedance_on_pause: bool = False
    input_timeout_s: float = Field(default=0.25, gt=0, allow_inf_nan=False)
    # Stop motion at input_timeout_s, but keep what is switched on across a brief
    # transport gap. Fresh inputs are required before any motion resumes.
    input_recovery_timeout_s: float = Field(default=1.0, gt=0, le=2, allow_inf_nan=False)
    tick_period_s: float = Field(default=0.01, gt=0, le=0.05)
    height_rate: float = Field(default=0.03, gt=0, le=0.05)
    pitch_rate: float = Field(default=0.1, gt=0, le=0.2)
    base_speed: float = Field(default=0.1, ge=0, le=0.5)
    yaw_speed: float = Field(default=0.25, ge=0, le=2.0)
    # While the boost button is held the torso lifts at boost_height_rate (m/s) and
    # pitches at boost_pitch_rate (rad/s), and the shared drive and turn speed
    # settings are raised to boost_base_speed (m/s) and boost_yaw_speed (rad/s);
    # one already higher is left alone. Their ceilings are the coordinator's.
    boost_height_rate: float = Field(default=0.05, gt=0, le=0.05)
    boost_pitch_rate: float = Field(default=0.2, gt=0, le=0.2)
    boost_base_speed: float = Field(default=0.5, gt=0, le=0.5)
    boost_yaw_speed: float = Field(default=1.2, gt=0, le=2.0)
    deadzone: float = Field(default=0.15, ge=0, lt=1)
    max_leader_jump: float = Field(default=0.75, gt=0)
    # A tracked hand that moves this far between two samples was lost and found
    # again somewhere else; following stops, as for a leader discontinuity.
    max_hand_jump_m: float = Field(default=0.2, gt=0)
    # Feetech calibrated readings wrap at +/-pi. Resolve equivalent angles
    # against joint limits and use periodic deltas for the discontinuity guard.
    leader_angle_period: float | None = Field(default=None, gt=0, allow_inf_nan=False)

    @model_validator(mode="after")
    def _validate_sides(self) -> JoyloConfig:
        if self.input_recovery_timeout_s < self.input_timeout_s:
            raise ValueError("input_recovery_timeout_s must be at least input_timeout_s")
        if not self.enabled_sides or len(set(self.enabled_sides)) != len(self.enabled_sides):
            raise ValueError("enabled_sides must name one or two distinct sides")
        if not all(math.isfinite(v) and v > 0 for v in self.torso_link_lengths):
            raise ValueError("torso link lengths must be finite and positive")
        return self


def torso_step(
    q: list[float],
    lift: float,
    pitch: float,
    dt: float,
    limits: list[tuple[float, float]],
    config: JoyloConfig,
    *,
    boost: bool = False,
) -> list[float]:
    """Height at fixed fore/aft reach, upper pitch trim, and retained yaw.

    Both vendor variants have two +Y folding axes and a -Y third pitch axis.
    q1 + q2 - q3 is the upper pitch. Bounds apply to the coordinated step.
    With ``boost`` the step runs at the config's boost lift and pitch rates.
    """
    if not lift and not pitch:
        return q.copy()
    height_rate = config.boost_height_rate if boost else config.height_rate
    pitch_rate = config.boost_pitch_rate if boost else config.pitch_rate
    a, b, c, yaw = q
    l1, l2 = config.torso_link_lengths
    x = l1 * math.sin(a) + l2 * math.sin(a + b)
    z = l1 * math.cos(a) + l2 * math.cos(a + b)
    ceiling = math.sqrt(max(0.0, (l1 + l2) ** 2 - x * x))
    floor = math.sqrt(max(0.0, (l1 - l2) ** 2 - x * x))
    height = z
    if lift and floor - 1e-6 <= z <= ceiling + 1e-6:
        height = min(ceiling, max(floor, z + lift * height_rate * dt))

    def candidate(fraction: float) -> list[float]:
        target_a, target_b = a, b
        if height != z:
            target_height = z + fraction * (height - z)
            cosine = (x * x + target_height**2 - l1 * l1 - l2 * l2) / (2 * l1 * l2)
            target_b = (1 if b > 0 else -1) * math.acos(max(-1, min(1, cosine)))
            target_a = math.atan2(x, target_height) - math.atan2(
                l2 * math.sin(target_b), l1 + l2 * math.cos(target_b)
            )
        target_c = c + target_a + target_b - a - b - pitch * pitch_rate * dt * fraction
        return [target_a, target_b, target_c, yaw]

    def within_limits(target: list[float]) -> bool:
        return all(lo <= value <= hi for value, (lo, hi) in zip(target, limits, strict=True))

    target = candidate(1.0)
    if within_limits(target):
        return target
    if not within_limits(q):
        return q.copy()
    # Stop at the actual joint boundary, retaining reach and upper-body pitch.
    # Rejecting a whole step leaves unused travel and can make reversal sticky.
    low, high = 0.0, 1.0
    result = q.copy()
    for _ in range(24):
        fraction = (low + high) / 2
        target = candidate(fraction)
        if within_limits(target):
            low, result = fraction, target
        else:
            high = fraction
    return result


ArmSource = Literal["leader", "hands"]
# A pose: position (x, y, z) in metres and orientation (x, y, z, w). A hand's is in
# the frame the headset module gives its arm commands in: x forward, y left, z up
# as the headset's space lies, from that space's origin.
HandPose = tuple[tuple[float, float, float], tuple[float, float, float, float]]
# The operator's head in the frame of the hands: its position, and the heading the
# operator faces in radians about z.
Head = tuple[tuple[float, float, float], float]

# Targets are published in the IK model's base frame. Hand poses are first
# attached to the neutral upper body, then carried by its measured transform.
BASE_FRAME = "base_link"
# The robot's eyes in that frame: the point between the head cameras with the
# torso straight up, in metres from the model.
ROBOT_EYES = (-0.014, 0.0, 1.624)
# From a wrist as the headset module gives it to the gripper link. The link and a
# headset's wrist joint have the same axes (-z out along the fingers, y across the
# palm), but the module turns a pose a quarter turn about z for a controller's grip,
# one way per side, and the arms' natural roll differs by a half turn between the
# sides. The two add up to this one turn for both sides.
_WRIST_TO_GRIPPER = (0.0, 0.0, -math.sqrt(0.5), math.sqrt(0.5))


def _turned(
    a: tuple[float, float, float, float], b: tuple[float, float, float, float]
) -> tuple[float, float, float, float]:
    """The orientation ``b`` in a frame that has the orientation ``a``: a * b."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


@dataclass(frozen=True)
class HandsOutput:
    """What the headset arm task gets while the hands are the arm source."""

    # Whether an arm follows.
    engaged: bool
    # Where the left and the right gripper go, in BASE_FRAME: as far from the
    # robot's eyes as each hand is from where the operator's were when the first
    # arm started. A stopped arm keeps the target of the pose its hand had when it
    # stopped, and a held wrist keeps its orientation. None for an arm that has not
    # followed since the start: it stays where it is.
    poses: tuple[HandPose | None, HandPose | None] | None


@dataclass(frozen=True)
class JoyloOutput:
    positions: dict[str, float]
    openings: tuple[float, float]
    velocity: tuple[float, float, float]
    # None while the leader arms are the arm source.
    hands: HandsOutput | None = None
    # Whether the boost button is held while the chassis and torso move.
    boost: bool = False


class JoyloController:
    """Deterministic state machine; the module owns clocks, transport and locking."""

    def __init__(
        self,
        limits: dict[str, tuple[float, float]],
        config: JoyloConfig,
        fine: FineEE | None = None,
    ) -> None:
        """``fine`` turns on fine EE mode; it needs both Joy-Cons and the full profile."""
        if set(limits) != set(UPPER):
            raise ValueError("JoyLo needs limits for all 18 R1 Pro upper-body joints")
        if fine is not None and (len(config.enabled_sides) != 2 or config.arm_only):
            raise ValueError("fine EE mode needs both Joy-Cons and the full profile")
        self.limits = limits
        self.config = config
        self.fine = fine
        # Leader mode: the arms follow the leader arms (or the hands). Fine EE
        # mode: each Joy-Con moves its own arm's tool by small amounts.
        self.mode: Mode = "leader"
        self.arm_names = tuple(
            n
            for side in SIDES
            if side in config.enabled_sides
            for n in ARMS
            if n.startswith(f"r1pro/{side}_")
        )
        self.left_only = config.enabled_sides == ("left",)
        # Which arms follow (left, right), and whether the chassis and torso move.
        # Both stay set while a late input holds motion, so that it can resume.
        self.following = [False, False]
        self.chassis_torso_on = False
        self.recovery_deadline: float | None = None
        self.hold_count = 0
        self.pause_count = 0
        self.last_pause_reason: str | None = None
        self.leader: dict[str, float] = {}
        self.feedback: dict[str, float] = {}
        self.readings: tuple[JoyConReading | None, JoyConReading | None] = (None, None)
        self.receipts = {name: -math.inf for name in ("leader", "robot", "joycon")}
        # The arms follow the leader arms, or the operator's hands as a headset sees them.
        self.arm_source: ArmSource = "leader"
        self.reason = f"Stopped; {self.hint}"
        self.hands: list[HandPose | None] = [None, None]
        self.hand_targets_in_base = [False, False]
        self.hand_receipts = [-math.inf, -math.inf]
        self.held_hands: list[HandPose | None] = [None, None]
        self.head: Head | None = None
        self.head_receipt = -math.inf
        # The operator's head when the first arm starts: the hands are measured from it.
        self.anchor: Head | None = None
        self.target: dict[str, float] = {}
        self.grippers = [GripperState(opening=0), GripperState(opening=0)]
        self.gripper_touched = [False, False]
        self.locked: set[str] = set()
        self.previous_buttons = _EVERY_BUTTON
        self.capture_hold = True

    @property
    def hint(self) -> str:
        """How to start, for the operator: the buttons this profile and mode read."""
        arms = " or ".join(BUTTONS.arm[SIDES.index(side)] for side in self.config.enabled_sides)
        if self.mode == "fine_ee":
            return f"fine EE mode: press {arms} to start an arm, {BUTTONS.mode} for leader mode"
        hint = f"press {arms} to start an arm"
        if not self.config.arm_only:
            hint += f", {BUTTONS.chassis_torso} for the chassis and torso"
        if self.fine is not None and self.arm_source == "leader":
            hint += f", {BUTTONS.mode} for fine EE mode"
        return hint

    @property
    def engaged(self) -> bool:
        """Whether an arm follows or the chassis and torso are on, holding for late input or not."""
        return any(self.following) or self.chassis_torso_on

    @property
    def active(self) -> bool:
        """Whether anything moves now: something is on and no input is late."""
        return self.engaged and self.recovery_deadline is None

    def pause(self, reason: str) -> None:
        """Stop both arms, the chassis and the torso; each starts again only on a new press."""
        if self.engaged:
            self.pause_count += 1
            self.last_pause_reason = reason
        self.capture_hold |= self.active
        self.following = [False, False]
        self.chassis_torso_on = False
        self.recovery_deadline = None
        self.reason = reason
        self.previous_buttons = _EVERY_BUTTON

    def _hold_for_input(self, now: float, reason: str) -> None:
        if self.active:
            self.recovery_deadline = (
                min(self._arm_receipt(), self.receipts["robot"], self.receipts["joycon"])
                + self.config.input_recovery_timeout_s
            )
            self.capture_hold = True
            self.hold_count += 1
        if self.recovery_deadline is not None and now < self.recovery_deadline:
            self.reason = "Holding for fresh " + reason
        else:
            self.pause("Waiting for fresh " + reason)

    def set_arm_source(self, source: ArmSource) -> None:
        """Take the arms from the leader arms or from the headset's hands; everything stops."""
        if source not in ("leader", "hands"):
            raise ValueError("arm source must be 'leader' or 'hands'")
        if source == "hands" and (self.left_only or self.config.arm_only):
            raise ValueError("the hands source needs both Joy-Cons and the full profile")
        if source == self.arm_source:
            return
        # Fine EE mode runs only with the leader arms as the source.
        self.mode = "leader"
        self.pause(f"Arm source changed; {self.hint}")
        self.arm_source = source
        self.hands, self.hand_receipts = [None, None], [-math.inf, -math.inf]
        self.head, self.head_receipt, self.anchor = None, -math.inf, None

    def set_hand(self, side: JoyConSide, pose: HandPose, now: float) -> None:
        """One hand's pose from the headset. Both hands make the arm source fresh."""
        values = (*pose[0], *pose[1])
        i = SIDES.index(side)
        if not all(map(math.isfinite, values)) or abs(math.hypot(*pose[1]) - 1) > 0.01:
            self.pause("Malformed hand pose")
            self.hand_receipts[i] = -math.inf
            return
        previous = self.hands[i]
        if (
            previous is not None
            and self.engaged
            and math.dist(previous[0], pose[0]) > self.config.max_hand_jump_m
        ):
            self.pause(
                f"{side.capitalize()} hand jumped {math.dist(previous[0], pose[0]):.2f} m; "
                f"{self.hint}"
            )
        self.hands[i] = pose
        self.hand_receipts[i] = now

    def set_head(self, position: tuple[float, float, float], heading: float, now: float) -> None:
        """The operator's head from the headset: where the hands are measured from."""
        if not all(map(math.isfinite, (*position, heading))):
            self.pause("Malformed head pose")
            self.head_receipt = -math.inf
            return
        self.head = (position, heading)
        self.head_receipt = now

    def _arm_receipt(self) -> float:
        """When the arm source last gave a complete sample."""
        if self.arm_source == "hands":
            return min(*self.hand_receipts, self.head_receipt)
        return self.receipts["leader"]

    def input_receipts(self) -> dict[str, float]:
        """When each input the profile needs was last complete, by its name."""
        arms = (
            {"hands": min(self.hand_receipts), "head": self.head_receipt}
            if self.arm_source == "hands"
            else {"leader": self.receipts["leader"]}
        )
        return {**arms, "robot": self.receipts["robot"], "joycon": self.receipts["joycon"]}

    def set_leader(self, positions: dict[str, float], now: float) -> None:
        if set(positions) != set(self.arm_names) or not all(map(math.isfinite, positions.values())):
            self.pause("Incomplete leader sample")
            self.receipts["leader"] = -math.inf
            return
        age = now - self.receipts["leader"]
        period = self.config.leader_angle_period
        if period is not None:
            resolved = {}
            for name, value in positions.items():
                previous = self.leader.get(name, value)
                value = previous + math.remainder(value - previous, period)
                lo, hi = self.limits[name]
                # Keep continuity when possible, but never clamp a remembered
                # full turn if the same physical angle fits the robot's range.
                # Otherwise returning a leader to neutral can pin its follower
                # at a limit, including after pausing and re-enabling.
                first_turn = math.ceil((lo - value) / period)
                last_turn = math.floor((hi - value) / period)
                if first_turn <= last_turn:
                    value += min(last_turn, max(first_turn, 0)) * period
                resolved[name] = value
            positions = resolved
        if self.active and age > self.config.input_timeout_s:
            # A new sample can arrive before the watchdog tick notices the gap.
            self._hold_for_input(now, "leader")
        if self.leader and self.engaged:
            deltas = {name: value - self.leader[name] for name, value in positions.items()}
            if period is not None:
                deltas = {name: math.remainder(delta, period) for name, delta in deltas.items()}
            joint = max(deltas, key=lambda name: abs(deltas[name]))
            delta = deltas[joint]
            if abs(delta) > self.config.max_leader_jump:
                self.pause(f"Leader discontinuity at {joint}: {delta:+.3f} rad; {self.hint}")
        self.leader = positions.copy()
        self.receipts["leader"] = now

    def set_feedback(self, positions: dict[str, float], now: float) -> None:
        required = (*UPPER, *JAWS)
        if not all(name in positions and math.isfinite(positions[name]) for name in required):
            return
        self.feedback = positions.copy()
        self.receipts["robot"] = now

    def set_joycon(
        self, left: JoyConReading | None, right: JoyConReading | None, now: float
    ) -> None:
        self.readings = (left, right)
        self.receipts["joycon"] = now

    def _capture(self) -> None:
        self.target = {
            name: min(hi, max(lo, self.feedback[name])) for name, (lo, hi) in self.limits.items()
        }
        for i, joint in enumerate(JAWS):
            opening = max(0.0, min(1.0, self.feedback[joint] / R1PRO_GRIPPER_OPENING_RANGE[1]))
            self.grippers[i] = GripperState(opening=opening, closed=opening < 0.5)
        self.gripper_touched = [False, False]
        self.capture_hold = False

    def step(self, now: float, dt: float) -> JoyloOutput | None:
        dt = min(0.05, max(0.0, dt))
        hands = self.arm_source == "hands"
        stale = [
            name
            for name, receipt in self.input_receipts().items()
            if now - receipt > self.config.input_timeout_s
        ]
        left, right = self.readings
        present = all(
            self.readings[SIDES.index(side)] is not None for side in self.config.enabled_sides
        )
        healthy = not stale and present
        if self.recovery_deadline is not None and now >= self.recovery_deadline:
            self.pause(f"Input interruption exceeded recovery window; {self.hint}")
        if not healthy:
            if not present:
                missing = [*stale, "/".join(self.config.enabled_sides) + " Joy-Con"]
                self.pause("Waiting for fresh " + ", ".join(missing))
            else:
                self._hold_for_input(now, ", ".join(stale))
        none: frozenset[str] = frozenset()
        buttons = (none if left is None else left.pressed, none if right is None else right.pressed)
        # The buttons that went down since the last Joy-Con reading.
        presses = (none, none)
        if "joycon" not in stale and present:
            presses = (buttons[0] - self.previous_buttons[0], buttons[1] - self.previous_buttons[1])
            self.previous_buttons = buttons
            # A press stops things while other inputs are late, so that a hold cannot
            # resume what the operator switched off; it starts things only when all are fresh.
            self._press(presses, buttons, start=healthy and self.recovery_deadline is None)
        if "robot" in stale:
            return None
        if self.capture_hold:
            self._capture()
        if healthy:
            left, right = left or JoyConReading(), right or JoyConReading()
            if self.recovery_deadline is not None:
                self.recovery_deadline = None
                self.reason = self._on()
                # A trigger or button held across the gap is not a new press.
                presses = (none, none)
                for i, label in enumerate(BUTTONS.gripper):
                    self.grippers[i].trigger_was_down = label in buttons[i]
            if self.active:
                self._follow(left, right, buttons, presses, dt)
        velocity = (0.0, 0.0, 0.0)
        boost = False
        if self.active and self.chassis_torso_on and left is not None and right is not None:

            def axis(value: float) -> float:
                return apply_deadzone(value, self.config.deadzone)

            speed = self.config.base_speed
            yaw = -axis(right.stick[0]) * self.config.yaw_speed
            velocity = (-axis(left.stick[1]) * speed, -axis(left.stick[0]) * speed, yaw)
            boost = BUTTONS.boost in right.pressed
        return JoyloOutput(
            self.target.copy(),
            (self.grippers[0].opening, self.grippers[1].opening),
            velocity,
            self._hands_output() if hands else None,
            boost,
        )

    def _press(
        self,
        pressed: tuple[frozenset[str], frozenset[str]],
        buttons: tuple[frozenset[str], frozenset[str]],
        start: bool,
    ) -> None:
        """Act on the buttons that went down (``pressed``) and are held (``buttons``).

        A press can always stop something; it starts something only when ``start``
        is True, which needs every input fresh.
        """
        if any(BUTTONS.stop in down for down in pressed):
            self.pause(f"Stopped by a {BUTTONS.stop} press; {self.hint}")
            return
        if (
            self.fine is not None
            and self.arm_source == "leader"
            and any(BUTTONS.mode in down for down in pressed)
        ):
            if self.mode == "fine_ee":
                self.mode = "leader"
                self.pause(f"Left fine EE mode; {self.hint}")
            elif start:
                # The arms keep their on/off state and their targets; the chassis and torso stop.
                self.mode = "fine_ee"
                if any(self.following):
                    self.chassis_torso_on = False
                    self.fine.begin(self.target)
                    self.reason = self._on()
                else:
                    # Nothing moves until an arm starts, from where the robot stands then.
                    self.pause(f"Stopped; {self.hint}")
            return
        following = self.following.copy()
        for i, side in enumerate(SIDES):
            if side in self.config.enabled_sides and BUTTONS.arm[i] in pressed[i]:
                following[i] = not following[i] and start
        chassis_torso = self.chassis_torso_on
        if (
            not self.config.arm_only
            and self.mode == "leader"
            and any(BUTTONS.chassis_torso in down for down in pressed)
        ):
            chassis_torso = not chassis_torso and start
        if following == self.following and chassis_torso == self.chassis_torso_on:
            return
        if not any(following) and not chassis_torso:
            self.pause(f"Stopped; {self.hint}")
            return
        if not self.engaged:
            # Start from where the robot stands. An arm that stays off is held there;
            # with the hands it keeps no pose, so it does not go to its hand.
            self._capture()
            self.locked = {
                name
                for side, on in zip(SIDES, following, strict=True)
                if not on
                for name in ARMS
                if name.startswith(f"r1pro/{side}_")
            }
            self.held_hands = [None, None]
            if self.mode == "fine_ee":
                assert self.fine is not None
                self.fine.begin(self.target)
        if any(following) and not any(self.following):
            # Where the operator stands and faces now is what the hands are measured from.
            self.anchor = self.head
        for i, label in enumerate(BUTTONS.gripper):
            if following[i] and not self.following[i]:
                # A trigger held at the start must be released before it moves the jaw.
                self.grippers[i].trigger_was_down = label in buttons[i]
        self.following, self.chassis_torso_on = following, chassis_torso
        if self.recovery_deadline is None:
            self.reason = self._on()

    def _on(self) -> str:
        """What is switched on, for the operator."""
        arms = " and ".join(side for side, on in zip(SIDES, self.following, strict=True) if on)
        source = "the headset's hands" if self.arm_source == "hands" else "the leader arms"
        if self.mode == "fine_ee":
            source = "the Joy-Cons in fine EE mode"
        parts = [f"{arms} arm{'s' if ' and ' in arms else ''} following {source}"] if arms else []
        if self.chassis_torso_on:
            parts.append("chassis and torso on")
        text = "; ".join(parts)
        return text[:1].upper() + text[1:]

    def _hands_output(self) -> HandsOutput:
        if not (self.active and any(self.following)) or None in self.hands or self.anchor is None:
            return HandsOutput(False, None)
        targets: list[HandPose | None] = []
        for held, hand, in_base, on in zip(
            self.held_hands, self.hands, self.hand_targets_in_base, self.following, strict=True
        ):
            pose = held if held is not None else hand if on else None
            targets.append(None if pose is None else pose if in_base else self.gripper_target(pose))
        return HandsOutput(True, (targets[0], targets[1]))

    @cached_property
    def _torso_joints(self) -> tuple[JointDescription, ...]:
        joints = {joint.name: joint for joint in self.config.model.load().joints}
        return tuple(joints[name] for name in TORSO)

    @cached_property
    def _neutral_torso_inverse(self) -> NDArray[np.float64]:
        pose = np.eye(4)
        for joint in self._torso_joints:
            pose = pose @ joint.parent_from_child(0.0)
        return np.asarray(np.linalg.inv(pose), dtype=np.float64)

    def _torso_motion(self) -> NDArray[np.float64]:
        """Carry a neutral-body target with the measured upper body, including tilt/yaw."""
        pose = np.eye(4)
        for joint in self._torso_joints:
            pose = pose @ joint.parent_from_child(self.feedback[joint.name])
        result: NDArray[np.float64] = pose @ self._neutral_torso_inverse
        return result

    def gripper_target(self, hand: HandPose) -> HandPose:
        """Where a gripper goes for a hand, in BASE_FRAME.

        The gripper is put as far from the robot's eyes as the hand is from where
        the operator's eyes were when the first arm started, in the directions the
        operator faced then, and is turned as the hand is. This reference rides
        with the measured torso, so lowering or tilting does not lift the arms
        to compensate in the chassis frame.
        """
        assert self.anchor is not None
        (origin, heading), (position, orientation) = self.anchor, hand
        cos, sin = math.cos(heading), math.sin(heading)
        dx, dy, dz = (value - start for value, start in zip(position, origin, strict=True))
        facing = (0.0, 0.0, -math.sin(heading / 2), math.cos(heading / 2))
        neutral = np.array(
            [
                ROBOT_EYES[0] + cos * dx + sin * dy,
                ROBOT_EYES[1] - sin * dx + cos * dy,
                ROBOT_EYES[2] + dz,
            ]
        )
        motion = self._torso_motion()
        carried = motion[:3, :3] @ neutral + motion[:3, 3]
        turn = Quaternion.from_rotation_matrix(motion[:3, :3])
        orientation = _turned(_turned(facing, orientation), _WRIST_TO_GRIPPER)
        return (
            (float(carried[0]), float(carried[1]), float(carried[2])),
            _turned((turn.x, turn.y, turn.z, turn.w), orientation),
        )

    def _follow(
        self,
        left: JoyConReading,
        right: JoyConReading,
        buttons: tuple[frozenset[str], frozenset[str]],
        presses: tuple[frozenset[str], frozenset[str]],
        dt: float,
    ) -> None:
        fine = self.mode == "fine_ee"
        next_locked: set[str] = set()
        for i, side in enumerate(SIDES):
            if side not in self.config.enabled_sides:
                continue
            names = tuple(f"r1pro/{side}_arm_joint{j}" for j in range(1, 8))
            if not self.following[i]:
                # A stopped arm holds where it stopped, and its jaw where it was.
                next_locked.update(names)
                continue
            if not fine and BUTTONS.wrist_hold[i] in buttons[i]:
                next_locked.update(names[-3:])
            down = BUTTONS.gripper[i] in buttons[i]
            self.gripper_touched[i] |= down and not self.grippers[i].trigger_was_down
            if self.gripper_touched[i]:
                step_gripper(self.grippers[i], down, mode="toggle", slew_per_s=None, dt=dt)
            else:
                self.grippers[i].trigger_was_down = down
        if fine:
            assert self.fine is not None
            frozen = (not self.following[0], not self.following[1])
            try:
                self.target.update(self.fine.step((left, right), presses, dt, frozen=frozen))
            except Exception as error:
                # A raise here would end the module's tick loop.
                self.mode = "leader"
                self.pause(f"Fine EE solver failed: {error}; {self.hint}")
            return
        if self.arm_source == "hands":
            self._follow_hands(next_locked)
        else:
            for name in self.arm_names:
                if name in next_locked:
                    if name not in self.locked:
                        self.target[name] = self.feedback[name]
                    continue
                lo, hi = self.limits[name]
                desired = min(hi, max(lo, self.leader[name]))
                self.target[name] = desired
            self.locked = next_locked
        if not self.chassis_torso_on:
            return
        raise_button, lower_button = BUTTONS.torso_lift
        lift = float(raise_button in left.pressed) - float(lower_button in left.pressed)
        pitch = -apply_deadzone(right.stick[1], self.config.deadzone)
        torso = torso_step(
            [self.target[n] for n in TORSO],
            lift,
            pitch,
            dt,
            [self.limits[n] for n in TORSO],
            self.config,
            boost=BUTTONS.boost in right.pressed,
        )
        self.target.update(zip(TORSO, torso, strict=True))

    def _follow_hands(self, next_locked: set[str]) -> None:
        """Stopped arms and held wrists, as poses: the headset arm task follows what it is given.

        A stopped arm is given the pose its hand had when it stopped, and a held
        wrist the orientation its hand had, so the arm stays or keeps its
        orientation. An arm that has not followed since the start keeps no pose.
        On a restart or release the task moves to where the hand is now, at its
        own rate, as a following arm goes to its leader. A started arm does the
        same from where it stands: it goes to its hand, then stays with it.
        """
        for i, side in enumerate(SIDES):
            hand = self.hands[i]
            if hand is None:
                continue
            arm = {f"r1pro/{side}_arm_joint{j}" for j in range(1, 8)}
            wrist = {f"r1pro/{side}_arm_joint{j}" for j in (5, 6, 7)}
            held = self.held_hands[i]
            if arm <= next_locked:
                self.held_hands[i] = held if arm <= self.locked else hand
            elif wrist <= next_locked:
                orientation = held[1] if held is not None and wrist <= self.locked else hand[1]
                self.held_hands[i] = (hand[0], orientation)
            else:
                self.held_hands[i] = None
        self.locked = next_locked
