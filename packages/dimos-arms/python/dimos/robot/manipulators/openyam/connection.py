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

"""OpenYAM CAN connection and its joint/Cartesian policy tracker."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace
import math
import time
from typing import Any, Literal
import uuid

import numpy as np
from pydantic import model_validator
from reactivex.disposable import Disposable
from typing_extensions import Self

from dimos.control.connection.connection_module import Values
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import movable_joints
from dimos.control.mit.arm import ArmReading
from dimos.control.policy_tracker import (
    ArmSample,
    Bounds,
    Goal,
    JointGoal,
    PolicyTracker,
    PolicyTrackerConfig,
    PoseGoal,
    PositionGoal,
    Vector,
    bounded,
    validate_pose_target,
)
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.damiao.arm import DamiaoArm
from dimos.robot.manipulators.damiao.connection import (
    DamiaoConnection,
    DamiaoConnectionConfig,
)
from dimos.robot.manipulators.openyam.config import (
    OPENYAM,
    OPENYAM_POLICY_MODEL_SHA256,
    OPENYAM_POLICY_MODEL_URI,
    OPENYAM_POLICY_TCP,
    OPENYAM_TEACH_DAMPING as OPENYAM_TEACH_DAMPING,
)
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS
from dimos.utils.optional_dependencies import check_imports

# Reviewed policy plant: q_des, zero dq_des and no gravity feedforward.
_KP = (50, 60, 50, 25, 15, 10)
_KD = (3, 4, 3, 2, 1, 0.8)
_JAW = "joint7"
# Same-host monotonic timestamps; ingress must not refresh the reference lifetime.
REFERENCE_TIMEOUT = 0.10
# Keep accepting the pre-URDF base label for existing typed publishers.
_LEGACY_TCP_REFERENCE_FRAME = "openyam_base"
# A joint reference this close to the one that took over from the EE stream is
# still that hold: about three encoder counts, far below one tick of a real move.
_HOLD_TOLERANCE = 1e-3
# An arm this close to the hold stands on it (about 2 mm at the tip): the hold
# of a still arm is within 2e-3 rad of it, the hold of a moving one 2e-2 or more.
_HOLD_SETTLED = 5e-3
# The actor stands a few millimetres and degrees off a pose target it holds. An
# EE target this close to the TCP pose of the hold is that same place.
_HOLD_REACH = 0.005
_HOLD_TURN = math.cos(math.radians(5.0) / 2)


def _on_hold(q: Vector, hold: Vector, tolerance: float = _HOLD_TOLERANCE) -> bool:
    return max(abs(a - b) for a, b in zip(q, hold, strict=True)) <= tolerance


class OpenYamPolicyArm(DamiaoArm):
    """Stock lifecycle and measured halt, with separate active arm/jaw writes."""

    def command_jaw(self, position: float) -> None:
        if not self.active:
            raise RuntimeError("Damiao robot is inactive")
        (jaw,) = self.robot.grippers
        closed, opened = self._travel[jaw.joint]
        opening = (position - closed) / (opened - closed)
        if not 0 <= opening <= 1:
            raise ValueError("gripper target is outside its URDF travel")
        self._grippers[jaw.name].set_opening(opening)
        self._targets[jaw.joint] = position

    def submit_policy(self, q: Vector) -> None:
        if not self.active:
            raise RuntimeError("Damiao robot is inactive")
        self._arms["arm"].mit_control(np.column_stack((_KP, _KD, q, (0.0,) * 6, (0.0,) * 6)))


class OpenYamConnectionConfig(DamiaoConnectionConfig):
    source: str = "yam"
    can_port: str
    use_rl_policy: bool = True
    priority: Literal["ee", "joint"] = "ee"
    ee_mode: Literal["pose", "position"] = "pose"
    model_uri: str = OPENYAM_POLICY_MODEL_URI
    model_sha256: str | None = None

    @model_validator(mode="after")
    def _set_model(self) -> Self:
        if not self.can_port.strip():
            raise ValueError("CAN selector must not be empty")
        if self.model is None:
            self.model = OPENYAM.model
        if self.model_uri == OPENYAM_POLICY_MODEL_URI:
            if (
                self.model_sha256 is not None
                and self.model_sha256.lower() != OPENYAM_POLICY_MODEL_SHA256
            ):
                raise ValueError("Cannot override the digest of the default OpenYAM model")
            self.model_sha256 = OPENYAM_POLICY_MODEL_SHA256
        return self


class OpenYamConnection(DamiaoConnection):
    """One OpenYAM arm and jaw on a Damiao bus.

    With ``teach=True`` the arm runs with zero stiffness and teaching damping,
    gravity is compensated, and the jaw is passive: it follows the operator
    instead of holding an opening.
    """

    config: OpenYamConnectionConfig
    robot = OPENYAM
    ee_pose_command: In[PoseStamped]

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        super().check_dependencies(**kwargs)
        if kwargs.get("use_rl_policy", True) and not (
            kwargs.get("teach") or kwargs.get("config_writes")
        ):
            check_imports(cls, "onnxruntime", owner="dimos-control")

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._tracker: PolicyTracker | None = None
        self._bounds: Bounds = ()
        self._sample: ArmSample | None = None
        self._joint_goal: JointGoal | None = None
        self._ee_goal: PoseGoal | PositionGoal | None = None
        self._selected: Goal | None = None
        self._last_joint_stamp: float = float("-inf")
        self._last_ee_stamp: float = float("-inf")
        self._policy_write_until: float | None = None
        self._last_submitted: Goal | None = None
        self._idle_goal: Goal | None = None
        self._tcp_pose: Callable[[Vector], Vector] | None = None
        # The joint hold that took over from the EE stream and the EE target the
        # actor gets for it, while that hold lasts.
        self._hold: tuple[Vector, Vector] | None = None

    @property
    def _uses_policy(self) -> bool:
        return self.config.use_rl_policy and not self.config.teach and not self.config.config_writes

    def _make_arm(self, ports: list[str]) -> DamiaoArm:
        if self._uses_policy:
            return OpenYamPolicyArm(self.robot, ports)
        return super()._make_arm(ports)

    @rpc
    def start(self) -> None:
        if not self._uses_policy:
            super().start()
            return
        if self._tracker is not None or self._stopping:
            raise RuntimeError("construct a fresh OpenYAM connection to restart")
        assert self.config.model is not None
        joints = {joint.name: joint for joint in movable_joints(self.config.model)}
        if tuple(self.robot.arm_joint_names) != tuple(OPENYAM_ARM_JOINTS):
            raise ValueError("OpenYAM arm order differs from the actor ABI")
        bounds = []
        for name in OPENYAM_ARM_JOINTS:
            joint = joints[name]
            if joint.lower is None or joint.upper is None:
                raise ValueError("OpenYAM policy requires six bounded arm joints")
            bounds.append((max(joint.lower, -12.5), min(joint.upper, 12.5)))
        self._bounds = tuple(bounds)
        fk = PinocchioFK(
            self.config.model, OPENYAM_ARM_JOINTS, self.robot.base_link, (OPENYAM_POLICY_TCP,)
        )
        self._tcp_pose = lambda q: fk.xyz_wxyz(q, OPENYAM_POLICY_TCP)
        self._tracker = PolicyTracker(
            PolicyTrackerConfig(
                dof=len(OPENYAM_ARM_JOINTS),
                history_len=16,
                period=0.020,
                joint_bounds=self._bounds,
                fk=self._tcp_pose,
                model_uri=self.config.model_uri,
                expected_sha256=self.config.model_sha256,
            ),
            self._prepare_policy,
            self._submit_policy,
            self._policy_failed,
        )
        try:
            # Standalone joint-only blueprints do not bind an EE transport.
            if self.ee_pose_command.transport is not None:
                self.register_disposable(
                    Disposable(self.ee_pose_command.subscribe(self._on_ee_pose))
                )
            super().start()
        except Exception:
            self.stop()
            raise

    @rpc
    def stop(self) -> None:
        try:
            super().stop()
        finally:
            with self._hardware_lock:
                self._last_joint_stamp = self._last_ee_stamp = float("-inf")
            tracker, self._tracker = self._tracker, None
            if tracker is not None:
                tracker.close()

    def _on_position(self, msg: JointState) -> None:
        if not self._uses_policy:
            super()._on_position(msg)
            return
        with self._hardware_lock:
            # Measure age at admission, including time spent waiting for I/O.
            now = time.monotonic()
            age = time.time() - msg.ts
            timeout = min(REFERENCE_TIMEOUT, self.config.deadman_timeout_s)
            if (
                not self._connected
                or self._stopping
                or self._fault is not None
                or not 0 <= age < timeout
                or msg.ts <= self._last_joint_stamp
            ):
                return
            try:
                values = joint_state_to_values(msg, (Interface.POSITION,))
            except ValueError as error:
                self._report(str(error), rejection=True)
                return
            accepted = self._validate_own_command(values)
            if accepted is None:
                return
            try:
                self._write_references_locked(accepted, now, now - age, stamp=msg.ts)
            except Exception as error:
                self._handle_write_failure_locked(error)

    def write(self, values: Values) -> None:
        if not self._uses_policy:
            super().write(values)
            return
        now = time.monotonic()
        self._write_references_locked(values, now, now)

    def _write_references_locked(
        self, values: Values, now: float, issued_at: float, *, stamp: float | None = None
    ) -> None:
        arm = self._arm
        if not isinstance(arm, OpenYamPolicyArm) or self._fault is not None or self._stopping:
            raise RuntimeError(self._fault or "OpenYAM policy arm is inactive")
        prefix = f"{self.config.source}/"
        keys = [f"{prefix}{name}/position" for name in OPENYAM_ARM_JOINTS]
        goal = None
        if any(key in values for key in keys):
            if not all(key in values for key in keys):
                self._report(
                    "OpenYAM policy requires a complete six-joint reference", rejection=True
                )
            else:
                target = tuple(values[key] for key in keys)
                if not bounded(target, self._bounds):
                    self._report("out-of-range OpenYAM joint reference", rejection=True)
                else:
                    now = time.monotonic()
                    self._expire_write_locked(now)
                    if self._fault is not None:
                        return
                    deadline = issued_at + min(REFERENCE_TIMEOUT, self.config.deadman_timeout_s)
                    goal = JointGoal("", issued_at, deadline, target)
        jaw = f"{prefix}{_JAW}/position"
        if goal is None and jaw not in values:
            return
        if stamp is not None:
            self._last_joint_stamp = stamp
            self._note_command_locked()
        if goal is not None:
            self._joint_goal = goal
            self._select_policy_locked(now)
        if jaw in values:
            arm.command_jaw(values[jaw])

    def _on_ee_pose(self, msg: PoseStamped) -> None:
        p, r = msg.position, msg.orientation
        target: Vector = (p.x, p.y, p.z, r.w, r.x, r.y, r.z)
        with self._hardware_lock:
            now = time.monotonic()
            age = time.time() - msg.ts
            timeout = min(REFERENCE_TIMEOUT, self.config.deadman_timeout_s)
            if (
                not self._connected
                or self._stopping
                or self._fault is not None
                or not 0 <= age < timeout
                or msg.ts <= self._last_ee_stamp
                or msg.frame_id not in (self.robot.base_link, _LEGACY_TCP_REFERENCE_FRAME)
            ):
                return
            goal = PoseGoal("", now - age, now - age + timeout, target)
            try:
                validate_pose_target(target)
            except ValueError as error:
                self._report(str(error), rejection=True)
                return
            self._expire_write_locked(now)
            if self._fault is not None:
                return
            if self.config.ee_mode == "position":
                previous = self._ee_goal
                if previous is not None and now < previous.deadline:
                    target = (*target[:3], *previous.target[3:])
                self._ee_goal = PositionGoal("", goal.issued_at, goal.deadline, target)
            else:
                self._ee_goal = goal
            self._last_ee_stamp = msg.ts
            self._note_command_locked()
            self._select_policy_locked(now)

    def _select_policy_locked(self, now: float) -> None:
        # Keep the other interface's latest fresh command for fall-through.
        if self._joint_goal is not None and now >= self._joint_goal.deadline:
            self._joint_goal = None
        if self._ee_goal is not None and now >= self._ee_goal.deadline:
            self._ee_goal = None
        joint, ee = self._joint_goal, self._ee_goal
        goal = (ee or joint) if self.config.priority == "ee" else (joint or ee)
        tracker = self._tracker
        if self._expire_write_locked(now):
            return
        if tracker is None or not self._connected or self._stopping or self._fault:
            self._selected = None
            return
        if goal is None:
            last, until = self._last_submitted, self._policy_write_until
            if (
                last is None
                or until is None
                or self._selected is None
                or last.session != self._selected.session
            ):
                if until is not None:
                    self.halt()
                self._selected = None
                return
            # Preserve the last submitted target and its actor history during a
            # short gap, but an idle inference must never renew the watchdog.
            if self._idle_goal is None:
                self._idle_goal = replace(last, deadline=until)
            self._selected = self._idle_goal
            tracker.offer(self._idle_goal)
            return
        old = self._selected
        goal = self._hold_as_ee_locked(goal, old)
        session = (
            old.session
            if old is not None
            and self._idle_goal is None
            and type(old) is type(goal)
            and now < old.deadline
            else uuid.uuid4().hex
        )
        # In-flight authority changes on mode switches and idle exit, but the
        # accepted command history stays continuous until measured hold/revocation.
        history_session = old.history_session if old is not None else session
        self._idle_goal = None
        self._selected = replace(goal, session=session, history_session=history_session)
        tracker.offer(self._selected)

    def _hold_as_ee_locked(
        self, goal: JointGoal | PoseGoal | PositionGoal, old: Goal | None
    ) -> JointGoal | PoseGoal | PositionGoal:
        """Give the actor the joint hold that follows EE control as an EE goal.

        When the EE stream ends, the coordinator's joint reference takes over:
        a constant hold. Switching the actor to joint mode there makes the arm
        swing, so while that reference stays put the actor keeps the kind of
        goal it had. Its target is the TCP pose of the hold; when the arm
        already stands on the hold and the EE target it had is that same place,
        it keeps that target, so that nothing moves. The goal carries the joint
        reference's issue time and deadline, so the hold lives exactly as long
        as the coordinator keeps sending it. A reference that moves away is a
        real joint command and goes to the actor as such from then on.
        """
        hold, self._hold = self._hold, None
        if (
            self.config.priority != "ee"
            or self._tcp_pose is None
            or not isinstance(goal, JointGoal)
            or old is None
            or isinstance(old, JointGoal)
        ):
            return goal
        if hold is None:
            # Start only straight from a live EE goal, not from an idle gap.
            if self._idle_goal is not None:
                return goal
            pose = self._tcp_pose(goal.target)
            if isinstance(old, PositionGoal):
                # Position mode conditions on the grip anchor orientation: keep it.
                pose = (*pose[:3], *old.target[3:])
            sample = self._sample
            if (
                sample is not None
                and _on_hold(sample.q, goal.target, _HOLD_SETTLED)
                and math.dist(old.target[:3], pose[:3]) <= _HOLD_REACH
                and abs(sum(a * b for a, b in zip(old.target[3:], pose[3:], strict=True)))
                >= _HOLD_TURN
            ):
                pose = old.target
            hold = (goal.target, pose)
        elif not _on_hold(goal.target, hold[0]):
            return goal
        self._hold = hold
        kind = PositionGoal if isinstance(old, PositionGoal) else PoseGoal
        return kind("", goal.issued_at, goal.deadline, hold[1])

    def _hand_over_write_locked(self, now: float) -> bool:
        """Move the write window from an ended EE stream to the fresh joint reference.

        The window follows the last submitted goal, so it closes together with
        the last EE goal even while the coordinator's joint reference is fresh
        and about to take over. Halting there would drop the actor's history
        for a reference that is accepted a moment later anyway. Once per EE
        stream, the window moves to that reference's own issue time instead; it
        is not extended again until the actor writes.
        """
        joint, old = self._joint_goal, self._selected
        if (
            self.config.priority != "ee"
            or self._hold is not None
            or self._idle_goal is not None
            or old is None
            or isinstance(old, JointGoal)
            or now < old.deadline
            or joint is None
            or now >= joint.deadline
        ):
            return False
        self._policy_write_until = joint.issued_at + self.config.deadman_timeout_s
        return True

    def _expire_write_locked(self, now: float) -> bool:
        if self._policy_write_until is None or now < self._policy_write_until:
            return False
        if self._hand_over_write_locked(now):
            return False
        self.halt()
        return True

    def _live_policy_locked(self, goal: Goal, now: float) -> bool:
        return (
            self._connected
            and not self._stopping
            and self._fault is None
            and self._selected is not None
            and goal.session == self._selected.session
            and (self._idle_goal is None or goal is self._idle_goal)
            and now < goal.deadline
            and (self._policy_write_until is None or now < self._policy_write_until)
        )

    def _prepare_policy(self, goal: Goal) -> ArmSample | None:
        with self._hardware_lock:
            now = time.monotonic()
            sample = self._sample
            if (
                self._live_policy_locked(goal, now)
                and sample is not None
                and now - sample.at < REFERENCE_TIMEOUT
            ):
                return sample
            return None

    def _submit_policy(self, goal: Goal, sample: ArmSample, q_des: Vector) -> bool:
        with self._hardware_lock:
            now = time.monotonic()
            arm = self._arm
            if (
                not self._live_policy_locked(goal, now)
                or now - sample.at >= REFERENCE_TIMEOUT
                or not isinstance(arm, OpenYamPolicyArm)
            ):
                return False
            # Arm the hold before I/O: a failed batch may be partially sent.
            if goal is not self._idle_goal:
                self._policy_write_until = goal.issued_at + self.config.deadman_timeout_s
            arm.submit_policy(q_des)
            if goal is not self._idle_goal:
                self._last_submitted = goal
            return True

    def _policy_failed(self, goal: Goal) -> None:
        with self._hardware_lock:
            if self._selected is not None and self._selected.session == goal.session:
                self.halt()

    def _revoke_policy_locked(self) -> None:
        self._joint_goal = self._ee_goal = self._selected = None
        self._last_submitted = self._idle_goal = None
        self._policy_write_until = None
        self._hold = None

    def halt(self) -> None:
        # Fence inference before the stock measured hold. Disable on hold failure.
        self._revoke_policy_locked()
        if not self._uses_policy:
            super().halt()
            return
        try:
            super().halt()
        except Exception as error:
            self._feedback_failed(error)

    def _feedback_failed(self, error: Exception) -> None:
        self._revoke_policy_locked()
        super()._feedback_failed(error)

    def _read_state(self) -> ArmReading:
        at = time.monotonic()
        reading = super()._read_state()
        if self._tracker is not None:
            self._sample = ArmSample(at, tuple(reading.position[:6]), tuple(reading.velocity[:6]))
            self._select_policy_locked(time.monotonic())
        return reading

    def can_ports(self) -> list[str]:
        return [self.config.can_port]
