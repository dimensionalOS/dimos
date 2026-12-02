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

"""Dual OpenYAM connection with independent joint-reference tracking on each bus."""

from __future__ import annotations

from dataclasses import dataclass
from functools import partial
import time
from typing import Any
import uuid

from pydantic import model_validator
from typing_extensions import Self

from dimos.control.connection.connection_module import Values
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import movable_joints
from dimos.control.policy_tracker import (
    ArmSample,
    Bounds,
    Goal,
    JointGoal,
    PolicyTracker,
    PolicyTrackerConfig,
    Vector,
    bounded,
)
from dimos.core.core import rpc
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.damiao.arm import ArmReading, DamiaoArm
from dimos.robot.manipulators.damiao.connection import DamiaoConnection, DamiaoConnectionConfig
from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM, DUAL_OPENYAM_SIDES
from dimos.robot.manipulators.dual_openyam.joints import DUAL_OPENYAM_DOF_PER_ARM
from dimos.robot.manipulators.openyam.config import (
    OPENYAM,
    OPENYAM_POLICY_MODEL_SHA256,
    OPENYAM_POLICY_MODEL_URI,
    OPENYAM_POLICY_TCP,
)
from dimos.robot.manipulators.openyam.connection import REFERENCE_TIMEOUT, OpenYamPolicyArm
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS


class DualOpenYamConnectionConfig(DamiaoConnectionConfig):
    source: str = "dual_openyam"
    left_can_port: str
    right_can_port: str
    use_rl_policy: bool = True
    model_uri: str = OPENYAM_POLICY_MODEL_URI
    model_sha256: str | None = None

    @model_validator(mode="after")
    def _set_model(self) -> Self:
        ports = (self.left_can_port, self.right_can_port)
        if any(not port.strip() for port in ports):
            raise ValueError("CAN selector must not be empty")
        if self.left_can_port == self.right_can_port:
            raise ValueError("Dual OpenYAM requires distinct CAN selectors")
        if self.model is None:
            self.model = DUAL_OPENYAM.model
        if self.model_uri == OPENYAM_POLICY_MODEL_URI:
            if (
                self.model_sha256 is not None
                and self.model_sha256.lower() != OPENYAM_POLICY_MODEL_SHA256
            ):
                raise ValueError("Cannot override the digest of the default OpenYAM model")
            self.model_sha256 = OPENYAM_POLICY_MODEL_SHA256
        return self


@dataclass
class _PolicySide:
    bus: str
    keys: tuple[str, ...]
    jaw: str
    jaw_key: str
    state_slice: slice
    bounds: Bounds
    tracker: PolicyTracker | None = None
    sample: ArmSample | None = None
    goal: JointGoal | None = None
    write_until: float = float("inf")
    last_arm_stamp: float = float("-inf")
    last_jaw_stamp: float = float("-inf")


class DualOpenYamConnection(DamiaoConnection):
    """Track six-joint references per arm; each jaw remains a stock opening command.

    The coordinator still owns scalar arbitration and records its joint targets.
    Policy inference and reference expiry are independent per side; a failure of
    the shared device/feedback boundary still fails closed for the entire robot.
    """

    config: DualOpenYamConnectionConfig
    robot = DUAL_OPENYAM

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._policy_sides: list[_PolicySide] = []

    @property
    def _uses_policy(self) -> bool:
        return self.config.use_rl_policy and not self.config.teach and not self.config.config_writes

    def can_ports(self) -> list[str]:
        return [self.config.left_can_port, self.config.right_can_port]

    def _make_arm(self, ports: list[str]) -> DamiaoArm:
        if self._uses_policy:
            return OpenYamPolicyArm(self.robot, ports)
        return super()._make_arm(ports)

    def _start_trackers(self) -> None:
        assert self.config.model is not None
        joints = {joint.name: joint for joint in movable_joints(self.config.model)}
        # Joint-mode TCP conditioning uses the actor's single-arm base and TCP,
        # not the mounted dual-arm planning model's grasp frame. Both buses
        # expose the same motor coordinates, in their respective joint1..6 order.
        fk = PinocchioFK(
            OPENYAM.model, OPENYAM_ARM_JOINTS, OPENYAM.base_link, (OPENYAM_POLICY_TCP,)
        )
        prefix = f"{self.config.source}/"
        for index, (side, bus) in enumerate(zip(DUAL_OPENYAM_SIDES, self.robot.buses, strict=True)):
            names = tuple(motor.name for motor in bus.arm)
            dof = DUAL_OPENYAM_DOF_PER_ARM
            if (
                bus.name != f"{side}_arm"
                or names != tuple(f"{side}_joint{i}" for i in range(1, dof + 1))
                or bus.gripper is None
                or bus.gripper.joint != f"{side}_gripper"
            ):
                raise ValueError(f"{side} bus topology differs from the OpenYAM actor ABI")
            bounds = []
            for name in names:
                joint = joints[name]
                if joint.lower is None or joint.upper is None:
                    raise ValueError(f"OpenYAM policy requires bounded joint {name}")
                bounds.append((max(joint.lower, -12.5), min(joint.upper, 12.5)))
            jaw = bus.gripper.joint
            state = _PolicySide(
                bus.name,
                tuple(f"{prefix}{name}/position" for name in names),
                jaw,
                f"{prefix}{jaw}/position",
                slice(index * dof, (index + 1) * dof),
                tuple(bounds),
            )
            self._policy_sides.append(state)
            state.tracker = PolicyTracker(
                PolicyTrackerConfig(
                    dof=dof,
                    history_len=16,
                    period=0.020,
                    joint_bounds=state.bounds,
                    fk=lambda q: fk.xyz_wxyz(q, OPENYAM_POLICY_TCP),
                    model_uri=self.config.model_uri,
                    expected_sha256=self.config.model_sha256,
                ),
                partial(self._prepare_policy, state),
                partial(self._submit_policy, state),
                partial(self._policy_failed, state),
            )

    @rpc
    def start(self) -> None:
        if not self._uses_policy:
            super().start()
            return
        if self._policy_sides or self._stopping:
            raise RuntimeError("construct a fresh Dual OpenYAM connection to restart")
        try:
            self._start_trackers()
        except Exception:
            self.stop()
            raise
        super().start()

    @rpc
    def stop(self) -> None:
        try:
            super().stop()
        finally:
            with self._hardware_lock:
                states, self._policy_sides = self._policy_sides, []
                for state in states:
                    state.goal = None
                    state.sample = None
            # A worker can be waiting for the hardware lock to reject its result.
            errors = []
            for state in states:
                if state.tracker is not None:
                    try:
                        state.tracker.close()
                    except RuntimeError as error:
                        errors.append(error)
            if errors:
                raise ExceptionGroup("Dual OpenYAM policy shutdown failed", errors)

    def _arm_deadman(self, seq: int) -> None:
        # Keep inherited status accounting but not a global watchdog: a packet
        # for one arm or jaw may not extend the other arm's write authority.
        if not self._uses_policy:
            super()._arm_deadman(seq)

    def _on_position(self, msg: JointState) -> None:
        if not self._uses_policy:
            super()._on_position(msg)
            return
        try:
            values = joint_state_to_values(msg, (Interface.POSITION,))
        except ValueError as error:
            self._report(str(error), rejection=True)
            return
        with self._hardware_lock:
            self._admit(values, stamp=msg.ts)

    def command(self, values: Values) -> None:
        if not self._uses_policy:
            super().command(values)
            return
        with self._hardware_lock:
            self._admit(values, stamp=None)

    def _admit(self, values: Values, *, stamp: float | None) -> None:
        accepted = self._validate_own_command(values)
        if accepted is None:
            return
        try:
            if self._write_references(accepted, stamp=stamp):
                self._note_command_locked()
        except Exception as error:
            self._handle_write_failure_locked(error)

    def write(self, values: Values) -> None:
        if not self._uses_policy:
            super().write(values)
            return
        self._write_references(values, stamp=None)

    def _write_references(self, values: Values, *, stamp: float | None) -> bool:
        arm = self._arm
        if not self._policy_ready or not isinstance(arm, OpenYamPolicyArm):
            return False
        now = time.monotonic()
        age = time.time() - stamp if stamp is not None else 0.0
        timeout = min(REFERENCE_TIMEOUT, self.config.deadman_timeout_s)
        if not 0 <= age < timeout:
            return False
        issued_at = now - age
        deadline = issued_at + timeout
        accepted = False
        for state in self._policy_sides:
            self._expire(state, time.monotonic())
            if not self._policy_ready or time.monotonic() >= deadline:
                break
            if (stamp is None or stamp > state.last_arm_stamp) and any(
                key in values for key in state.keys
            ):
                if not all(key in values for key in state.keys):
                    self._report(f"{state.bus} policy requires all six joints", rejection=True)
                else:
                    target = tuple(values[key] for key in state.keys)
                    if bounded(target, state.bounds):
                        goal = state.goal
                        session = goal.session if goal is not None else uuid.uuid4().hex
                        state.goal = JointGoal(session, issued_at, deadline, target)
                        if stamp is not None:
                            state.last_arm_stamp = stamp
                        assert state.tracker is not None
                        state.tracker.offer(state.goal)
                        accepted = True
                    else:
                        self._report(f"out-of-range {state.bus} reference", rejection=True)
            if (
                state.jaw_key in values
                and (stamp is None or stamp > state.last_jaw_stamp)
                and time.monotonic() < deadline
            ):
                if stamp is not None:
                    state.last_jaw_stamp = stamp
                try:
                    arm.command_jaw(values[state.jaw_key], joint=state.jaw)
                except Exception as error:
                    self._report(f"{state.jaw} write failed: {type(error).__name__}: {error}")
                    self._hold_policy_side(state)
                else:
                    accepted = True
        return accepted

    @property
    def _policy_ready(self) -> bool:
        return self._connected and not self._stopping and self._fault is None

    def _live(self, state: _PolicySide, goal: Goal, now: float) -> bool:
        return (
            self._policy_ready
            and state.goal is not None
            and goal.session == state.goal.session
            and now < min(goal.deadline, state.goal.deadline, state.write_until)
        )

    def _prepare_policy(self, state: _PolicySide, goal: Goal) -> ArmSample | None:
        with self._hardware_lock:
            now = time.monotonic()
            sample = state.sample
            if (
                self._live(state, goal, now)
                and sample is not None
                and now - sample.at < REFERENCE_TIMEOUT
            ):
                return sample
            return None

    def _submit_policy(
        self, state: _PolicySide, goal: Goal, sample: ArmSample, q_des: Vector
    ) -> bool:
        with self._hardware_lock:
            now = time.monotonic()
            arm = self._arm
            if (
                not self._live(state, goal, now)
                or now - sample.at >= REFERENCE_TIMEOUT
                or not isinstance(arm, OpenYamPolicyArm)
            ):
                return False
            state.write_until = goal.deadline
            arm.submit_policy(q_des, bus=state.bus)
            return True

    def _hold_policy_side(self, state: _PolicySide) -> None:
        state.goal = None
        state.write_until = float("inf")
        arm = self._arm
        if self._policy_ready and arm is not None:
            try:
                arm.hold_arm(state.bus)
            except Exception as error:
                self._feedback_failed(error)

    def _expire(self, state: _PolicySide, now: float) -> None:
        if state.goal is not None and now >= min(state.goal.deadline, state.write_until):
            self._hold_policy_side(state)
            with self._lock:
                self._deadman_fired = True

    def _policy_failed(self, state: _PolicySide, goal: Goal) -> None:
        with self._hardware_lock:
            if state.goal is not None and state.goal.session == goal.session:
                self._report(f"{state.bus} policy failed; holding measured position")
                self._hold_policy_side(state)

    def halt(self) -> None:
        for state in self._policy_sides:
            state.goal = None
            state.write_until = float("inf")
            state.sample = None
        if not self._uses_policy:
            super().halt()
            return
        try:
            super().halt()
        except Exception as error:
            self._feedback_failed(error)

    def _feedback_failed(self, error: Exception) -> None:
        for state in self._policy_sides:
            state.goal = None
            state.write_until = float("inf")
            state.sample = None
        super()._feedback_failed(error)

    def _read_state(self) -> ArmReading:
        at = time.monotonic()
        reading = super()._read_state()
        for state in self._policy_sides:
            self._expire(state, time.monotonic())
            if not self._policy_ready:
                break
            state.sample = ArmSample(
                at,
                tuple(reading.position[state.state_slice]),
                tuple(reading.velocity[state.state_slice]),
            )
            if state.goal is not None and state.tracker is not None:
                state.tracker.offer(state.goal)
        return reading
