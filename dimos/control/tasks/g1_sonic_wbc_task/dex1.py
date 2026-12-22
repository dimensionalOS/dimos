# Copyright 2025-2026 Dimensional Inc.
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

"""Coordinate SONIC body references and two Dex1 grippers on one control tick."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace

import numpy as np

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import (
    ONNX_TO_DDS,
    SONIC_KD,
    SONIC_KP,
    UPPER_BODY_ONNX_INDICES,
)
from dimos.control.task import CoordinatorState, JointCommandOutput, ResourceClaim
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import (
    G1SonicWBCTask,
    G1SonicWBCTaskConfig,
    SonicControlState,
)
from dimos.hardware.end_effectors.unitree.dex1.gripper_target import GripperTarget
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.gravity_support import GravitySupport
from dimos.robot.unitree.g1.motion_reference import (
    FloatArray,
    MotionWristRetargeter,
    MotorTargets,
)
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command

_WIRE = ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]


class SonicDex1Task(G1SonicWBCTask):
    """Use the ordinary 29-motor SONIC control step and own the two Dex1 outputs."""

    def __init__(
        self,
        name: str,
        config: G1SonicWBCTaskConfig,
        connections: Mapping[str, ConnectionSource],
        priority: int,
    ) -> None:
        super().__init__(name, config, connections[config.source], priority)
        self._generation = 0
        self._cancelled_reason: str | None = None
        self._pending: tuple[BodyTarget, float] | None = None
        self._target: BodyTarget | None = None
        self._hold_gravity = False
        self._reference_height = False
        self._support = GravitySupport()
        self.grippers = [
            GripperTarget(name, connections[name]) for name in ("left_dex1", "right_dex1")
        ]
        self._calibration = Dex1Calibration()
        self.odom: Odometry | None = None
        self.ik = MotionWristRetargeter()
        self.wire = self._default_29[_WIRE].copy()
        self._travel = np.column_stack((self._position_lower, self._position_upper))
        self._effort_limits = self._limits(Interface.EFFORT)
        self._velocity_limits = self._limits(Interface.VELOCITY)
        self._motor_fields: MotorTargets | None = None

    def _limits(self, interface: Interface) -> FloatArray:
        bounds = (
            self._connection.command_limit(joint, interface) for joint in self._joint_names_list
        )
        return np.array([(limit.lo, limit.hi) for limit in bounds], dtype=float)

    @property
    def encoder_q(self) -> FloatArray:
        return self._cached_q_29.astype(np.float64)

    @property
    def default_q(self) -> FloatArray:
        return self._default_29.astype(np.float64)

    def claim(self) -> ResourceClaim:
        body = super().claim()
        return replace(body, joints=body.joints.union(g.joint for g in self.grippers))

    def on_odometry(self, msg: Odometry, t_now: float) -> None:
        with self._control_lock:
            self.odom = msg

    def _hand(self, side: int, msg: Float32) -> None:
        with self._control_lock:
            value = float(msg.data)
            self._calibration.opening_position(value)
            hand = self.grippers[side]
            if hand.manual_opening != value:
                if self._pending or self._target:
                    self.stop_motion()
                else:
                    self._invalidate("Operator selected gripper")
                hand.manual_opening = hand.opening = value

    def on_left_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(0, message)

    def on_right_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(1, message)

    def _blocking_reason(self, now: float) -> str | None:
        if fault := self.fault_reason:
            return fault
        if self._control_state != SonicControlState.CONTROL or self._dry_run:
            return "Activate SONIC before starting a task"
        if self._webxr is not None and self._webxr.mode != "planner":
            return "Return control to the planner"
        if (
            self._target is None
            and self._cmd.any()
            and now - self._last_cmd_time <= self.config.timeout
        ):
            return "Release drive before starting an action"
        return None

    def body_state(self, now: float) -> BodyState:
        with self._control_lock:
            previous = self.ik.previous
            return BodyState(
                ts=now,
                odom=self.odom,
                encoder_q=self.encoder_q,
                default_q=self.default_q,
                planner_yaw_offset=self._pipeline.planner_yaw_offset
                if self._control_state == SonicControlState.CONTROL and self._pipeline is not None
                else 0.0,
                openings=(self.grippers[0].opening, self.grippers[1].opening),
                blocking_reason=self._blocking_reason(now),
                generation=self._generation,
                cancelled_reason=self.fault_reason or self._cancelled_reason,
                previous_q=previous.copy() if previous is not None else None,
            )

    def on_body_target(self, msg: BodyTarget, t_now: float) -> None:
        """Queue the latest reference. Only the control tick touches the solver or policy."""
        with self._control_lock:
            if msg.generation == self._generation and self._blocking_reason(t_now) is None:
                self._pending = msg, t_now

    def _invalidate(self, reason: str) -> None:
        self._generation += 1
        self._cancelled_reason = reason
        self._pending = self._target = None
        self._hold_gravity = False
        self._motor_fields = None

    def latch_fault(self, reason: str) -> None:
        # Keep the shared stop independent of the inference lock.
        super().latch_fault(reason)
        self._generation += 1

    def _reset_policy_state(self) -> None:
        if self._pending or self._target or self._reference_height:
            self._release_motion("Controller reset")
        self.wire = self._default_29[_WIRE].copy()
        super()._reset_policy_state()

    def _release_motion(self, reason: str) -> None:
        self._invalidate(reason)
        if self._pipeline is not None:
            if self._reference_height:
                self._policy.set_base_height(-1.0)
                self._reference_height = False
            self._policy.set_upper_body_wire17(None, None)
            self._arm_reference = self._default_arm_reference()
            self._arm_reference_output = None

    def stop_motion(self) -> None:
        with self._control_lock:
            self._release_motion("Operator stopped motion")
            super().stop_motion()

    def set_velocity_command(
        self, vx: float, vy: float, yaw_rate: float, t_now: float | None = None
    ) -> None:
        with self._control_lock:
            super().set_velocity_command(vx, vy, yaw_rate, t_now)
            if vx or vy or yaw_rate:
                self._release_motion("Operator selected walk")

    def can_command(self) -> bool:
        # The first motor command releases the simulated G1 from its mount.
        # Echoing an unarmed sensor reading would release it without balance.
        return self._control_state != SonicControlState.UNARMED and super().can_command()

    def can_command_gripper(self, source: str) -> bool:
        return (
            self.can_command()
            and not self._dry_run
            and any(g.name == source and g.connection.ready_for_control() for g in self.grippers)
        )

    def compute(self, state: CoordinatorState) -> list[JointCommandOutput] | None:
        with self._control_lock:
            body = super().compute(state)
            if body is None:
                return None
            assert isinstance(body, JointCommandOutput)
            if (
                self._motor_fields
                and self._control_state == SonicControlState.CONTROL
                and not self._dry_run
            ):
                body.efforts = self._motor_fields.tau.tolist()
                body.velocities = self._motor_fields.dq.tolist()
            return [
                body,
                *(
                    g.command(self._calibration)
                    for g in self.grippers
                    if self.can_command_gripper(g.name)
                ),
            ]

    def _policy_positions(self, targets: FloatArray, imu: dict[str, float]) -> FloatArray:
        self._motor_fields = None
        self._pd_efforts = None
        if self._target is None and not self._hold_gravity:
            return super()._policy_positions(targets, imu)
        # Keep the torque requested by the frozen decoder. Clipping a PD
        # equilibrium alone can discard the torque supporting extended arms.
        zero = np.zeros_like(targets, dtype=float)
        kp, kd = np.asarray(SONIC_KP), np.asarray(SONIC_KD)
        q, dq, tau = bounded_pd_command(
            targets.astype(float),
            zero,
            kp,
            kd,
            zero,
            self._travel,
            self._velocity_limits,
            self._effort_limits,
        )
        output = MotorTargets(q, dq, tau, kp, kd)
        gravity_on = self._target.gravity if self._target is not None else self._hold_gravity
        if gravity_on:
            output = self._support.command(
                output,
                self._cached_q_29.astype(float),
                self._cached_dq_29.astype(float),
                np.array([imu[k] for k in ("qw", "qx", "qy", "qz")]),
                self._travel,
                self._effort_limits,
            )
        self._motor_fields = output
        return output.q

    def _compute_policy(self, t_now: float, imu: dict[str, float]) -> list[float] | None:
        planner = self._webxr is None or self._webxr.mode == "planner"
        if self._pending is not None:
            target, received = self._pending
            self._pending = None
            self._apply_target(target, received)
        result = super()._compute_policy(t_now, imu)
        if planner and self._webxr is not None and self._webxr.mode != "planner":
            self._release_motion("Operator selected WebXR")
        return result

    def _apply_target(self, target: BodyTarget, now: float) -> None:
        if target.cancelled_reason is not None:
            self._release_motion(target.cancelled_reason)
            super().stop_motion()
            return
        if self._target is None or target.execution_id != self._target.execution_id:
            self.ik.reset(np.clip(self._cached_q_29, self.ik.lower, self.ik.upper))
        self._target = target if target.running else None
        self._hold_gravity = bool(target.gravity)
        self._cancelled_reason = None
        for hand, opening in zip(self.grippers, target.openings, strict=True):
            hand.opening = opening
        if target.wrists is not None:
            assert target.wrist_quat is not None
            posture = self.default_q
            if target.yaw is not None:
                posture[12] = target.yaw
            posture[14] = np.clip(target.pitch, self.ik.lower[14], self.ik.upper[14])
            solved = self.ik.solve(
                posture,
                target.wrists,
                target.wrist_quat,
                continuity_m_per_rad=target.continuity_m_per_rad,
            )
            self.wire = solved[_WIRE].astype(np.float32)
        self._policy.set_upper_body_wire17(self.wire, None)
        if target.height is not None:
            self._policy.set_base_height(target.height)
            self._reference_height = target.height != -1.0
        vx, vy, yaw_rate = target.drive
        super().set_velocity_command(vx, vy, yaw_rate, now)


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> SonicDex1Task:
    config = G1SonicWBCTaskConfig.model_validate({**cfg.params, "joint_names": cfg.joint_names})
    return SonicDex1Task(cfg.name, config, connections, cfg.priority)
