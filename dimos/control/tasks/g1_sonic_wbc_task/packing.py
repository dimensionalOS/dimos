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

"""Translate task-space packing requests into native SONIC planner and encoder inputs."""

from __future__ import annotations

from collections.abc import Mapping
import time

import numpy as np
from scipy.spatial.transform import Rotation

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
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import (
    FloatArray,
    KeypointPoses,
    MotionWristRetargeter,
    MotorTargets,
)
from dimos.robot.unitree.g1.packing_control import PackingControl
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command

_WIRE = ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]


class SonicPackingTask(G1SonicWBCTask, PackingControl):
    """Use the ordinary 29-motor SONIC control step and own the two Dex1 outputs."""

    def __init__(
        self,
        name: str,
        config: G1SonicWBCTaskConfig,
        connections: Mapping[str, ConnectionSource],
        priority: int,
    ) -> None:
        super().__init__(name, config, connections[config.source], priority)
        PackingControl.__init__(self, connections, self._control_lock)
        self.pickup_policy: PickupPolicy | None = None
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
    def _encoder_q(self) -> FloatArray:
        return self._cached_q_29.astype(np.float64)

    @property
    def default_q(self) -> FloatArray:
        return self._default_29.astype(np.float64)

    def claim(self) -> ResourceClaim:
        return self._claim_hands(super().claim())

    def _blocking_reason(self) -> str | None:
        if self._control_state != SonicControlState.CONTROL or self._dry_run:
            return self.fault_reason or "Activate SONIC before starting a task"
        if self._webxr is not None and self._webxr.mode != "planner":
            return "Return control to the planner"
        if self._cmd.any() and time.perf_counter() - self._last_cmd_time <= self.config.timeout:
            return "Release drive before starting an action"
        return self.fault_reason

    def _begin(self, program: PoseProgram) -> ProgramExecution:
        self.ik.reset(np.clip(self._cached_q_29, self.ik.lower, self.ik.upper))
        return super()._begin(program)

    def _release_motion(self, reason: str) -> None:
        self._cancel_packing(reason)
        self._motor_fields = None
        if self._pipeline is not None:
            if self.execution and self.execution.program.phase == "carry":
                self._policy.set_base_height(-1.0)
            self._policy.set_upper_body_wire17(None, None)

    def stop_motion(self) -> None:
        with self.lock:
            self._release_motion("Operator stopped motion")
            super().stop_motion()

    def on_twist_command(self, msg: Twist, t_now: float) -> None:
        with self.lock:
            if msg.linear.x or msg.linear.y or msg.angular.z:
                self._release_motion("Operator selected walk")
            super().on_twist_command(msg, t_now)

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
        with self.lock:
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
            return self._with_hands(body)

    def _policy_positions(self, targets: FloatArray, imu: dict[str, float]) -> FloatArray:
        self._motor_fields = None
        if not (self.packing and self.execution and self.execution.running):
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
        if self.packing.support:
            output = self.packing.support.command(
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
        if self._control_state == SonicControlState.CONTROL and self.packing and self.execution:
            if self._webxr and self._webxr.mode != "planner":
                self._release_motion("Operator selected WebXR")
            if self.execution.running:
                self._advance(t_now)
        return super()._compute_policy(t_now, imu)

    def _planner_heading(self, actual: KeypointPoses) -> float:
        yaw = Rotation.from_quat(actual.orientations[0], scalar_first=True).as_euler("xyz")[2]
        return float(yaw + self._policy.planner_yaw_offset)

    def _grasp_origin(self) -> KeypointPoses:
        assert self.ik.previous is not None
        return self.kinematics.local(self.ik.previous)

    def _track_wrists(
        self, wrists: FloatArray, wrist_quat: FloatArray, pitch: float, yaw: float | None = None
    ) -> None:
        assert self.packing
        posture = self.default_q
        # The world-frame chest request is a soft IK prior.
        if yaw is not None:
            posture[12] = yaw
        posture[14] = np.clip(pitch, self.ik.lower[14], self.ik.upper[14])
        solved = self.ik.solve(
            posture,
            wrists,
            wrist_quat,
            continuity_m_per_rad=self.packing.candidate.continuity_m_per_rad,
        )
        self.wire = solved[_WIRE].astype(np.float32)

    def _advance(self, now: float) -> None:
        assert self.execution and self.packing
        self._advance_program(now)
        phase = self.execution.program.phase
        if self.execution.state != "cancelled":
            self._policy.set_upper_body_wire17(self.wire, None)
        if phase == "carry":
            height = (
                -1.0
                if self.execution.state == "cancelled"
                else self.packing.candidate.planner_height_m
            )
            self._policy.set_base_height(height)
        elif phase == "center":
            self._policy.set_base_height(-1.0)
        super().set_velocity_command(self.drive[0], self.drive[1], self.drive[2], now)


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> SonicPackingTask:
    config = G1SonicWBCTaskConfig.model_validate({**cfg.params, "joint_names": cfg.joint_names})
    return SonicPackingTask(cfg.name, config, connections, cfg.priority)
