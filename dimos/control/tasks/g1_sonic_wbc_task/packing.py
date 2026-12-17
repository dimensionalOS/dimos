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
from dataclasses import replace
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.connection_source import ConnectionSource
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma.kinematics import KeypointKinematics
from dimos.control.holosoma.reference import FivePointTrajectory, WorldTrajectory
from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS, UPPER_BODY_ONNX_INDICES
from dimos.control.task import CoordinatorState, JointCommandOutput, ResourceClaim
from dimos.control.tasks.g1_holosoma_task.grippers import GripperTarget
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import (
    G1SonicWBCTask,
    G1SonicWBCTaskConfig,
    SonicControlState,
)
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses, MotionWristRetargeter
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.spec.actions import Action, ActionContext, ActionResult

_WIRE = ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]


class SonicPackingTask(G1SonicWBCTask):
    """Use the ordinary 29-motor SONIC control step and own the two Dex1 outputs."""

    def __init__(
        self,
        name: str,
        config: G1SonicWBCTaskConfig,
        connections: Mapping[str, ConnectionSource],
        priority: int,
    ) -> None:
        super().__init__(name, config, connections[config.source], priority)
        self.lock = self._control_lock
        self.grippers = [
            GripperTarget(name, connections[name]) for name in ("left_dex1", "right_dex1")
        ]
        self._calibration = Dex1Calibration()
        self.odom: Odometry | None = None
        self.kinematics = KeypointKinematics()
        self.ik = MotionWristRetargeter()
        self.packing: PackingActions | None = None
        self.execution: ProgramExecution | None = None
        self._trajectory: WorldTrajectory | FivePointTrajectory | None = None
        self._start_time = 0.0
        self.wire = self._default_29[_WIRE].copy()
        self.drive = np.zeros(3)

    @property
    def default_q(self) -> FloatArray:
        return self._default_29.astype(np.float64)

    def bind_packing(self, actions: PackingActions) -> None:
        self.packing = actions

    def claim(self) -> ResourceClaim:
        body = super().claim()
        return replace(body, joints=body.joints.union(g.joint for g in self.grippers))

    def on_odometry(self, msg: Odometry, t_now: float) -> None:
        with self.lock:
            self.odom = msg

    def _pose(self) -> KeypointPoses:
        if self.odom is None:
            raise ValueError("Waiting for the survey registration")
        return self.kinematics.world(
            self._cached_q_29.astype(np.float64),
            np.asarray(tuple(self.odom.position)),
            np.asarray(tuple(self.odom.orientation))[[3, 0, 1, 2]],
        )

    def _begin(self, program: PoseProgram) -> ProgramExecution:
        assert self.packing and self.odom
        self._trajectory = None
        self.ik.reset(np.clip(self._cached_q_29, self.ik.lower, self.ik.upper))
        self.execution = ProgramExecution(
            program,
            self.odom.frame_id,
            time.perf_counter(),
            self.packing.digest,
            maximum_duration=program.maximum_duration,
        )
        return self.execution

    def action_context(self) -> ActionContext:
        with self.lock:
            assert self.packing
            reason = self.fault_reason
            if self._control_state != SonicControlState.CONTROL or self._dry_run:
                reason = reason or "Activate SONIC before starting a task"
            elif self.odom is None:
                reason = "Waiting for survey registration"
            elif self._webxr is not None and self._webxr.mode != "planner":
                reason = "Return control to the planner"
            elif self.execution and self.execution.running and self.execution is self.packing.home:
                reason = "Returning arms home"
            elif (
                self._cmd.any() and time.perf_counter() - self._last_cmd_time <= self.config.timeout
            ):
                reason = "Release drive before starting an action"
            return self.packing.context(
                time.perf_counter(), reason, None if reason else self._pose()
            )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        with self.lock:
            assert self.packing
            self.action_context().resolve(action, revision)
            program = self.packing.prepare(action, time.perf_counter(), self._pose())
            self.packing.execution = self._begin(program)
            result = self.packing.current
            assert result
            return result

    def cancel_action(self, action_id: str) -> ActionResult:
        with self.lock:
            assert self.packing
            result = self.packing.current
            if not result or result.id != action_id:
                raise ValueError("Unknown packing action")
            if result.state == "running":
                self.stop_motion()
            result = self.packing.current
            assert result
            return result

    def arm_home_status(self) -> dict[str, Any]:
        with self.lock:
            run = self.packing.home if self.packing else None
            if not run or run is not self.execution:
                return {"state": "idle"}
            status: dict[str, Any] = {"id": run.execution_id, "phase": run.program.phase}
            if run.running:
                return {**status, "state": "moving", "detail": run.program.wait_reason}
            if run.state == "cancelled":
                return {**status, "state": "cancelled", "reason": run.reason}
            return {**status, "state": "reached"}

    def home_arms(self) -> dict[str, Any]:
        with self.lock:
            assert self.packing
            if self.packing.home and self.packing.home.running:
                return self.arm_home_status()
            actual = self._pose()
            self.stop_motion()
            program = self.packing.prepare_home(
                time.perf_counter(),
                actual,
                actual,
                self.kinematics.local(self.default_q),
                0.25,
                1.0,
            )
            self.packing.start_home(self._begin(program))
            return self.arm_home_status()

    def cancel_arm_home(self, execution_id: str | None = None) -> dict[str, Any]:
        with self.lock:
            run = self.packing.home if self.packing else None
            if run and run.running and (execution_id is None or execution_id == run.execution_id):
                self.stop_motion()
            return self.arm_home_status()

    def _release_motion(self, reason: str) -> None:
        if self.execution:
            self.execution.cancel(reason, time.perf_counter())
        self._trajectory = None
        self.drive.fill(0)
        if self._pipeline is not None:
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

    def _hand(self, side: int, msg: Float32) -> None:
        with self.lock:
            value = float(msg.data)
            self._calibration.opening_position(value)
            hand = self.grippers[side]
            if hand.manual_opening != value:
                if self.execution and self.execution.running:
                    self.stop_motion()
                hand.manual_opening = hand.opening = value

    def on_left_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(0, message)

    def on_right_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(1, message)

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
            return [
                body,
                *(
                    g.command(self._calibration)
                    for g in self.grippers
                    if self.can_command_gripper(g.name)
                ),
            ]

    def _compute_policy(self, t_now: float, imu: dict[str, float]) -> list[float] | None:
        if self._control_state == SonicControlState.CONTROL and self.packing and self.execution:
            if self._webxr and self._webxr.mode != "planner":
                self._release_motion("Operator selected WebXR")
            if self.execution.running:
                self._advance(t_now)
        return super()._compute_policy(t_now, imu)

    def _advance(self, now: float) -> None:
        assert self.packing and self.execution
        actual = self._pose()
        update = self.execution.advance(now, actual)
        if self.execution.state == "cancelled":
            super().set_velocity_command(0, 0, 0, now)
            return
        if update is not None:
            start = actual
            if self._trajectory is not None:
                current = self._trajectory.window(now - self._start_time, [0])
                start = KeypointPoses(current.positions[0], current.orientations[0])
            self._trajectory = (
                update.trajectory(start)
                if update.walk
                else WorldTrajectory(
                    start, update.target.positions, update.target.orientations, update.duration
                )
            )
            self._start_time = now
        for hand, opening in zip(self.grippers, self.execution.program.openings, strict=True):
            hand.opening = opening
        if self._trajectory is None:
            return
        reference = self._trajectory.window(now - self._start_time, [0])
        self.packing.tracking = (reference, actual)
        position = actual.positions[0]
        inv = Rotation.from_quat(actual.orientations[0], scalar_first=True).inv()
        points = reference.positions[0]
        turns = Rotation.from_quat(reference.orientations[0], scalar_first=True)
        wrists = inv.apply(points[4:6] - position)
        wrist_quat = (inv * turns[4:6]).as_quat(scalar_first=True)
        solved = self.ik.solve(self.default_q, wrists, wrist_quat)
        self.wire = solved[_WIRE].astype(np.float32)
        self._policy.set_upper_body_wire17(self.wire, None)
        self.drive.fill(0)
        if self.execution.program.phase in ("align", "carry"):
            # PickupSteps names the final stance at the torso. It does
            # not translate the pelvis slot during unloaded alignment.
            centre = 1 if self.execution.program.phase == "align" else 0
            error = inv.apply(points[centre] - position)
            angle = (inv * turns[centre]).as_euler("xyz")[2]
            self.drive[:2] = np.clip(2 * error[:2], -0.45, 0.45)
            self.drive[2] = np.clip(2 * angle, -1.0, 1.0)
        super().set_velocity_command(self.drive[0], self.drive[1], self.drive[2], now)


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> SonicPackingTask:
    config = G1SonicWBCTaskConfig.model_validate({**cfg.params, "joint_names": cfg.joint_names})
    return SonicPackingTask(cfg.name, config, connections, cfg.priority)
