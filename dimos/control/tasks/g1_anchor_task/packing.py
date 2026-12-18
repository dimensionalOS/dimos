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

"""Track the measured G1 packing routine through Anchor's five-point observation."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.connection_source import ConnectionSource
from dimos.control.coordinator import TaskConfig
from dimos.control.task import CoordinatorState, JointCommandOutput, ResourceClaim
from dimos.control.tasks.g1_anchor_task.native import AnchorPolicy, MotionBricks, SparseMotion
from dimos.control.tasks.g1_anchor_task.task import AnchorTask
from dimos.hardware.end_effectors.unitree.dex1.gripper_target import GripperTarget
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.gravity_support import GravitySupport
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses, MotorTargets
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_control import PackingControl


def wrist_window(
    motion: SparseMotion, positions: FloatArray, orientations: FloatArray, rotation: Rotation
) -> SparseMotion:
    """Replace only the wrist slots in the planner window.

    Anchor orders the points as pelvis, left and right wrists, left and
    right ankles. Its relocate encoder places the first pelvis at zero.
    The following four frames retain MotionBricks' displacement, including
    turns and support exchanges. A hold is relative to each planned pelvis.
    """
    xyz = motion.positions.copy()
    wxyz = motion.orientations.copy()
    xyz[:, 1:3] = xyz[:, :1] + rotation.apply(positions)
    wxyz[:, 1:3] = (rotation * Rotation.from_quat(orientations, scalar_first=True)).as_quat(
        scalar_first=True
    )
    return SparseMotion(xyz, wxyz)


class AnchorPackingTask(AnchorTask, PackingControl):
    """Use the native Anchor policy for all 29 body joints and DimOS for the Dex1 pair."""

    def __init__(self, cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> None:
        self.runtime = Path(cfg.params["runtime"])
        super().__init__(
            cfg.name,
            cfg.priority,
            connections["g1"],
            AnchorPolicy(self.runtime),
            MotionBricks(self.runtime),
            float(cfg.params.get("timeout", 1.0)),
        )
        PackingControl.__init__(self, self._lock)
        self._support: GravitySupport | None = None
        self.grippers = [
            GripperTarget(name, connections[name]) for name in ("left_dex1", "right_dex1")
        ]
        self._calibration = Dex1Calibration()

        self._origin_yaw = 0.0
        self._wrists: tuple[FloatArray, FloatArray] | None = None

    @property
    def _encoder_q(self) -> FloatArray:
        return self._cached_q_29

    @property
    def default_q(self) -> FloatArray:
        return np.array(self.policy.default_angles)

    def _claim_hands(self, body: ResourceClaim) -> ResourceClaim:
        return replace(body, joints=body.joints.union(g.joint for g in self.grippers))

    def _with_hands(self, body: JointCommandOutput) -> list[JointCommandOutput]:
        return [
            body,
            *(
                g.command(self._calibration)
                for g in self.grippers
                if self.can_command_gripper(g.name)
            ),
        ]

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

    def _opening(self, side: int, value: float) -> None:
        self.grippers[side].opening = value

    def bind_packing(self, actions: PackingActions) -> None:
        super().bind_packing(actions)
        self._support = GravitySupport() if actions.candidate.support == "gravity" else None

    def claim(self) -> ResourceClaim:
        return self._claim_hands(super().claim())

    def _blocking_reason(self) -> str | None:
        if not self.can_command():
            return self.fault_reason or "Activate Anchor before starting a task"
        if any(self._twist) and time.perf_counter() - self._last_command <= self.timeout:
            return "Release drive before starting an action"
        return None

    def can_command_gripper(self, source: str) -> bool:
        return self.can_command() and any(
            g.name == source and g.connection.ready_for_control() for g in self.grippers
        )

    def stop_motion(self) -> None:
        with self.lock:
            self._cancel_packing("Operator stopped motion")
            super().stop_motion()

    def disarm(self) -> bool:
        with self.lock:
            self._wrists = None
            return super().disarm()

    def on_twist_command(self, msg: Twist, t_now: float) -> None:
        with self.lock:
            if msg.linear.x or msg.linear.y or msg.angular.z:
                self._cancel_packing("Operator selected walk")
                self._wrists = None
            super().on_twist_command(msg, t_now)

    def _planner_heading(self, actual: KeypointPoses) -> float:
        return self._origin_yaw + self.planner.command_yaw

    def _grasp_origin(self) -> KeypointPoses:
        return self.kinematics.local(self._cached_q_29)

    def _track_wrists(
        self, wrists: FloatArray, wrist_quat: FloatArray, pitch: float, yaw: float | None = None
    ) -> None:
        # The release takes wrist poses directly. There is no torso or joint slot.
        self._wrists = wrists, wrist_quat

    def _reference(self, quat: list[float], joints: list[float]) -> SparseMotion | None:
        if self.motion is None and self.odom is not None:
            orientation = Rotation.from_quat(tuple(self.odom.orientation))
            self._origin_yaw = float(orientation.as_euler("xyz")[2])
        if self._wrists is None:
            return super()._reference(quat, joints)
        assert self.odom is not None
        rotation = Rotation.from_euler("z", -self._origin_yaw) * Rotation.from_quat(
            tuple(self.odom.orientation)
        )
        return wrist_window(self._plan(quat, joints), *self._wrists, rotation)

    def compute(self, state: CoordinatorState) -> list[JointCommandOutput] | None:
        with self.lock:
            if not self.can_command() or not self.connection.ready_for_control():
                return None
            self._cached_q_29 = np.array([state.joints.joint_positions[j] for j in G1_JOINT_NAMES])
            if self.execution and self.execution.running:
                self._advance_program(state.t_now)
                self._twist = (float(self.drive[0]), float(self.drive[1]), float(self.drive[2]))
                self._last_command = state.t_now
            body = super().compute(state)
            if body is None:
                return None
            assert isinstance(body, JointCommandOutput)
            if self.packing and self._support and self.execution and self.execution.running:
                imu = state.sensors.readings["g1/imu"]
                output = self._support.command(
                    MotorTargets(
                        np.asarray(body.positions),
                        np.asarray(body.velocities),
                        np.asarray(body.efforts),
                        np.asarray(self.policy.kp),
                        np.asarray(self.policy.kd),
                    ),
                    self._cached_q_29,
                    np.array([state.joints.joint_velocities[j] for j in G1_JOINT_NAMES]),
                    np.array([imu[k] for k in ("qw", "qx", "qy", "qz")]),
                    self.bounds[0],
                    self.bounds[2],
                )
                body.positions = output.q.tolist()
                body.efforts = output.tau.tolist()
            return self._with_hands(body)


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> AnchorPackingTask:
    if not cfg.params["simulation"]:
        raise ValueError("Anchor is currently a simulation-only integration")
    if tuple(cfg.joint_names) != tuple(G1_JOINT_NAMES):
        raise ValueError("Anchor requires the full G1 body in hardware joint order")
    return AnchorPackingTask(cfg, connections)
