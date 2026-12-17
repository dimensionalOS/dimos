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

"""Anchor 1 owns a G1 body only through the DimOS motor coordinator."""

from __future__ import annotations

from collections.abc import Mapping
from contextlib import ExitStack
from pathlib import Path
import threading
from typing import Any

import numpy as np

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.control.tasks.g1_anchor_task.native import AnchorPolicy, MotionBricks, SparseMotion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command


class AnchorTask(BaseControlTask):
    """50 Hz local reference tracking using the measured G1 encoders and pelvis IMU."""

    control_rate_hz = 50.0

    def __init__(
        self,
        name: str,
        priority: int,
        connection: ConnectionSource,
        policy: AnchorPolicy,
        planner: MotionBricks,
        timeout: float,
    ) -> None:
        self._name = name
        self.priority = priority
        self.connection = connection
        self.policy = policy
        self.planner = planner
        self.timeout = timeout
        self._twist = (0.0, 0.0, 0.0)
        self._last_command = 0.0
        self._planning = ExitStack()
        self._resources = ExitStack()
        self._lock = threading.RLock()
        self._running = False
        self._armed = False
        self._enabled = False
        self._reset = True
        self.fault_reason: str | None = None
        self.last_control_state: CoordinatorState | None = None
        self.motion: SparseMotion | None = None
        self.ticks = 0
        self.bounds = []
        for field in (Interface.POSITION, Interface.VELOCITY, Interface.EFFORT):
            span = [connection.command_limit(joint, field) for joint in G1_JOINT_NAMES]
            self.bounds.append(np.array([[b.lo, b.hi] for b in span]))

    def start(self) -> bool:
        with self._lock:
            with ExitStack() as stack:
                stack.enter_context(self.policy)
                self.policy.initialize()
                self._resources = stack.pop_all()
            self._running = True
            return True

    def stop(self) -> None:
        with self._lock:
            self.disarm()
            self._running = False
            self._resources.close()

    def is_active(self) -> bool:
        return self._running

    def claim(self) -> ResourceClaim:
        return ResourceClaim(
            joints=frozenset(G1_JOINT_NAMES),
            priority=self.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def arm(self) -> bool:
        with self._lock:
            self._armed = self._running and self.fault_reason is None
            return self._armed

    def activate(self) -> bool:
        with self._lock:
            self._enabled = self._armed
            return self._enabled

    def can_command(self) -> bool:
        return self._enabled and self.fault_reason is None

    def on_twist_command(self, msg: Twist, t_now: float) -> None:
        with self._lock:
            if self.can_command():
                self._twist = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
                self._last_command = t_now

    def stop_motion(self) -> None:
        with self._lock:
            self._twist = (0.0, 0.0, 0.0)

    def set_estop(self, estopped: bool) -> None:
        if estopped:
            self.disarm()

    def disarm(self) -> bool:
        with self._lock:
            self._armed = self._enabled = False
            self._reset = True
            self.stop_motion()
            self.motion = None
            self._planning.close()
            return True

    def latch_fault(self, reason: str) -> None:
        with self._lock:
            self.disarm()
            self.fault_reason = reason

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        self.latch_fault(f"Preempted by {by_task}")

    def reset_runtime_state(self, reactivate: bool | None = None) -> bool:
        with self._lock:
            self.disarm()
            self.fault_reason = None
            self.ticks = 0
            return True

    def status(self) -> dict[str, Any]:
        return {
            "policy": "anchor_1_release_v0",
            "control_state": "control"
            if self.can_command()
            else "armed"
            if self._armed
            else "stopped",
            "reference": "motionbricks" if self.motion is not None else "standing",
            "twist": self._twist,
            "replans": self.planner.replans,
            "ticks": self.ticks,
            "fault_reason": self.fault_reason,
        }

    def _plan(self, quat: list[float], joints: list[float]) -> SparseMotion:
        if self.motion is None:
            self._planning.enter_context(self.planner)
            self.planner.initialize(quat, joints)
        return self.planner.step(self._twist)

    def _reference(self, quat: list[float], joints: list[float]) -> SparseMotion | None:
        # Keep planning through release until the swinging foot lands.
        if self.motion is not None or any(self._twist):
            return self._plan(quat, joints)
        return None

    def compute(
        self, state: CoordinatorState
    ) -> JointCommandOutput | list[JointCommandOutput] | None:
        with self._lock:
            if not self.can_command() or not self.connection.ready_for_control():
                return None
            imu = state.sensors.readings["g1/imu"]
            joints = [state.joints.joint_positions[j] for j in G1_JOINT_NAMES]
            quat = [imu[k] for k in ("qw", "qx", "qy", "qz")]
            if state.t_now - self._last_command > self.timeout:
                self.stop_motion()
            self.motion = self._reference(quat, joints)
            goal = self.policy.step(
                joints,
                [state.joints.joint_velocities[j] for j in G1_JOINT_NAMES],
                quat,
                [imu[k] for k in ("gx", "gy", "gz")],
                self.motion,
                reset=self._reset,
            )
            self._reset = False
            self.last_control_state = state
            self.ticks += 1
            zero = np.zeros(len(goal))
            q, dq, tau = bounded_pd_command(
                np.array(goal),
                zero,
                np.array(self.policy.kp),
                np.array(self.policy.kd),
                zero,
                self.bounds[0],
                self.bounds[1],
                self.bounds[2],
            )
            return JointCommandOutput(
                joint_names=list(G1_JOINT_NAMES),
                positions=q.tolist(),
                velocities=dq.tolist(),
                efforts=tau.tolist(),
                stiffness=self.policy.kp,
                damping=self.policy.kd,
                mode=ControlMode.MOTOR_COMMAND,
            )


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> AnchorTask:
    if not cfg.params["simulation"]:
        raise ValueError("Anchor is currently a simulation-only integration")
    if tuple(cfg.joint_names) != tuple(G1_JOINT_NAMES):
        raise ValueError("Anchor requires the full G1 body in hardware joint order")
    runtime = Path(cfg.params["runtime"])
    return AnchorTask(
        cfg.name,
        cfg.priority,
        connections["g1"],
        AnchorPolicy(runtime),
        MotionBricks(runtime),
        float(cfg.params.get("timeout", 1.0)),
    )
