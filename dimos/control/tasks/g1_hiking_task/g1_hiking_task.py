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

"""One Hiking motor owner for a measured G1 or its Sim2 counterpart."""

from collections.abc import Mapping
from pathlib import Path
import threading
import time
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.hiking import HikingPolicy, model_directory
from dimos.control.hiking.policy import CONTROL_RATE, FloatArray
from dimos.control.hiking.torso import torso_imu
from dimos.control.holosoma.root_pose import CaptureClock
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.service.spec import BaseConfig
from dimos.robot.unitree.g1.commissioning import StandPreview
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import (
    JOINT_VELOCITY_LIMIT,
    G1ControlError,
    check_joint_velocities,
)
from dimos.robot.unitree.g1.hiking_depth import hiking_depth
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command, posture_ramp
from dimos.teleop.webxr.controller_types import Buttons

_DEPTH_TIMEOUT = 0.1
_COMMAND_TIMEOUT = 0.15
# Leave room inside the independent 0.45 rad arrival check for motion in transit.
_TARGET_RADIUS = 0.20


class HikingConfig(BaseConfig):
    simulation: bool
    commissioning: Literal["shadow", "operator"] | None = None
    model_directory: Path = Field(default_factory=model_directory)


class _HikingPreview(StandPreview):
    """Hiking has no surveyed root. Screen the measured body and camera instead."""

    def blocked(self, now: float) -> str | None:
        if reason := super().blocked(now):
            return reason
        if self.last_tick is None or not 0 <= now - self.last_tick <= 0.04:
            return "No recent inference preview"
        if self.samples < 50:
            return "Waiting for 50 consecutive valid standing predictions"
        return self.root_problem(now)


class G1HikingTask(BaseControlTask):
    def __init__(
        self, name: str, config: HikingConfig, connection: ConnectionSource, priority: int = 50
    ) -> None:
        if config.simulation == (config.commissioning is not None):
            raise ValueError("Select shadow or operator commissioning only on hardware")
        self._name = name
        self.config = config
        self.connection = connection
        self.priority = priority
        self.lock = threading.RLock()
        self.policy = HikingPolicy.from_directory(config.model_directory)
        bounds = [connection.position_limit(name) for name in G1_JOINT_NAMES]
        self.bounds = np.array([(b.lo, b.hi) for b in bounds], dtype=np.float64)
        if not np.isfinite(self.bounds).all():
            raise ValueError("Hiking requires bounded G1 joints")
        efforts = [connection.command_limit(n, Interface.EFFORT) for n in G1_JOINT_NAMES]
        limits = np.array([(b.lo, b.hi) for b in efforts], dtype=np.float64)
        self.effort = np.minimum(self.policy.effort, np.minimum(-limits[:, 0], limits[:, 1]))
        if not np.isfinite(self.effort).all() or np.any(self.effort <= 0):
            raise ValueError("Hiking requires bounded bidirectional effort")
        self.effort_fraction = 0.0
        self.max_feedforward = 0.0
        self.active = False
        self.dry_run = not config.simulation
        self.phase = "stopped"
        self.mode: Literal["walk", "hold"] = "walk"
        self.fault_reason: str | None = None
        self.reason: str | None = None
        self.clock = CaptureClock()
        self.depth: NDArray[np.float32] | None = None
        self.depth_stamp = self.depth_at = -float("inf")
        self.command = np.zeros(3)
        self.command_at = -float("inf")
        self.require_neutral = False
        self.r3 = False
        self.last_control_state: CoordinatorState | None = None
        self.inference_ms = 0.0
        self.max_target_error = 0.0
        self.limited_joints = 0
        self.q: FloatArray | None = None
        self.ramp_at: float | None = None
        self.ramp_start = self.policy.default_q
        self.ramp_seconds = 3.0
        self.preview = (
            _HikingPreview(
                config.commissioning,
                connection.ready_for_control,
                self._depth_problem,
                self.effort,
                self.bounds,
            )
            if config.commissioning
            else None
        )

    @property
    def control_rate_hz(self) -> float:
        return CONTROL_RATE

    def start(self) -> bool:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError(self.fault_reason)
            if self.active:
                return False
            self.active = True
            self.phase = "control" if self.config.simulation else "unarmed"
            self.policy.reset()
            return True

    def stop(self) -> None:
        with self.lock:
            self.active = False
            self.disarm()
            self.phase = "stopped"

    def is_active(self) -> bool:
        return self.active

    def claim(self) -> ResourceClaim:
        return ResourceClaim(
            joints=frozenset(G1_JOINT_NAMES),
            priority=self.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def can_command(self) -> bool:
        return (
            self.active
            and not self.dry_run
            and not self.fault_reason
            and self.last_control_state is not None
            and self.phase in ("control", "initializing")
        )

    def previewing_drive(self) -> bool:
        return self.active and self.dry_run and self.phase == "preview" and not self.fault_reason

    def latch_fault(self, reason: str) -> None:
        with self.lock:
            self.fault_reason = self.fault_reason or reason
            self.phase = "fault"
            self.stop_motion()
            if self.preview:
                self.preview.reset(self.fault_reason)

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        self.latch_fault(f"Whole-body control preempted by {by_task}")

    def set_estop(self, estopped: bool) -> None:
        if estopped:
            self.latch_fault("Operator stop. Restart the stack")
        elif self.fault_reason:
            raise G1ControlError(self.fault_reason)

    def arm(self) -> bool:
        with self.lock:
            if not self.active or self.fault_reason or self.q is None:
                return False
            if self.preview:
                if not self.dry_run or self.phase != "unarmed":
                    return False
                self.preview.reset()
                self.phase = "preview"
            else:
                self.phase = "control"
                self.dry_run = False
            self.stop_motion()
            self.reason = None
            self.policy.reset()
            return True

    def activate(self, ramp_seconds: float | None = None) -> bool:
        with self.lock:
            if not self.preview:
                return self.arm()
            duration = 3.0 if ramp_seconds is None else ramp_seconds
            if not np.isfinite(duration) or duration < 3.0:
                raise ValueError("Activation requires at least a three-second ramp")
            self.reason = self.preview.blocked(time.perf_counter())
            if self.reason:
                return False
            if (
                not self.preview.verified
                or not self.previewing_drive()
                or self.q is None
                or not self.connection.ready_for_control()
            ):
                self.reason = "Activate through the coordinator after a fresh stationary preview"
                return False
            self.stop_motion()
            self.phase = "initializing"
            self.dry_run = False
            self.last_control_state = None
            self.ramp_seconds = duration
            self.ramp_at = None
            self.policy.reset()
            return True

    def disarm(self) -> bool:
        with self.lock:
            self.stop_motion()
            if self.preview:
                self.preview.reset("Arm to preview")
                if not self.dry_run:
                    self.latch_fault("Live hardware disarmed. Restart the stack")
            self.dry_run = True
            if not self.fault_reason:
                self.phase = "unarmed"
            return True

    def set_dry_run(self, enabled: bool) -> None:
        if enabled:
            self.disarm()
        elif self.preview:
            raise G1ControlError("Use operator Activate after a stationary preview")
        else:
            self.arm()

    def stop_motion(self) -> None:
        with self.lock:
            self.command[:] = 0
            self.command_at = -float("inf")

    def set_mode(self, mode: Literal["hold", "walk"]) -> bool:
        with self.lock:
            if self.fault_reason or mode not in ("hold", "walk") or self.phase != "control":
                return False
            self.mode = mode
            self.stop_motion()
            self.reason = None
            return True

    def on_teleop_buttons(self, buttons: Buttons, t_now: float) -> None:
        with self.lock:
            if buttons.all_face_buttons:
                self.set_estop(True)
            elif buttons.right_thumbstick and not self.r3:
                self.set_mode("hold" if self.mode == "walk" else "walk")
            self.r3 = buttons.right_thumbstick

    def on_joint_capture(self, msg: JointState, t_now: float) -> None:
        with self.lock:
            self.clock.observe(msg.ts, t_now)

    def on_depth(self, image: Image, t_now: float) -> None:
        with self.lock:
            age = self.clock.age(image.ts, t_now)
            if not np.isfinite(image.ts) or age is None or age < -0.02:
                # A bad future timestamp must never displace the watermark.
                self.depth = None
                return
            if image.ts <= self.depth_stamp:
                return
            try:
                self.depth = hiking_depth(image)
            except ValueError as error:
                self.depth = None
                self.reason = str(error)
                return
            self.depth_stamp, self.depth_at = image.ts, t_now

    def _depth_problem(self, now: float) -> str | None:
        age = self.clock.age(self.depth_stamp, now)
        if self.depth is None or age is None:
            return "Waiting for depth and encoder captures"
        if not -0.02 <= age <= _DEPTH_TIMEOUT or not 0 <= now - self.depth_at <= _DEPTH_TIMEOUT:
            return "Depth is stale or outside the encoder clock"
        return None

    def on_twist_command(self, command: Twist, t_now: float) -> None:
        with self.lock:
            vx, vy, vz = command.linear
            roll, pitch, yaw = command.angular
            self.stop_motion()
            if not any((vx, vy, vz, roll, pitch, yaw)):
                self.require_neutral = False
                self.reason = None
                return
            if self.preview and self.dry_run:
                # Invalidate even a short stick pulse during the ownership RPC.
                self.require_neutral = True
                self.preview.reset("Release drive before activating")
                return
            if (
                not np.isfinite([vx, vy, vz, roll, pitch, yaw]).all()
                or vx < 0
                or any((vy, vz, roll, pitch))
            ):
                self.reason = "Hiking accepts forward and yaw commands only"
                return
            if self.phase != "control" or self.mode != "walk" or self.dry_run:
                self.reason = "Drive requires active walk mode"
                self.require_neutral = True
                return
            if problem := self._depth_problem(t_now):
                self.reason = problem
                self.require_neutral = True
                return
            if self.require_neutral:
                self.reason = "Release drive before moving again"
                return
            self.command[:] = min(vx, 0.5), 0.0, np.clip(yaw, -0.5, 0.5)
            self.command_at = t_now
            self.reason = None

    def _stationary_preview(
        self,
        now: float,
        q: FloatArray,
        dq: FloatArray,
        gyro: FloatArray,
        gravity: FloatArray,
        target: FloatArray,
    ) -> None:
        preview = self.preview
        assert preview is not None
        fraction = float(
            np.max(np.abs(self.policy.kp * (target - q) - self.policy.kd * dq) / self.effort)
        )
        if problem := self._depth_problem(now):
            preview.reset(problem)
        elif preview.last_tick is not None and not 0 < now - preview.last_tick <= 0.04:
            preview.reset("Missed control period")
        elif self.require_neutral:
            preview.reset("Release drive before activating")
        elif gravity[2] > -np.cos(0.18) or np.linalg.norm(gyro) > 0.25 or np.max(np.abs(dq)) > 0.5:
            preview.reset("Wait for a stationary upright robot")
        elif not preview.bounded(target - q, fraction) or self.inference_ms >= 20:
            preview.reset("Standing target or inference time outside commissioning limits")
        else:
            preview.last_tick = now
            preview.samples += 1
            preview.reason = None
            preview.max_target_error_rad = max(preview.max_target_error_rad, self.max_target_error)
            preview.max_effort_fraction = max(preview.max_effort_fraction, fraction)

    def _motor_targets(
        self, q: FloatArray, dq: FloatArray, target: FloatArray
    ) -> tuple[FloatArray, FloatArray]:
        # A clipped angle alone loses stance torque. Intersect the permitted
        # total effort at this measurement with the torques we can represent
        # using a bounded position, zero desired velocity and limited feedforward.
        # The latter can be tighter when a fast ankle brakes near a joint stop.
        kp, kd = self.policy.kp, self.policy.kd
        limit = 0.75 * self.effort
        lower = np.maximum(self.bounds[:, 0] + 1e-5, q - _TARGET_RADIUS)
        upper = np.minimum(self.bounds[:, 1] - 1e-5, q + _TARGET_RADIUS)
        # Keep rounding on the inside of the feedforward bounds.
        ff = limit - 1e-8
        minimum = np.maximum(-limit, kp * (lower - q) - kd * dq - ff)
        maximum = np.minimum(limit, kp * (upper - q) - kd * dq + ff)
        if np.any(minimum > maximum):
            raise G1ControlError("No feasible Hiking command within the effort bounds")
        demand = np.clip(kp * (target - q) - kd * dq, minimum, maximum)
        self.effort_fraction = float(np.max(np.abs(demand) / self.effort))
        safe_target = q + (demand + kd * dq) / kp
        zero = np.zeros(29)
        bounded, _, effort = bounded_pd_command(
            safe_target,
            zero,
            kp,
            kd,
            zero,
            np.column_stack((lower, upper)),
            np.zeros((29, 2)),
            np.column_stack((-limit, limit)),
        )
        self.max_feedforward = float(np.max(np.abs(effort)))
        self.limited_joints = int(np.count_nonzero(np.abs(bounded - target) > 1e-8))
        return bounded, effort

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        with self.lock:
            self.last_control_state = None
            if not self.active or self.fault_reason:
                return None
            try:
                if not self.connection.ready_for_control():
                    if self.q is not None:
                        raise G1ControlError("G1 feedback expired")
                    return None
                q = np.array([state.joints.joint_positions[n] for n in G1_JOINT_NAMES])
                dq = np.array([state.joints.joint_velocities[n] for n in G1_JOINT_NAMES])
                check_joint_velocities(dq.tolist(), JOINT_VELOCITY_LIMIT)
                imu = state.sensors.readings["g1/imu"]
                gyro, gravity = torso_imu(
                    [imu[k] for k in ("qw", "qx", "qy", "qz")],
                    [imu[k] for k in ("gx", "gy", "gz")],
                    q,
                    dq,
                )
                self.q = q
                if self.phase == "unarmed":
                    return None
                now = state.t_now
                if np.any(self.command):
                    if problem := self._depth_problem(now):
                        self.stop_motion()
                        self.require_neutral = True
                        self.reason = problem
                    elif not 0 <= now - self.command_at <= _COMMAND_TIMEOUT:
                        self.stop_motion()
                        self.reason = "Drive input expired"
                started = time.perf_counter()
                target = self.policy.step(q, dq, gyro, gravity, self.command, self.depth)
                self.inference_ms = (time.perf_counter() - started) * 1000
                if target.shape != (29,) or not np.isfinite(target).all():
                    raise G1ControlError("Invalid Hiking target")
                self.max_target_error = float(np.max(np.abs(target - q)))
                if self.phase == "preview":
                    self._stationary_preview(now, q, dq, gyro, gravity, target)
                if self.phase == "initializing":
                    if problem := self._depth_problem(now):
                        raise G1ControlError(f"Depth lost during activation. {problem}")
                    if self.ramp_at is None:
                        if np.max(np.abs(dq)) > 0.5 or gravity[2] > -np.cos(0.18):
                            raise G1ControlError("Body moved before first live target")
                        self.ramp_at, self.ramp_start = now, q.copy()
                    target, done = posture_ramp(
                        self.ramp_start, target, now - self.ramp_at, self.ramp_seconds
                    )
                    if done:
                        self.phase = "control"
                bounded, effort = self._motor_targets(q, dq, target)
                if not self.connection.ready_for_control():
                    raise G1ControlError("G1 feedback expired during inference")
                self.last_control_state = state
                return JointCommandOutput(
                    joint_names=list(G1_JOINT_NAMES),
                    positions=bounded.tolist(),
                    efforts=effort.tolist(),
                    stiffness=self.policy.kp.tolist(),
                    damping=self.policy.kd.tolist(),
                    mode=ControlMode.MOTOR_COMMAND,
                )
            except Exception as error:
                self.latch_fault(str(error))
                return None

    def status(self) -> dict[str, Any]:
        with self.lock:
            now = time.perf_counter()
            preview = self.preview
            blocked = preview.blocked(now) if preview and self.dry_run else None
            depth_problem = self._depth_problem(now)
            age = self.clock.age(self.depth_stamp, now) if self.depth is not None else None
            return {
                "control_state": self.phase,
                "armed": self.phase in ("control", "preview"),
                "arming": self.phase == "initializing",
                "dry_run": self.dry_run,
                "reference_mode": self.mode,
                "command": self.command.tolist(),
                "fault_reason": self.fault_reason,
                "reason": self.fault_reason or self.reason or blocked or depth_problem,
                "depth_ready": depth_problem is None,
                "depth_age_ms": age * 1000 if age is not None else None,
                "inference_ms": self.inference_ms,
                "limited_joints": self.limited_joints,
                "max_feedforward_nm": self.max_feedforward,
                "effort_fraction": self.effort_fraction,
                "max_target_error_rad": self.max_target_error,
                "commissioning": self.config.commissioning,
                "preview": {
                    "samples": preview.samples,
                    "activation_blocked": blocked,
                    "rejection": preview.reason,
                    "checking_ownership": preview.checking,
                    "max_target_error_rad": preview.max_target_error_rad,
                    "max_effort_fraction": preview.max_effort_fraction,
                }
                if preview
                else None,
            }


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> G1HikingTask:
    return G1HikingTask(cfg.name, HikingConfig(**cfg.params), connections["g1"], cfg.priority)
