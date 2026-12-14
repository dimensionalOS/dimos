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

"""Humanoid-GPT tracking and walking on the standard coordinator clock."""

from collections.abc import Mapping
from itertools import pairwise
from pathlib import Path
import threading
import time
from typing import Annotated, Any, Literal

import numpy as np
from pydantic import Field

from dimos.control.connection_source import ConnectionSource
from dimos.control.coordinator import TaskConfig
from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS, TRACK_KD, TRACK_KP, WALK_KD, WALK_KP
from dimos.control.humanoid_gpt.models import MODEL_DIR, TRACK_MODELS, WALK_MODEL
from dimos.control.humanoid_gpt.motion import prepare_clip
from dimos.control.humanoid_gpt.policy import Provider, Reference, Tracker, Walker, rotation
from dimos.control.humanoid_gpt.reference import BodyRetargeter, WristRetargeter
from dimos.control.humanoid_gpt.transition import WalkPostureTransition
from dimos.control.sonic.models import sonic_model_directory
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.core.introspection.module.info import ChoicesFrom
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.protocol.service.spec import BaseConfig
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_history import PublishedControlHistory
from dimos.robot.unitree.g1.control_safety import (
    JOINT_VELOCITY_LIMIT,
    G1ControlError,
    check_joint_velocities,
)
from dimos.robot.unitree.g1.motion_stream import LearnedMotionStream
from dimos.robot.unitree.g1.policy_handover import MAX_EVIDENCE_AGE
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.three_point import THREE_POINT_TIMEOUT, ThreePointReference
from dimos.utils.logging_config import setup_logger

logger = setup_logger()
Mode = Literal["hold", "walk", "three_point", "body", "clip"]


class HumanoidGPTConfig(BaseConfig):
    model_directory: Path = MODEL_DIR
    tracker: Literal["transformer", "mlp"] = "transformer"
    provider: Provider = "CPUExecutionProvider"
    simulation: bool = False
    source: str = "g1"
    learned_reference: bool = False
    reference_planner_path: Path = Field(
        default_factory=lambda: sonic_model_directory() / "planner_sonic.onnx"
    )
    tick_rate: float = Field(default=50.0, gt=0.0)
    auto_arm: bool = False
    auto_dry_run: bool = True
    default_ramp_seconds: float = Field(default=3.0, ge=0.0)
    timeout: float = Field(default=0.15, gt=0.0)


class G1HumanoidGPTTask(BaseControlTask):
    def __init__(
        self, name: str, config: HumanoidGPTConfig, connection: ConnectionSource, priority: int = 50
    ) -> None:
        if config.tick_rate != 50.0:
            raise ValueError("Released Humanoid-GPT policies require 50 Hz")
        self._name = name
        self.config = config
        self.connection = connection
        self.priority = priority
        self.lock = threading.RLock()
        self.active = False
        self.fault_reason: str | None = None
        self.phase = "stopped"
        self.mode: Mode = "hold"
        self.dry_run = config.auto_dry_run
        self.tracker: Tracker | None = None
        self.walker: Walker | None = None
        self.retargeter: WristRetargeter | None = None
        self.points = ThreePointReference()
        self.learned: LearnedMotionStream | None = None
        self.learned_active = False
        self.body_retargeter: BodyRetargeter | None = None
        self.body: BodyTrackingSnapshot | None = None
        self.body_at = -float("inf")
        self.reference_qpos = DEFAULT_QPOS.copy()
        self.previous_reference: Reference | None = None
        self.current_q = DEFAULT_QPOS[7:].copy()
        self.current_quat = DEFAULT_QPOS[3:7].copy()
        self.state_seen = False
        self.hold_q = self.current_q.copy()
        self.ramp_start = self.current_q.copy()
        self.ramp_at: float | None = None
        self.ramp_seconds = config.default_ramp_seconds
        self.command = np.zeros(3, dtype=np.float32)
        self.command_at = -float("inf")
        self.buttons_at = -float("inf")
        self.last_buttons = 0
        self.reason: str | None = None
        self.tracking_paused = False
        self.clip: np.ndarray | None = None
        self.clip_step = 0
        self.clip_name: str | None = None
        self.last_inference_ms = 0.0
        self.last_inference_cpu_ms = 0.0
        self.fault_diagnostics: dict[str, Any] | None = None
        self.last_targets: list[float] | None = None
        self.last_control_state: CoordinatorState | None = None
        self.prepared_handover_at: float | None = None
        self._handover_reference: Reference | None = None
        self._handover_output: JointCommandOutput | None = None
        self._handover_state: CoordinatorState | None = None
        self.walk_transition: WalkPostureTransition | None = None
        bounds = [connection.position_limit(name) for name in G1_JOINT_NAMES]
        self.lower = np.array([b.lo if b.lo is not None else -np.inf for b in bounds])
        self.upper = np.array([b.hi if b.hi is not None else np.inf for b in bounds])

    @property
    def control_rate_hz(self) -> float:
        return self.config.tick_rate

    def start(self) -> bool:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError("Emergency stop is latched; restart the stack")
            if self.active:
                return False
            if not self.config.simulation and self.config.provider == "CPUExecutionProvider":
                raise ValueError(
                    "Hardware Humanoid-GPT requires an explicitly selected GPU provider"
                )
            self.tracker = Tracker(
                self.config.model_directory / TRACK_MODELS[self.config.tracker],
                self.config.provider,
            )
            self.walker = Walker(self.config.model_directory / WALK_MODEL, self.config.provider)
            self.retargeter = WristRetargeter()
            self.body_retargeter = BodyRetargeter()
            if self.config.learned_reference:
                if not self.config.simulation:
                    raise G1ControlError(
                        "Learned reference generation is currently simulation-only"
                    )
                self.learned = LearnedMotionStream(
                    self.config.reference_planner_path, cpu_simulation=True
                )
            self.phase = "initializing" if self.config.auto_arm else "unarmed"
            self.active = True
            return True

    def stop(self) -> None:
        with self.lock:
            if self.active:
                self.latch_fault("Whole-body task stopped")
            self.active = False
            self.tracker = None
            self.walker = None
            self.retargeter = None
            if self.learned is not None:
                self.learned.close()
                self.learned = None
            self.learned_active = False

    def is_active(self) -> bool:
        with self.lock:
            return self.active

    def claim(self) -> ResourceClaim:
        return ResourceClaim(
            joints=frozenset(G1_JOINT_NAMES),
            priority=self.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def can_command(self) -> bool:
        with self.lock:
            return self.active and self.state_seen and self.fault_reason is None

    def latch_fault(self, reason: str) -> None:
        with self.lock:
            self._discard_prepared_handover()
            self.fault_reason = self.fault_reason or reason
            self.phase = "fault"
            self.command[:] = 0

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        self.latch_fault(f"Whole-body control preempted by {by_task}")

    def set_estop(self, estopped: bool) -> None:
        with self.lock:
            if estopped:
                self.latch_fault("Operator stop; restart stack")
            elif self.fault_reason:
                raise G1ControlError("Emergency stop is latched; restart the stack")

    def activate(self, ramp_seconds: float | None = None) -> bool:
        with self.lock:
            if not self.active or self.fault_reason or not self.connection.ready_for_control():
                return False
            self.dry_run = False
            return self.arm(ramp_seconds)

    def arm(self, ramp_seconds: float | None = None) -> bool:
        with self.lock:
            if self.fault_reason or not self.state_seen:
                return False
            duration = self.config.default_ramp_seconds if ramp_seconds is None else ramp_seconds
            if not np.isfinite(duration) or duration < 0:
                raise ValueError("Ramp duration must be finite and nonnegative")
            # Normal operator activation follows its ordinary startup path;
            # a prepared transfer must never leak history into that path.
            self._discard_prepared_handover()
            self.learned_active = False
            if self.learned is not None:
                self.learned.invalidate()
            self.ramp_seconds = duration
            self.ramp_at = None
            self.mode = "hold"
            self.command[:] = 0
            self.command_at = -float("inf")
            self.phase = "initializing"
            return True

    def set_dry_run(self, enabled: bool) -> None:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError(self.fault_reason)
            self._discard_prepared_handover()
            self.dry_run = enabled
            self.hold_q = self.current_q.copy()
            self.command[:] = 0
            self.command_at = -float("inf")

    def disarm(self) -> bool:
        with self.lock:
            if self.fault_reason:
                return False
            self._discard_prepared_handover()
            self.mode = "hold"
            self.phase = "unarmed"
            self.hold_q = self.current_q.copy()
            self.command[:] = 0
            return True

    def prepare_stationary_handover(
        self, history: PublishedControlHistory, reference_qpos: list[float], t_now: float
    ) -> int:
        """Prime an unarmed candidate from published feedback without activating it.

        The coordinator must supply and qualify a stationary incoming reference
        in HGPT's local XY convention, and separately qualify root motion/contact
        and the actual transfer command. This is preparation only: no ownership,
        phase, dry-run, lease or stop state changes, and no motor output occurs.
        It is deliberately absent from the operator command card until runtime
        transfer is implemented. Normal arm/disarm cancels this preparation.
        """
        with self.lock:
            if not self.active or self.phase != "unarmed" or not self.dry_run or self.fault_reason:
                raise G1ControlError("Prepare only an unarmed dry-run candidate without a fault")
            if self.tracker is None:
                raise G1ControlError("Load the candidate before preparing history")
            self._discard_prepared_handover()
            reference = Reference.from_qpos(np.asarray(reference_qpos))
            if np.any(reference.qpos[:2] != 0):
                raise ValueError("HGPT task handover requires an explicitly local XY reference")
            if np.any(reference.qpos[7:] < self.lower) or np.any(reference.qpos[7:] > self.upper):
                raise ValueError("Incoming reference exceeds declared joint limits")
            frames = history.recent(self.tracker.history_len + 1, t_now)
            observations = []
            for previous, frame in pairwise(frames):
                observations.append(
                    self.tracker.observation(
                        np.asarray(frame.q, dtype=np.float32),
                        np.asarray(frame.dq, dtype=np.float32),
                        np.asarray(frame.quaternion),
                        np.asarray(frame.gyro, dtype=np.float32),
                        reference,
                        reference,
                        previous_target=np.asarray(previous.target),
                    )
                )
            self.tracker.prime_history(np.stack(observations), np.asarray(frames[-1].target))
            self._handover_reference = reference
            self.prepared_handover_at = t_now
            return self.tracker.history_len

    def preview_stationary_handover(self, state: CoordinatorState) -> JointCommandOutput:
        """Infer once from prepared history, without activation or publication.

        The coordinator either commits this exact output or discards preparation;
        it must not compute the first destination frame a second time.
        """
        with self.lock:
            if (
                self.prepared_handover_at is None
                or self._handover_reference is None
                or self.tracker is None
                or self._handover_output is not None
                or self.phase != "unarmed"
                or not self.dry_run
                or self.fault_reason
                or not self.connection.ready_for_control()
                or not 0 <= state.t_now - self.prepared_handover_at <= MAX_EVIDENCE_AGE
            ):
                raise G1ControlError("Candidate preparation is missing, consumed, stale or faulted")
            q = np.array([state.joints.joint_positions[n] for n in G1_JOINT_NAMES], np.float32)
            dq = np.array([state.joints.joint_velocities[n] for n in G1_JOINT_NAMES], np.float32)
            imu = state.sensors.readings[f"{self.config.source}/imu"]
            quat = np.array([imu[k] for k in ("qw", "qx", "qy", "qz")])
            gyro = np.array([imu[k] for k in ("gx", "gy", "gz")], np.float32)
            reference = self._handover_reference
            started = time.perf_counter()
            target = self.tracker.step(q, dq, quat, gyro, reference, reference)
            self.last_inference_ms = (time.perf_counter() - started) * 1000
            # A transfer cannot hide an out-of-range action by clamping it.
            if (
                not np.isfinite(target).all()
                or np.any(target < self.lower)
                or np.any(target > self.upper)
            ):
                raise G1ControlError("Candidate target is nonfinite or outside joint limits")
            output = JointCommandOutput(
                joint_names=list(G1_JOINT_NAMES),
                positions=target.tolist(),
                stiffness=TRACK_KP.tolist(),
                damping=TRACK_KD.tolist(),
                mode=ControlMode.MOTOR_COMMAND,
            )
            self._handover_output = output
            self._handover_state = state
            return output

    def accept_stationary_handover(self) -> None:
        """Adopt the exact preview after its successful motor publication."""
        with self.lock:
            reference, output, state = (
                self._handover_reference,
                self._handover_output,
                self._handover_state,
            )
            if reference is None or output is None or state is None or self.fault_reason:
                raise G1ControlError("No valid candidate command to adopt")
            self.reference_qpos = reference.qpos.copy()
            self.previous_reference = reference
            self.current_q = np.array([state.joints.joint_positions[n] for n in G1_JOINT_NAMES])
            imu = state.sensors.readings[f"{self.config.source}/imu"]
            self.current_quat = np.array([imu[k] for k in ("qw", "qx", "qy", "qz")])
            self.hold_q = self.current_q.copy()
            assert output.positions is not None
            self.last_targets = list(output.positions)
            self.last_control_state = state
            self.state_seen = True
            self.mode = "hold"
            self.phase = "control"
            self.dry_run = False
            self.command[:] = 0
            self.command_at = -float("inf")
            self.reason = "Stationary handover; holding the accepted reference"
            # Keep primed history and its one preview step. Normal arm resets it.
            self.prepared_handover_at = None
            self._handover_reference = None
            self._handover_output = None
            self._handover_state = None

    def cancel_stationary_handover(self) -> None:
        """Discard an uncommitted preview without clearing any candidate fault."""
        with self.lock:
            self._discard_prepared_handover()

    def _discard_prepared_handover(self) -> None:
        if self.prepared_handover_at is not None and self.tracker is not None:
            self.tracker.reset()
        self.prepared_handover_at = None
        self._handover_reference = None
        self._handover_output = None
        self._handover_state = None

    def stop_motion(self) -> None:
        """Stop operator reference movement while retaining policy balance."""
        with self.lock:
            if self.learned_active:
                self.mode = "hold"
                self.command[:] = 0
                self.command_at = -float("inf")
                self.reason = "Stopping learned locomotion while retaining wrist targets"
                return
            if self.mode == "walk":
                self.set_mode("hold")
            else:
                self.mode = "hold"
            self.command[:] = 0
            self.clip = None
            self.clip_name = None
            self.reason = "Holding the last reference; use emergency stop for damping"

    def set_mode(self, mode: Literal["hold", "walk", "three_point", "body"]) -> bool:
        with self.lock:
            if self.phase != "control" or self.fault_reason or self.retargeter is None:
                return False
            now = time.perf_counter()
            if mode == "three_point":
                if now - self.buttons_at > THREE_POINT_TIMEOUT:
                    self.reason = "Need fresh controller buttons"
                    return False
                points = self.retargeter.calibrate(self.current_q)
                try:
                    self.points.calibrate(points, now)
                except ValueError as error:
                    self.reason = str(error)
                    return False
            if mode == "body":
                if (
                    self.body is None
                    or now - self.body_at > self.config.timeout
                    or self.body_retargeter is None
                ):
                    self.reason = "Need fresh full-body tracking"
                    return False
                root = self.reference_qpos.copy()
                root[7:] = self.current_q
                root[3:7] = self.current_quat
                try:
                    self.body_retargeter.calibrate(self.body, root)
                except ValueError as error:
                    self.reason = str(error)
                    return False
            if (
                self.learned is not None
                and mode in ("hold", "walk", "three_point")
                and (mode != "hold" or self.learned_active)
            ):
                if not self.learned_active:
                    initial = self.reference_qpos.copy()
                    initial[7:], initial[3:7] = self.current_q, self.current_quat
                    initial[:2] = 0
                    self.learned.reset(initial)
                    self.previous_reference = None
                if mode == "three_point":
                    self.learned.set_wrists(*self.points.targets())
                self.learned_active = True
                self.mode = mode
                self.command[:] = 0
                self.command_at = -float("inf")
                self.clip = self.clip_name = None
                self.walk_transition = None
                self.tracking_paused = False
                self.reason = None
                return True
            self.learned_active = False
            if self.learned is not None:
                self.learned.invalidate()
            if mode == "walk" and self.mode != "walk":
                self.walk_transition = WalkPostureTransition(
                    np.asarray(self.last_targets)
                    if self.last_targets is not None
                    else self.current_q
                )
            elif mode != "walk":
                self.walk_transition = None
            self.mode = mode
            self.clip = None
            self.clip_name = None
            self.command[:] = 0
            self.command_at = -float("inf")
            self.reference_qpos[7:] = self.current_q
            self.reference_qpos[3:7] = self.current_quat
            self.reference_qpos[:2] = 0
            self.previous_reference = None
            self.tracking_paused = False
            self.reason = None
            if self.tracker is not None:
                self.tracker.reset()
            if self.walker is not None:
                self.walker.reset()
            return True

    def on_twist_command(self, command: Twist, t_now: float) -> None:
        """An explicit drive input selects locomotion; idle zeros never change modes."""
        with self.lock:
            values = np.array(
                [command.linear.x, command.linear.y, command.angular.z], dtype=np.float32
            )
            if not np.isfinite(values).all():
                raise ValueError("Velocity command must be finite")
            if self.phase != "control" or self.fault_reason or self.dry_run:
                self.command[:] = 0
                self.command_at = -float("inf")
                if values.any() and not self.fault_reason:
                    self.reason = (
                        "Drive unavailable in dry run; activate live control first"
                        if self.dry_run
                        else "Drive unavailable until activation completes"
                    )
                return
            # Desktop keys, pads, WebXR sticks and navigation all use this inlet.
            # The operator's movement command owns the reference, just as selecting
            # tracking owns it. Do not require a separate policy-specific RPC.
            tracking_drive = self.learned_active and self.mode == "three_point"
            if (
                values.any()
                and self.mode != "walk"
                and not tracking_drive
                and not self.set_mode("walk")
            ):
                return
            limits = np.array([0.2, 0.2, 0.25] if self.learned is not None else [0.5, 0.3, 0.5])
            self.command = np.clip(values, -limits, limits)
            self.command_at = t_now

    def on_three_point_pose(self, pose: PoseStamped, t_now: float) -> None:
        with self.lock:
            self.points.pose(pose, t_now)

    def on_body_tracking(self, snapshot: BodyTrackingSnapshot, t_now: float) -> None:
        with self.lock:
            if self.body is None or snapshot.capture_time_s > self.body.capture_time_s:
                self.body = snapshot
                self.body_at = t_now

    def on_teleop_buttons(self, buttons: Buttons, t_now: float) -> None:
        with self.lock:
            self.buttons_at = t_now
            if (
                buttons.left_primary
                and buttons.right_primary
                and buttons.left_secondary
                and buttons.right_secondary
            ):
                self.latch_fault("Controller emergency stop; restart stack")
            elif buttons.left_primary and buttons.right_primary:
                chord = (1 << Buttons.BITS["left_primary"]) | (1 << Buttons.BITS["right_primary"])
                if self.last_buttons & chord != chord:
                    self.set_mode("hold" if self.mode == "body" else "body")
            elif buttons.left_thumbstick and not self.last_buttons & (
                1 << Buttons.BITS["left_thumbstick"]
            ):
                self.set_mode("hold" if self.mode == "three_point" else "three_point")
            elif buttons.right_thumbstick and not self.last_buttons & (
                1 << Buttons.BITS["right_thumbstick"]
            ):
                self.set_mode("hold" if self.mode == "walk" else "walk")
            self.last_buttons = buttons.data

    def list_motion_clips(self) -> list[str]:
        return sorted(p.stem for p in (self.config.model_directory / "storage/test").glob("*.npz"))

    def play_motion_clip(self, name: Annotated[str, ChoicesFrom("list_motion_clips")]) -> bool:
        with self.lock:
            if name not in self.list_motion_clips() or self.phase != "control" or self.fault_reason:
                return False
            with np.load(
                self.config.model_directory / "storage/test" / f"{name}.npz", allow_pickle=False
            ) as data:
                if "fps" in data and float(data["fps"]) != 50.0:
                    raise ValueError("Motion clips must be sampled at 50 Hz")
                qpos = np.asarray(data["qpos"], dtype=np.float32)
            if (
                qpos.ndim != 2
                or qpos.shape[1] != 36
                or not len(qpos)
                or not np.isfinite(qpos).all()
            ):
                raise ValueError("Motion needs finite root and 29-joint poses")
            self.learned_active = False
            if self.learned is not None:
                self.learned.invalidate()
            self.clip = prepare_clip(qpos, self.current_quat)
            self.reference_qpos = self.clip[0].copy()
            self.clip_step = 0
            self.clip_name = name
            self.mode = "clip"
            self.previous_reference = None
            self.tracking_paused = False
            self.reason = None
            if self.tracker is not None:
                self.tracker.reset()
            return True

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        with self.lock:
            if not self.active or self.fault_reason:
                return None
            try:
                if not self.connection.ready_for_control():
                    if self.state_seen:
                        raise G1ControlError("G1 feedback expired")
                    return None
                self.current_q = np.array(
                    [state.joints.joint_positions[n] for n in G1_JOINT_NAMES], dtype=np.float32
                )
                dq = np.array(
                    [state.joints.joint_velocities[n] for n in G1_JOINT_NAMES], dtype=np.float32
                )
                check_joint_velocities(dq.tolist(), JOINT_VELOCITY_LIMIT)
                imu = state.sensors.readings[f"{self.config.source}/imu"]
                self.current_quat = np.array([imu[k] for k in ("qw", "qx", "qy", "qz")])
                rotation(self.current_quat)
                gyro = np.array([imu[k] for k in ("gx", "gy", "gz")], dtype=np.float32)
                if not np.isfinite(self.current_q).all() or not np.isfinite(gyro).all():
                    raise G1ControlError("Invalid G1 feedback")
                self.state_seen = True
                kp, kd = TRACK_KP, TRACK_KD
                if self.phase == "unarmed":
                    target = self.current_q.copy()
                    self.hold_q = target.copy()
                elif self.phase == "initializing":
                    if self.ramp_at is None:
                        self.ramp_at = state.t_now
                        self.ramp_start = self.current_q.copy()
                    alpha = (
                        1.0
                        if self.ramp_seconds == 0
                        else min(1.0, (state.t_now - self.ramp_at) / self.ramp_seconds)
                    )
                    target = self.ramp_start + alpha * (DEFAULT_QPOS[7:] - self.ramp_start)
                    self.hold_q = target.copy()
                    if alpha == 1:
                        self.phase = "control"
                        self.reference_qpos = DEFAULT_QPOS.copy()
                        self.reference_qpos[3:7] = self.current_quat
                        self.previous_reference = None
                else:
                    started = time.perf_counter()
                    cpu_started = time.thread_time()
                    if self.learned_active:
                        assert self.learned is not None and self.tracker is not None
                        if self.mode == "three_point" and not self.tracking_paused:
                            if (
                                not self.points.fresh(state.t_now)
                                or not 0 <= state.t_now - self.buttons_at <= THREE_POINT_TIMEOUT
                            ):
                                self.tracking_paused = True
                                self.reason = "Tracking lost; stopping locomotion and holding wrist targets. Re-enter with L3."
                            else:
                                self.learned.set_wrists(*self.points.targets())
                        drive = (
                            self.command
                            if self.mode in ("walk", "three_point")
                            and not self.tracking_paused
                            and 0 <= state.t_now - self.command_at < self.config.timeout
                            else np.zeros(3)
                        )
                        window = self.learned.step(drive, horizon=1, now=state.t_now)
                        if not drive.any() and self.command.any():
                            self.command[:] = 0
                            if not self.tracking_paused:
                                self.reason = "Drive input expired; stopping learned locomotion"
                        current = Reference.from_qpos(window[0], self.reference_qpos)
                        next_reference = Reference.from_qpos(window[1], window[0])
                        target = self.tracker.step(
                            self.current_q, dq, self.current_quat, gyro, current, next_reference
                        )
                        self.reference_qpos = window[0].copy()
                        self.previous_reference = next_reference
                    elif self.mode == "walk":
                        assert self.walker is not None
                        command = (
                            self.command
                            if 0 <= state.t_now - self.command_at < self.config.timeout
                            else np.zeros(3, dtype=np.float32)
                        )
                        target = self.walker.step(
                            self.current_q, dq, self.current_quat, gyro, command
                        )
                        kp, kd = WALK_KP, WALK_KD
                        if self.walk_transition is not None:
                            target, kp, kd = self.walk_transition.apply(target, state.t_now)
                            if self.walk_transition.remaining == 0:
                                self.walk_transition = None
                    else:
                        assert self.tracker is not None and self.retargeter is not None
                        previous = self.reference_qpos.copy()
                        if self.mode == "three_point":
                            if (
                                not self.points.fresh(started)
                                or started - self.buttons_at > THREE_POINT_TIMEOUT
                            ):
                                self.tracking_paused = True
                                self.reason = (
                                    "Tracking lost; holding the last reference. Re-enter with L3."
                                )
                            if not self.tracking_paused:
                                self.reference_qpos[7:] = self.retargeter.solve(
                                    *self.points.targets()
                                )
                        elif self.mode == "body":
                            if (
                                self.body is None
                                or started - self.body_at > self.config.timeout
                                or started - self.buttons_at > THREE_POINT_TIMEOUT
                            ):
                                self.tracking_paused = True
                                self.reason = "Body tracking lost; holding the last reference. Re-enter with A+X."
                            if not self.tracking_paused:
                                assert self.body_retargeter is not None and self.body is not None
                                self.reference_qpos = self.body_retargeter.solve(self.body)
                        elif self.mode == "clip" and self.clip is not None:
                            self.reference_qpos = self.clip[self.clip_step].copy()
                            self.clip_step += 1
                            if self.clip_step == len(self.clip):
                                self.mode = "hold"
                        new_ref = Reference.from_qpos(self.reference_qpos, previous)
                        current = self.previous_reference or new_ref
                        target = self.tracker.step(
                            self.current_q, dq, self.current_quat, gyro, current, new_ref
                        )
                        self.previous_reference = new_ref
                    self.last_inference_ms = (time.perf_counter() - started) * 1000
                    self.last_inference_cpu_ms = (time.thread_time() - cpu_started) * 1000
                if not self.connection.ready_for_control():
                    raise G1ControlError("G1 feedback expired during inference")
                if not np.isfinite(target).all():
                    raise G1ControlError("Nonfinite whole-body command")
                target = np.clip(self.hold_q if self.dry_run else target, self.lower, self.upper)
                self.last_targets = target.tolist()
                self.last_control_state = state
                return JointCommandOutput(
                    joint_names=list(G1_JOINT_NAMES),
                    positions=self.last_targets,
                    stiffness=kp.tolist(),
                    damping=kd.tolist(),
                    mode=ControlMode.MOTOR_COMMAND,
                )
            except Exception as error:
                self.fault_diagnostics = {
                    "reference_mode": self.mode,
                    "tick_dt_ms": state.dt * 1000,
                    "feedback_timeout_ms": self.connection.reading_timeout_s * 1000,
                    "feedback_age_ms": {
                        port: age * 1000 for port, age in self.connection.reading_ages().items()
                    },
                    "inference_ms": self.last_inference_ms,
                    "inference_cpu_ms": self.last_inference_cpu_ms,
                    "joint_positions": state.joints.joint_positions.copy(),
                    "joint_velocities": state.joints.joint_velocities.copy(),
                    "last_targets": self.last_targets,
                }
                logger.exception("Humanoid-GPT control fault", **self.fault_diagnostics)
                self.latch_fault(str(error))
                return None

    def status(self) -> dict[str, Any]:
        with self.lock:
            return {
                "control_state": self.phase,
                "armed": self.phase == "control",
                "arming": self.phase == "initializing",
                "reference_mode": self.mode,
                "dry_run": self.dry_run,
                "simulation": self.config.simulation,
                "fault_reason": self.fault_reason,
                "reason": self.reason
                or (
                    f"Moving upper body to walk posture ({self.walk_transition.remaining:.1f}s)"
                    if self.mode == "walk" and self.walk_transition is not None
                    else None
                ),
                "tracker": self.config.tracker,
                "inference_ms": self.last_inference_ms,
                "inference_cpu_ms": self.last_inference_cpu_ms,
                "fault_diagnostics": self.fault_diagnostics,
                "clip": self.clip_name,
                "tracking_paused": self.tracking_paused,
                "transition": (
                    {
                        "kind": "upper_body_to_walk_posture",
                        "remaining_seconds": self.walk_transition.remaining,
                    }
                    if self.mode == "walk" and self.walk_transition is not None
                    else None
                ),
                "three_point": self.points.status(time.perf_counter()),
                "reference_generation": self.learned.status(time.perf_counter())
                if self.learned_active and self.learned is not None
                else None,
                "capabilities": {
                    "three_point": True,
                    "body_tracking": True,
                    "walk_while_tracking": self.learned is not None,
                },
            }


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> G1HumanoidGPTTask:
    config = HumanoidGPTConfig(**cfg.params)
    return G1HumanoidGPTTask(cfg.name, config, connections[config.source], cfg.priority)
