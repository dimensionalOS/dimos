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

"""Holosoma dense and Global sparse tracking under one coordinator motor owner."""

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
import threading
import time
from typing import Annotated, Any

from holosoma_inference.tracking.reference import ReferenceMotion
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma.kinematics import KeypointKinematics
from dimos.control.holosoma.models import model_path, setup_models
from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    JOINT_NAMES,
    FloatArray,
    KeypointPoses,
    MotorTargets,
    RootState,
    Tracker,
    finite,
    quaternion,
)
from dimos.control.holosoma.reference import (
    FivePointTrajectory,
    GlobalReference,
    WorldTrajectory,
    minimum_jerk,
)
from dimos.control.holosoma.root_pose import (
    CaptureClock,
    GyroHistory,
    root_innovation,
    validate_root,
)
from dimos.control.sonic.sonic_pipeline import DEFAULT_HEIGHT
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.control.tasks.g1_holosoma_task.config import HolosomaConfig as HolosomaConfig
from dimos.control.tasks.g1_holosoma_task.grippers import GripperTarget
from dimos.core.introspection.module.info import ChoicesFrom
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import (
    JOINT_VELOCITY_LIMIT,
    G1ControlError,
    check_joint_velocities,
)
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions, WorkArea
from dimos.robot.unitree.g1.kitchen_walk import AisleWalk, WalkPhase
from dimos.robot.unitree.g1.kitchen_workspace import TaskFrame
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution, ReferenceUpdate
from dimos.robot.unitree.g1.motion_stream import LearnedMotionStream
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.robot.unitree.g1.tote_artifact import load_tote_candidate
from dimos.robot.unitree.g1.tote_execution import prepare_transfer
from dimos.robot.unitree.g1.tote_program import ToteProgram
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action, ActionContext, ActionResult
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.three_point import THREE_POINT_TIMEOUT, ThreePointReference
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


# Both seven-joint arms are contiguous at the end of the G1 control order.
_ARMS = slice(G1_JOINT_NAMES.index("g1/left_shoulder_pitch"), None)


@dataclass(frozen=True)
class _ArmReturn:
    """Hand off from a manipulation pose to free walking without a step in arm effort.

    Switching from sparse wrist tracking to joint tracking changes the policy
    output even if the first joint reference is exactly the measured pose.
    Crossfade the two bounded arm commands briefly. Keep the arms up for the
    first step before easing into the planner's swing, so the fingers have
    time to move away from the table. The legs and waist follow every input.
    """

    measured: FloatArray
    previous: MotorTargets

    _COMMAND_S = 0.42
    _CLEARANCE_S = 0.55
    _RETURN_S = 2.15

    def apply_reference(self, joints: FloatArray, frame: int) -> None:
        # Use the same timeline throughout the lookahead, before computing dq.
        times = (frame + np.arange(len(joints))) / CONTROL_RATE
        weight = minimum_jerk((times - self._CLEARANCE_S) / self._RETURN_S)
        arms = joints[:, _ARMS]
        arms[:] = self.measured + weight[:, None] * (arms - self.measured)

    def apply_command(self, frame: int, q: FloatArray, dq: FloatArray, tau: FloatArray) -> None:
        if frame >= CONTROL_RATE * self._COMMAND_S:
            return
        weight = float(minimum_jerk(np.asarray(frame / (CONTROL_RATE * self._COMMAND_S))))
        # Interpolate all three fields together. A position target at a
        # joint bound can carry part of the same PD effort in dq or tau.
        for current, prior in (
            (q, self.previous.q),
            (dq, self.previous.dq),
            (tau, self.previous.tau),
        ):
            # Even a weighted sum of *equal* limits can round one ULP
            # outside them. Stay inside the two already validated endpoints.
            start, end = prior[_ARMS], current[_ARMS]
            current[_ARMS] = np.clip(
                start + weight * (end - start), np.minimum(start, end), np.maximum(start, end)
            )

    def remaining(self, frame: int) -> float:
        return max(0.0, self._CLEARANCE_S + self._RETURN_S - frame / CONTROL_RATE)


class G1HolosomaTask(BaseControlTask):
    def __init__(
        self,
        name: str,
        config: HolosomaConfig,
        connection: ConnectionSource,
        priority: int = 50,
        grippers: Mapping[str, ConnectionSource] | None = None,
    ) -> None:
        if config.tick_rate != CONTROL_RATE:
            raise ValueError("Released Holosoma trackers require 50 Hz")
        if grippers and len(grippers) != 2:
            raise ValueError("Holosoma gripper control requires both left and right connections")
        self._name = name
        self.config = config
        self.connection = connection
        self.priority = priority
        self.grippers = [
            GripperTarget(source, connection) for source, connection in (grippers or {}).items()
        ]
        self.gripper_calibration = Dex1Calibration()
        self.execution: ProgramExecution | None = None
        self.kitchen = (
            KitchenActions(config.tote_action_bundle, config.model_directory)
            if config.interactive_kitchen
            else None
        )
        self.lock = threading.RLock()
        self.active = False
        self.phase = "stopped"
        self.mode = "hold"
        self.fault_reason: str | None = None
        self.reason: str | None = None
        self.root_reason: str | None = None
        self.dry_run = config.auto_dry_run
        self.tracker: Tracker | None = None
        self.reference: ReferenceMotion | None = None
        self.kinematics: KeypointKinematics | None = None
        self.global_reference: GlobalReference | None = None
        self.world_trajectory: WorldTrajectory | FivePointTrajectory | None = None
        self.trajectory_started_at = 0.0
        self.trajectory_elapsed = 0.0
        self.reference_origin = "robot_fk"
        self.points = ThreePointReference()
        self._last_sparse_command: MotorTargets | None = None
        self._arm_return: _ArmReturn | None = None
        self.learned: LearnedMotionStream | None = None
        self.learned_active = False
        self.tracking_paused = False
        self.command = np.zeros(3)
        self.command_at = -float("inf")
        self.buttons_at = -float("inf")
        self.last_buttons = 0
        self.current_root: RootState | None = None
        self.current_quat = np.array([1.0, 0, 0, 0])
        self.frame = 0
        self.last_reference_frame = 0
        self.clip_name: str | None = None
        self.state_seen = False
        self.current_q = np.zeros(29)
        self.last_control_state: CoordinatorState | None = None
        self.hold_q = self.current_q.copy()
        self.ramp_start = self.current_q.copy()
        self.ramp_seconds = config.default_ramp_seconds
        self.ramp_at: float | None = None
        self.started_at: float | None = None
        self.last_tick: float | None = None
        self.odom: Odometry | None = None
        self.odom_at = -float("inf")
        self.capture_clock = CaptureClock()
        self.gyro_history = GyroHistory()
        self.root_innovation: tuple[float, float] | None = None
        self.inference_ms = 0.0
        self.fault_diagnostics: dict[str, Any] | None = None
        self.last_targets: list[float] | None = None
        self.pd_reparameterization: dict[str, Any] | None = None
        bounds = [connection.position_limit(name) for name in G1_JOINT_NAMES]
        self.lower = np.array([b.lo if b.lo is not None else -np.inf for b in bounds])
        self.upper = np.array([b.hi if b.hi is not None else np.inf for b in bounds])
        efforts = [connection.command_limit(name, Interface.EFFORT) for name in G1_JOINT_NAMES]
        if any(b.lo is None or b.hi is None for b in efforts):
            raise ValueError("G1 learned PD commands require bounded feed-forward effort")
        self.effort_bounds = np.array([[b.lo, b.hi] for b in efforts], dtype=np.float64)
        velocities = [connection.command_limit(name, Interface.VELOCITY) for name in G1_JOINT_NAMES]
        if any(b.lo is None or b.hi is None for b in velocities):
            raise ValueError("G1 learned PD commands require bounded velocity targets")
        self.velocity_bounds = np.array([[b.lo, b.hi] for b in velocities], dtype=np.float64)
        self.position_bounds = np.column_stack((self.lower, self.upper))

    @property
    def control_rate_hz(self) -> float:
        return self.config.tick_rate

    def start(self) -> bool:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError(self.fault_reason)
            if self.active:
                return False
            if not self.config.simulation:
                raise G1ControlError(
                    "Holosoma hardware deployment is not qualified; use simulation"
                )
            setup_models(self.config.model_directory, variants=[self.config.variant], check=True)
            self.tracker = Tracker(
                model_path(self.config.variant, self.config.model_directory), self.config.variant
            )
            order = [self.tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
            self.default_q = np.asarray(self.tracker.contract.default_joint_pos)[order]
            self.kp = np.asarray(self.tracker.native.joint_kp)
            self.kd = np.asarray(self.tracker.native.joint_kd)
            if self.config.variant != "local" or self.config.learned_reference:
                self.kinematics = KeypointKinematics()
            if self.config.learned_reference:
                if self.tracker.contract.anchor_body != "pelvis":
                    raise G1ControlError(
                        "Learned references require the pinned pelvis-anchor contract"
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
            if self.learned is not None:
                self.learned.close()
                self.learned = None
            self.learned_active = False

    def is_active(self) -> bool:
        return self.active

    def claim(self) -> ResourceClaim:
        return ResourceClaim(
            joints=frozenset([*G1_JOINT_NAMES, *(g.joint for g in self.grippers)]),
            priority=self.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def can_command(self) -> bool:
        with self.lock:
            return self.active and self.state_seen and self.fault_reason is None

    def latch_fault(self, reason: str) -> None:
        with self.lock:
            self._cancel_program(reason)
            if self.global_reference:
                self.global_reference.clear_drive()
            self.fault_reason = self.fault_reason or reason
            self.phase = "fault"
            self.command[:] = 0
            self.world_trajectory = None

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        self.latch_fault(f"Whole-body control preempted by {by_task}")

    def set_estop(self, estopped: bool) -> None:
        if estopped:
            self.latch_fault("Operator stop; restart stack")
        elif self.fault_reason:
            raise G1ControlError(self.fault_reason)

    def arm(self, ramp_seconds: float | None = None) -> bool:
        with self.lock:
            if not self.active or self.fault_reason or not self.state_seen:
                return False
            duration = self.config.default_ramp_seconds if ramp_seconds is None else ramp_seconds
            if not np.isfinite(duration) or duration < 0:
                raise ValueError("Ramp duration must be finite and nonnegative")
            self._cancel_program("Operator activation changed")
            self._end_learned_motion()
            self.ramp_seconds = duration
            self.ramp_at = self.started_at = None
            self.reference = None
            self.global_reference = None
            self.world_trajectory = None
            self.reference_origin = "robot_fk"
            self.points.reset()
            self.tracking_paused = False
            self.command[:] = 0
            self.command_at = -float("inf")
            self.frame = 0
            self.last_reference_frame = 0
            self.clip_name = None
            self.mode = "hold"
            self.phase = "initializing"
            assert self.tracker is not None
            self.tracker.reset()
            return True

    def activate(self, ramp_seconds: float | None = None) -> bool:
        with self.lock:
            if not self.connection.ready_for_control() or not self.arm(ramp_seconds):
                return False
            self.dry_run = False
            return True

    def disarm(self) -> bool:
        with self.lock:
            if self.fault_reason:
                return False
            self.phase = "unarmed"
            self.hold_q = self.current_q.copy()
            self.stop_motion()
            return True

    def set_dry_run(self, enabled: bool) -> None:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError(self.fault_reason)
            if self.phase != "unarmed" and enabled != self.dry_run:
                raise G1ControlError(
                    "Change dry run while disarmed; Activate starts a new tracking episode"
                )
            self.dry_run = enabled
            self.hold_q = self.current_q.copy()

    def stop_motion(self) -> None:
        """Freeze reference progress without changing alignment or clearing policy history."""
        with self.lock:
            self._cancel_program("Operator stopped motion")
            if self.global_reference is not None:
                self.global_reference.clear_drive()
            if self.learned_active:
                self.mode = "hold"
                self.command[:] = 0
                self.command_at = -float("inf")
                self.tracking_paused = False
                self.reason = "Stopping learned locomotion while retaining wrist targets"
                return
            if self.reference is not None:
                ref, frame = self.reference, self.last_reference_frame
                self.reference = ReferenceMotion(
                    joint_pos=ref.joint_pos(frame)[None].copy(),
                    joint_vel=np.zeros((1, 29)),
                    anchor_quat_w=ref.anchor_quat_w(frame)[None].copy(),
                    fps=CONTROL_RATE,
                    anchor_pos_w=ref.anchor_pos_w(frame)[None].copy()
                    if self.config.variant != "local"
                    else None,
                )
                self.frame = 0
                self.last_reference_frame = 0
            self.mode = "hold"
            self.world_trajectory = None
            self.command[:] = 0
            self.command_at = -float("inf")
            self.tracking_paused = False
            self.reason = (
                "Holding the last sparse reference"
                if self.global_reference
                else "Holding the last dense reference"
            )

    def list_modes(self) -> list[str]:
        """List modes implemented by this checkpoint's reference generator."""
        return (
            ["hold"]
            if self.config.variant == "local" and self.learned is None
            else ["hold", "walk", "three_point"]
        )

    def set_mode(self, mode: Annotated[str, ChoicesFrom("list_modes")]) -> bool:
        return self._select_mode(mode)

    def _select_mode(self, mode: str, *, aisle_walk: bool = False) -> bool:
        with self.lock:
            if mode not in self.list_modes():
                self.reason = "This mode needs a supported reference generator; Local currently requires dense references"
                return False
            if self.phase != "control" or self.dry_run or self.fault_reason:
                self.reason = "Activate live control before selecting a reference mode"
                return False
            if mode == "hold":
                self.stop_motion()
                return True
            if mode == "walk" and self.kitchen and (reason := self.kitchen.drive_reason):
                self.reason = reason
                return False
            # A surveyed aisle program owns its own world-space footfalls.
            if self.learned is not None and not aisle_walk:
                return self._set_learned_mode(mode)
            now = time.perf_counter()
            if (
                self.current_root is None
                or self.kinematics is None
                or not self.connection.ready_for_control()
                or self._root_problem(now) is not None
            ):
                self.reason = "Need fresh joint feedback and world pelvis pose"
                return False
            if mode == "three_point":
                local = self._calibrate_points(now)
                if local is None:
                    return False
                self.global_reference = GlobalReference(
                    local, self.current_root.position, self.current_quat
                )
                self.reference_origin = "robot_fk"
            elif self.global_reference is None:
                self.global_reference = GlobalReference(
                    self.kinematics.local(self.current_q),
                    self.current_root.position,
                    self.current_quat,
                )
            elif mode == "walk" and self.reference_origin == "world_targets":
                self.global_reference.reanchor(self.current_root.position, self.current_quat)
            self._end_learned_motion()
            # Only three-point calibration replaces the wrist frame.
            self.global_reference.clear_drive()
            if not (mode == "walk" and self.kitchen and self.kitchen.begin_walk()):
                self._cancel_program(f"Operator selected {mode}")
            self.mode = mode
            self.world_trajectory = None
            self.clip_name = None
            self.command[:] = 0
            self.command_at = -float("inf")
            self.tracking_paused = False
            self.reason = None
            return True

    def _calibrate_points(self, now: float) -> KeypointPoses | None:
        if not 0 <= now - self.buttons_at <= THREE_POINT_TIMEOUT:
            self.reason = "Need fresh controller buttons"
            return None
        assert self.kinematics is not None
        local = self.kinematics.local(self.current_q)
        indices = [4, 5, 1]
        rotations = Rotation.from_quat(local.orientations[indices], scalar_first=True)
        try:
            self.points.calibrate(
                np.column_stack([local.positions[indices], rotations.as_quat()]), now
            )
        except ValueError as error:
            self.reason = str(error)
            return None
        return local

    def _end_learned_motion(self) -> None:
        self._arm_return = None
        self._last_sparse_command = None
        if self.learned_active:
            assert self.learned is not None
            self.learned.invalidate()
            self.learned_active = False

    def _set_learned_mode(self, mode: str) -> bool:
        assert self.learned is not None and self.kinematics is not None
        now = time.perf_counter()
        if not self.connection.ready_for_control():
            self.reason = "Need fresh joint feedback before selecting a reference mode"
            return False
        origin = np.array([0.0, 0.0, DEFAULT_HEIGHT])
        if self.config.variant != "local":
            if self.current_root is None or self._root_problem(now) is not None:
                self.reason = "Need fresh world pelvis pose before planning"
                return False
            origin = self.current_root.position
        if mode == "three_point" and self._calibrate_points(now) is None:
            return False
        carrying = bool(mode == "walk" and self.kitchen and self.kitchen.carry)
        if carrying and self.global_reference is None:
            self.reason = "Cannot walk with a grasp without its world targets"
            return False
        if not self.learned_active or carrying != (self.global_reference is not None):
            # Seed once. Recentring each window would erase Global's tracking error.
            self.learned.reset(np.r_[origin, self.current_quat, self.current_q])
            self._arm_return = None
            if carrying:
                assert self.global_reference is not None
                self.global_reference.reanchor(origin, self.current_quat)
            elif (
                mode == "walk"
                and self.global_reference is not None
                and self._last_sparse_command is not None
            ):
                self._arm_return = _ArmReturn(
                    self.current_q[_ARMS].copy(), self._last_sparse_command
                )
        if not (carrying and self.kitchen and self.kitchen.begin_walk()):
            self._cancel_program(f"Operator selected {mode}")
            self.global_reference = None
            self.reference_origin = "robot_fk"
        self.world_trajectory = None
        if mode == "three_point":
            self._arm_return = None
            self.learned.set_wrists(*self.points.targets())
        self.learned_active = True
        self.mode = mode
        self.clip_name = None
        self.command[:] = 0
        self.command_at = -float("inf")
        self.tracking_paused = False
        self.reason = None
        return True

    def list_reference_frames(self) -> list[str]:
        """The accepted world frame; callers resolve object-relative poses into it."""
        with self.lock:
            return [self.odom.frame_id] if self.odom is not None else []

    def move_to_world_targets(
        self,
        left_wrist: list[float],
        right_wrist: list[float],
        torso: list[float],
        frame_id: Annotated[str, ChoicesFrom("list_reference_frames")],
        duration: float,
    ) -> bool:
        """Move a finite reference to prescribed [x,y,z,qw,qx,qy,qz] world poses.

        Uses native three-point inference with smooth lookahead, no IK. Resolve
        object-relative targets through the existing TF source before calling.
        Duration completion holds the target; status errors, contacts and task
        observations must establish physical success. This is a finite task
        command, like a motion clip, not an expiring headset stream. Stop/mode
        changes or operator driving interrupt it; faults remain latched.
        """
        with self.lock:
            accepted = self._move_to_world_targets(
                left_wrist, right_wrist, torso, frame_id, duration
            )
            if accepted:
                self._cancel_program("Operator replaced the world target")
            return accepted

    def _move_to_world_targets(
        self,
        left_wrist: list[float],
        right_wrist: list[float],
        torso: list[float],
        frame_id: str,
        duration: float,
    ) -> bool:
        with self.lock:
            if self.config.variant == "local":
                self.reason = "Holosoma Local needs dense references; world targets require Global"
                return False
            if self.phase != "control" or self.dry_run or self.fault_reason:
                self.reason = "Activate live control before setting world targets"
                return False
            now = time.perf_counter()
            if (
                self.current_root is None
                or self.kinematics is None
                or self.odom is None
                or not self.connection.ready_for_control()
                or self._root_problem(now) is not None
            ):
                self.reason = "Need fresh joint feedback and world pelvis pose"
                return False
            if frame_id != self.odom.frame_id:
                self.reason = f"Resolve world targets into {self.odom.frame_id!r}; got {frame_id!r}"
                return False
            targets = finite(
                np.asarray([left_wrist, right_wrist, torso], dtype=np.float64),
                (3, 7),
                "world wrist/torso poses",
            )
            reference = self.global_reference
            if reference is None:
                reference = GlobalReference(
                    self.kinematics.local(self.current_q),
                    self.current_root.position,
                    self.current_quat,
                )
            previous = reference.window(np.zeros(3), [0])
            trajectory = WorldTrajectory(
                KeypointPoses(previous.positions[0], previous.orientations[0]),
                targets[:, :3],
                targets[:, 3:],
                duration,
            )
            if (
                trajectory.peak_linear_speed > self.config.world_target_linear_speed
                or trajectory.peak_angular_speed > self.config.world_target_angular_speed
            ):
                minimum = duration * max(
                    trajectory.peak_linear_speed / self.config.world_target_linear_speed,
                    trajectory.peak_angular_speed / self.config.world_target_angular_speed,
                )
                self.reason = f"World trajectory exceeds reference speed limits; duration must be at least {minimum:.3f} s"
                return False
            # Commit only after complete validation. Rejected requests leave
            # the running reference, history and command ownership untouched.
            self.global_reference = reference
            self._start_world_trajectory(trajectory, now)
            return True

    def _start_world_trajectory(
        self, trajectory: WorldTrajectory | FivePointTrajectory, now: float
    ) -> None:
        self._end_learned_motion()
        self.world_trajectory = trajectory
        self.trajectory_started_at = now
        self.trajectory_elapsed = 0.0
        self.reference_origin = "world_targets"
        self.mode = "trajectory"
        self.clip_name = None
        self.command[:] = 0
        self.command_at = -float("inf")
        self.tracking_paused = False
        self.reason = None

    def _apply_program_reference(
        self,
        update: ReferenceUpdate,
        actual: KeypointPoses,
        frame_id: str,
        frame: TaskFrame | None = None,
    ) -> bool:
        """Apply a gated program step without exposing an arbitrary path RPC."""
        with self.lock:
            if update.walk is None:
                target = frame.odom(update.target) if frame is not None else update.target
                poses = np.column_stack((target.positions, target.orientations)).tolist()
                return self._move_to_world_targets(
                    poses[0], poses[1], poses[2], frame_id, update.duration
                )
            now = time.perf_counter()
            if (
                not self.config.simulation
                or self.config.variant != "global_mocap"
                or self.phase != "control"
                or self.dry_run
                or self.fault_reason
                or self.mode != "trajectory"
                or self.global_reference is None
                or self.world_trajectory is None
                or self.trajectory_elapsed < self.world_trajectory.duration
                or self.odom is None
                or self.odom.frame_id != frame_id
                or self._root_problem(now) is not None
                or not self.connection.ready_for_control()
                or self.tracker is None
                or "five_point" not in self.tracker.native.sparse_modes
            ):
                self.reason = "Stepping requires active GlobalMocap simulation, a completed approach target and fresh feedback"
                return False
            last = self.global_reference.window(np.zeros(3), [0])
            start = KeypointPoses(actual.positions.copy(), actual.orientations.copy())
            # The previous three-point command masks both ankles. Use their
            # measured poses, but continue the commands to the loaded hands.
            start.positions[[4, 5, 1]] = last.positions[0, [4, 5, 1]]
            start.orientations[[4, 5, 1]] = last.orientations[0, [4, 5, 1]]
            try:
                if frame is not None:
                    start = frame.task(start)
                walk = update.trajectory(start)
                if frame is not None:
                    walk = frame.local_walk(walk)
            except ValueError as exc:
                self.reason = str(exc)
                return False
            self._start_world_trajectory(walk, now)
            return True

    def list_tote_candidates(self) -> list[str]:
        """List bounded reference artifacts without starting control."""
        paths = [p for p in self.config.tote_candidates.iterdir() if p.suffix in (".json", ".zip")]
        names = [p.stem for p in paths]
        if len(set(names)) != len(names):
            raise ValueError("Duplicate tote candidate names: use distinct JSON and ZIP names")
        return sorted(names)

    def start_tote_transfer(
        self,
        candidate: Annotated[str, ChoicesFrom("list_tote_candidates")],
        object_pose: list[float],
        object_capture_time: float,
        destination_offset: list[float],
        frame_id: Annotated[str, ChoicesFrom("list_reference_frames")],
        task_frame_pose: list[float] | None = None,
    ) -> dict[str, Any]:
        """Start one finite simulation transfer; return its identity and status.

        Supply a fresh observed tote pose [xyz,qw,qx,qy,qz] in the selected
        gravity-aligned frame and the evaluated empty tote and stance.
        Stop, drive, mode and gripper takeover cancel the transfer.
        """
        # Artifact I/O and checksums must not hold the 50 Hz control lock.
        if candidate not in self.list_tote_candidates():
            raise ValueError("Choose a declared tote candidate")
        path = next(
            p
            for p in self.config.tote_candidates.iterdir()
            if p.stem == candidate and p.suffix in (".json", ".zip")
        )
        content = path.read_bytes()
        artifact = load_tote_candidate(path, model_directory=self.config.model_directory)
        if artifact.feedback is not None:
            raise ValueError(
                "This candidate requires continuous object/contact observations; the live task has no qualified binding"
            )
        candidate_digest = hashlib.sha256(content).hexdigest()
        with self.lock:
            if (
                not np.isfinite(object_capture_time)
                or not 0 <= time.time() - object_capture_time <= 0.5
            ):
                raise ValueError("Tote observation must have a fresh host-clock capture timestamp")
            if self.kinematics is None or self.current_root is None:
                raise ValueError("Transfer requires an active body pose")
            initial = self.kinematics.world(
                self.current_q, self.current_root.position, self.current_quat
            )
            program = prepare_transfer(
                artifact,
                initial,
                self.current_root.position,
                self.current_quat,
                object_pose,
                destination_offset,
                task_frame_pose,
            )
            return self._begin_program(program, frame_id, candidate_digest).status(
                time.perf_counter()
            )

    def _require_program_control(self) -> None:
        if (
            not self.config.simulation
            or self.config.variant != "global_mocap"
            or len(self.grippers) != 2
            or not self.can_command()
            or not self.connection.ready_for_control()
            or self.phase != "control"
            or self.dry_run
            or self.current_root is None
            or self.kinematics is None
            or self.odom is None
            or self._root_problem(time.perf_counter()) is not None
            or not all(g.connection.ready_for_control() for g in self.grippers)
        ):
            raise ValueError(
                "Interaction requires active GlobalMocap simulation and fresh body/both grippers"
            )

    def _require_program_entry(self, frame_id: str) -> None:
        self._require_program_control()
        if self.execution is not None and self.execution.state == "running":
            raise ValueError("A program is already running. Cancel it before starting another.")
        if self.odom is None or frame_id != self.odom.frame_id:
            raise ValueError("Choose the current observation frame for the program")

    def _begin_program(
        self, program: PoseProgram, frame_id: str, candidate_digest: str
    ) -> ProgramExecution:
        """Share one execution lifecycle between selected artifacts and isolated physics."""
        with self.lock:
            self._require_program_entry(frame_id)
            self.stop_motion()
            self.execution = ProgramExecution(
                program,
                frame_id,
                time.perf_counter(),
                candidate_digest,
                maximum_duration=program.maximum_duration,
            )
            self.reason = "Reference program started"
            return self.execution

    def list_tote_executions(self) -> list[str]:
        """Return the current execution identity without changing it."""
        with self.lock:
            return (
                [self.execution.execution_id]
                if self.execution and isinstance(self.execution.program, ToteProgram)
                else []
            )

    def cancel_tote_transfer(
        self, execution_id: Annotated[str, ChoicesFrom("list_tote_executions")]
    ) -> dict[str, Any]:
        """Cancel this execution only; an old cancellation cannot stop a newer run."""
        with self.lock:
            execution = self.execution
            if (
                execution is None
                or not isinstance(execution.program, ToteProgram)
                or execution.execution_id != execution_id
            ):
                raise ValueError("Execution identity does not match the current transfer")
            if execution.state == "running":
                self.stop_motion()
            return execution.status(time.perf_counter())

    def _cancel_program(self, reason: str) -> None:
        if self.kitchen and self.kitchen.tins.walk:
            self.kitchen.tins.stop_walk(reason)
        if self.execution is not None:
            self.execution.cancel(reason, time.perf_counter())
            if self.actions and self.actions.execution is self.execution:
                self.actions.refresh()

    def _gripper_input(self, index: int, message: Float32, now: float) -> None:
        with self.lock:
            if not self.grippers:
                return
            value = float(message.data)
            self.gripper_calibration.opening_position(value)
            target = self.grippers[index]
            changed = target.manual_opening is None or abs(value - target.manual_opening) > 0.01
            running = self.execution is not None and self.execution.state == "running"
            if changed and (running or (self.kitchen and self.kitchen.tins.walk)):
                self._cancel_program("Operator gripper takeover")
                self.stop_motion()
            target.manual_opening = value
            if changed or not running:
                target.opening, target.command_at = value, now
                target.hold_after_program = False

    def on_left_gripper(self, message: Float32, t_now: float) -> None:
        self._gripper_input(0, message, t_now)

    def on_right_gripper(self, message: Float32, t_now: float) -> None:
        self._gripper_input(1, message, t_now)

    def can_command_gripper(self, source: str) -> bool:
        with self.lock:
            if self.fault_reason or not self.active:
                return False
            for gripper in self.grippers:
                if gripper.name == source:
                    return gripper.connection.ready_for_control() and (
                        (self.execution is not None and self.execution.state == "running")
                        or gripper.hold_after_program
                        or 0
                        <= time.perf_counter() - gripper.command_at
                        <= self.config.command_timeout
                    )
            return False

    @property
    def actions(self) -> WorkArea | None:
        return self.kitchen.active if self.kitchen else None

    def on_object_contacts(self, message: KitchenFrame, t_now: float) -> None:
        with self.lock:
            if self.kitchen is not None:
                root = self.current_root.position if self.current_root else None
                # Dispatch stamps t_now before the coordinator and task locks.
                # Subtracting the wall age here from that earlier timestamp
                # would count queue time twice and reorder fresh contacts.
                self.kitchen.observe_frame(message, time.perf_counter(), time.time(), root)

    def action_context(self) -> ActionContext:
        with self.lock:
            if self.kitchen is None:
                raise ValueError("Contextual actions are disabled for this policy and scene")
            reason = None
            try:
                self._require_program_control()
            except ValueError as exc:
                reason = self.fault_reason or str(exc)
            if (
                self.execution
                and self.execution.running
                and self.kitchen.active.execution is not self.execution
            ):
                reason = "Another transfer is running"
            if self.mode == "three_point":
                reason = "Finish manual control and select Hold before starting an action"
            elif self.command.any():
                reason = "Release drive before starting an action"
            return self.kitchen.context(
                time.perf_counter(),
                self.current_root.position if self.current_root else np.zeros(3),
                self.current_quat,
                reason,
            )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        """Bind an offered action to the active policy."""
        with self.lock:
            self.action_context().resolve(action, revision)
            return self._dispatch_action(action)

    def _dispatch_action(self, action: Action, *, visit_id: str | None = None) -> ActionResult:
        assert self.kitchen and self.kinematics and self.current_root and self.odom
        owner = self.kitchen.active
        current = self.kinematics.world(
            self.current_q, self.current_root.position, self.current_quat
        )
        previous = current
        if self.global_reference is not None:
            held = self.global_reference.window(np.zeros(3), [0])
            previous = KeypointPoses(held.positions[0], held.orientations[0])
        program = self.kitchen.prepare(
            action,
            current,
            previous,
            self.kinematics.local(self.default_q),
            time.perf_counter(),
            self.config.world_target_linear_speed,
            self.config.world_target_angular_speed,
            completing_visit=visit_id is not None,
        )
        if isinstance(program, AisleWalk):
            if program.phase is not WalkPhase.ALIGNED and not self._select_mode(
                "walk", aisle_walk=True
            ):
                raise ValueError(self.reason or "Cannot enter Walk")
            return self.kitchen.start(action, program)
        if program is not None:
            execution = self._begin_program(program, self.odom.frame_id, owner.digest)
        elif self.execution and owner.execution is self.execution:
            execution = self.execution
        else:
            raise ValueError("The original grasp is no longer active")
        return self.kitchen.start(action, execution, previous=previous, visit_id=visit_id)

    def _walk_command(self, now: float) -> FloatArray | None:
        """A visit owns only this tick. Never latch its velocity on the operator input."""
        if not self.kitchen or not self.kitchen.tins.walk:
            return None
        tins = self.kitchen.tins
        try:
            self._require_program_control()
            if self.mode != "walk" or not self.global_reference or not self.current_root:
                raise ValueError("Walking reference is no longer active")
            if not self.kitchen.aisle_observed(now):
                raise ValueError("Waiting for a complete, fresh view of the aisle")
            velocity = tins.walk_command(
                now, self.global_reference, self.current_root.position, self.current_quat
            )
            if velocity is not None:
                return self.config.bounded_drive(velocity)
            # Finish the same visit with the existing measured line-up.
            # A later Pick is still a separate, checked action.
            assert tins.current
            self._dispatch_action(tins.current.action, visit_id=tins.current.id)
        except ValueError as exc:
            self.reason = str(exc)
            tins.stop_walk(self.reason, failed=True)
        return None

    def cancel_action(self, action_id: str) -> ActionResult:
        with self.lock:
            if (
                self.actions is None
                or self.actions.current is None
                or self.actions.current.id != action_id
            ):
                raise ValueError("The selected action is no longer current")
            # A stale cancellation of a finished visit must not cancel the
            # pickup that is keeping the tin in hand.
            if self.actions.current.state != "running":
                return self.actions.current
            if self.kitchen and self.kitchen.tins.walk:
                return self.kitchen.tins.stop_walk("Operator cancelled walking")
            if (
                self.execution
                and self.actions.execution is self.execution
                and self.execution.running
            ):
                self.stop_motion()
            return self.actions.current

    def _advance_program(self, now: float) -> None:
        execution = self.execution
        if execution is None or not execution.running:
            return
        if not all(g.connection.ready_for_control() for g in self.grippers):
            execution.cancel("Gripper feedback expired", now)
            self.stop_motion()
            self.reason = execution.reason
            return
        assert self.kinematics is not None and self.current_root is not None
        actual = self.kinematics.world(
            self.current_q, self.current_root.position, self.current_quat
        )
        frame = None
        if self.actions and self.actions.execution is execution:
            try:
                measurement = self.actions.fresh(now)
            except ValueError as error:
                execution.cancel(str(error), now)
                self.stop_motion()
                self.reason = execution.reason
                return
            frame = measurement.frame
            execution.observation = measurement.observation
        update = execution.advance(now, frame.task(actual) if frame else actual)
        if self.actions and self.actions.execution is execution:
            self.actions.refresh(actual)
        if execution.state == "cancelled":
            self.stop_motion()
            self.reason = execution.reason
            return
        if update is not None:
            if not self._apply_program_reference(update, actual, execution.frame_id, frame):
                execution.cancel(self.reason or "Program world target rejected", now)
                self.stop_motion()
                self.reason = execution.reason
                return
        for gripper, opening in zip(self.grippers, execution.program.openings, strict=True):
            gripper.opening, gripper.command_at = opening, now
            gripper.hold_after_program = True

    def on_odometry(self, msg: Odometry, t_now: float) -> None:
        with self.lock:
            if self.fault_reason:
                return
            if self.config.root_frame and msg.frame_id != self.config.root_frame:
                self.root_reason = (
                    f"Wrong root frame: {msg.frame_id!r}; expected {self.config.root_frame!r}"
                )
                return
            if self.config.pelvis_frame and msg.child_frame_id != self.config.pelvis_frame:
                self.root_reason = f"Root pose must describe pelvis {self.config.pelvis_frame!r}"
                return
            try:
                validate_root(msg)
                if self.config.root_source == "pointlio" and self.odom is not None:
                    age = self.capture_clock.age(msg.ts, t_now)
                    if age is not None and age > self.config.root_timeout:
                        raise ValueError(
                            f"Estimated root capture expired ({age * 1000:.1f} ms); restart and realign"
                        )
                    if age is not None and age < -self.config.root_future_tolerance:
                        raise ValueError(
                            "Estimated root capture is ahead of encoder clock; check timestamp domains"
                        )
                    if msg.ts < self.odom.ts:
                        raise ValueError(
                            "Estimated root capture time moved backwards; restart and realign"
                        )
                    if msg.ts > self.odom.ts:
                        self.root_innovation = root_innovation(
                            self.odom, msg, self.gyro_history.rotation(self.odom.ts, msg.ts)
                        )
                        position, orientation = self.root_innovation
                        if (
                            position > self.config.root_position_innovation
                            or orientation > self.config.root_orientation_innovation
                        ):
                            raise ValueError(
                                f"Estimated root discontinuity ({position:.3f} m, {orientation:.3f} rad); restart and realign"
                            )
            except ValueError as error:
                self.root_reason = str(error)
                if self.state_seen:
                    self.fault_diagnostics = {
                        "kind": "root_input_rejected",
                        "received_root_capture": msg.ts,
                        "last_accepted_root_capture": self.odom.ts if self.odom else None,
                        "received_root_position": list(msg.position),
                        "received_root_orientation": list(msg.orientation),
                        "root_innovation": self.root_innovation,
                        "encoder_capture": self.capture_clock.capture,
                    }
                    self.latch_fault(self.root_reason)
                return
            if self.odom is not None and msg.ts <= self.odom.ts:
                return
            self.odom, self.odom_at = msg, t_now
            self.root_reason = None

    def on_joint_capture(self, msg: JointState, t_now: float) -> None:
        """Preserve capture stamps locally; ConnectionSource still owns joint feedback."""
        with self.lock:
            self.capture_clock.observe(msg.ts, t_now)

    def on_imu_capture(self, msg: Imu, t_now: float) -> None:
        with self.lock:
            if self.config.root_source != "pointlio" or self.fault_reason:
                return
            try:
                if self.config.pelvis_frame and msg.frame_id != self.config.pelvis_frame:
                    raise ValueError("Estimated root validation requires pelvis-frame gyro")
                self.gyro_history.add(msg)
            except ValueError as error:
                self.root_reason = str(error)
                if self.state_seen:
                    self.latch_fault(self.root_reason)

    def _root_problem(self, now: float) -> str | None:
        if self.odom is None or not 0 <= now - self.odom_at < self.config.root_timeout:
            return "Global root pose expired; fallback has not been qualified"
        if self.config.root_source == "pointlio":
            age = self.capture_clock.age(self.odom.ts, now)
            if age is None:
                return "Waiting for encoder capture clock to validate estimated root age"
            if age > self.config.root_timeout:
                return f"Estimated root capture expired ({age * 1000:.1f} ms); restart and realign"
            if age < -self.config.root_future_tolerance:
                return "Estimated root capture is ahead of encoder clock; check timestamp domains"
        return None

    def on_twist_command(self, command: Twist, t_now: float) -> None:
        with self.lock:
            values = finite(
                np.array([command.linear.x, command.linear.y, command.angular.z]),
                (3,),
                "velocity command",
            )
            if self.config.variant == "local" and self.learned is None:
                if values.any():
                    self.reason = (
                        "Holosoma Local live walking reference generation is not available yet"
                    )
                return
            if self.phase != "control" or self.dry_run or self.fault_reason:
                self.command[:] = 0
                if values.any() and not self.fault_reason:
                    self.reason = "Activate live control before driving"
                return
            if self.mode == "three_point" and self.tracking_paused:
                self.reason = "Tracking paused; L3 recalibrates, or select walk to retain the held wrist targets"
                self.command[:] = 0
                return
            moving = bool(values.any())
            if self.kitchen and (
                reason := self.kitchen.check_drive(moving, t_now, self.config.command_timeout)
            ):
                self.reason = reason
                self.command[:] = 0
                return
            if moving and self.mode != "three_point":
                # A completed aisle walk can leave a sparse hold in Walk mode.
                # Explicit manual takeover starts a fresh plan at the measured pose.
                resume_planner = self.learned is not None and (
                    not self.learned_active
                    or (
                        self.global_reference is not None
                        and not (self.kitchen and self.kitchen.carry)
                    )
                )
                if (self.mode != "walk" or resume_planner) and not self.set_mode("walk"):
                    return
            self.command = self.config.bounded_drive(values)
            self.command_at = t_now
            if moving:
                self.reason = None

    def on_three_point_pose(self, pose: PoseStamped, t_now: float) -> None:
        with self.lock:
            self.points.pose(pose, t_now)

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
                self.reason = "Five-point body control needs qualified torso and ankle tracking; use L3 for three-point"
            elif buttons.left_thumbstick and not self.last_buttons & (
                1 << Buttons.BITS["left_thumbstick"]
            ):
                self.set_mode(
                    "hold"
                    if self.mode == "three_point" and not self.tracking_paused
                    else "three_point"
                )
            elif buttons.right_thumbstick and not self.last_buttons & (
                1 << Buttons.BITS["right_thumbstick"]
            ):
                self.set_mode("hold" if self.mode == "walk" else "walk")
            self.last_buttons = buttons.data

    def list_motion_clips(self) -> list[str]:
        """List configured dense references without activating or changing the task."""
        return sorted(p.stem for p in self.config.motion_directory.glob("*.npz"))

    def play_motion_clip(self, name: Annotated[str, ChoicesFrom("list_motion_clips")]) -> bool:
        """Start a new aligned episode from a listed motion's initial pose."""
        return self._play_motion_clip(name, continuation=False)

    def continue_motion_clip(self, name: Annotated[str, ChoicesFrom("list_motion_clips")]) -> bool:
        """Continue a completed dense hold without resetting history or alignment.

        The next clip must start at the held reference pose with zero velocity.
        Callers remain responsible for physical arrival and contact conditions.
        """
        return self._play_motion_clip(name, continuation=True)

    def _play_motion_clip(self, name: str, *, continuation: bool) -> bool:
        with self.lock:
            if self.phase != "control" or self.dry_run or self.fault_reason or self.tracker is None:
                self.reason = "Activate live control before playing a motion"
                return False
            if name not in self.list_motion_clips():
                raise ValueError("Choose a listed motion")
            reference = self.tracker.load_reference(self.config.motion_directory / f"{name}.npz")
            if continuation:
                previous = self.reference
                if (
                    previous is None
                    or self.mode != "hold"
                    or self.global_reference is not None
                    or self.world_trajectory is not None
                    or self.clip_name is None
                    or self.last_reference_frame != previous.terminal_frame
                ):
                    self.reason = "Continuation requires a completed dense motion hold"
                    return False
                end = previous.terminal_frame
                angle = (
                    Rotation.from_quat(previous.anchor_quat_w(end), scalar_first=True).inv()
                    * Rotation.from_quat(reference.anchor_quat_w(0), scalar_first=True)
                ).magnitude()
                if (
                    np.max(np.abs(previous.joint_pos(end) - reference.joint_pos(0))) > 1e-5
                    or angle > 1e-5
                    or np.max(np.abs(reference.joint_vel(0))) > 1e-5
                    or (
                        self.config.variant != "local"
                        and np.linalg.norm(previous.anchor_pos_w(end) - reference.anchor_pos_w(0))
                        > 1e-5
                    )
                ):
                    self.reason = (
                        "Continuation must match the held joint/anchor pose and start at rest"
                    )
                    return False
            difference = float(np.max(np.abs(reference.joint_pos(0) - self.current_q)))
            # Continuing the same reference does not introduce a new joint
            # tracking error. The entry guard applies to newly aligned episodes.
            if not continuation and difference > self.config.clip_entry_tolerance:
                self.reason = f"Motion start differs by {difference:.3f} rad; entry limit {self.config.clip_entry_tolerance:.3f}. Align the initial pose in the evaluator."
                return False
            self._end_learned_motion()
            self._cancel_program("Operator started a motion clip")
            self.reference = reference
            self.global_reference = None
            self.world_trajectory = None
            self.command[:] = 0
            self.tracking_paused = False
            self.frame = 0
            self.last_reference_frame = 0
            self.clip_name = name
            self.mode = "clip"
            self.reason = None
            if not continuation:
                self.started_at = None
                self.tracker.reset()
            return True

    def compute(
        self, state: CoordinatorState
    ) -> JointCommandOutput | list[JointCommandOutput] | None:
        with self.lock:
            # Inputs can arrive after TickLoop timestamps its state and before
            # this lock is acquired. Age the locked inputs at consumption time;
            # retain state.t_now/dt for reference integration and recorded state.
            observed_now = time.perf_counter()
            if not self.active or self.fault_reason or self.tracker is None:
                return None
            try:
                if not self.connection.ready_for_control():
                    if self.state_seen:
                        raise G1ControlError("G1 feedback expired")
                    return None
                self.current_q = finite(
                    np.array([state.joints.joint_positions[n] for n in G1_JOINT_NAMES]),
                    (29,),
                    "joint positions",
                )
                dq = np.array([state.joints.joint_velocities[n] for n in G1_JOINT_NAMES])
                check_joint_velocities(dq.tolist(), JOINT_VELOCITY_LIMIT)
                imu = state.sensors.readings[f"{self.config.source}/imu"]
                quat = quaternion(
                    np.array([imu[k] for k in ("qw", "qx", "qy", "qz")]), "IMU orientation"
                )
                gyro = finite(
                    np.array([imu[k] for k in ("gx", "gy", "gz")]), (3,), "body angular velocity"
                )
                root = None
                if self.config.variant != "local":
                    problem = self._root_problem(observed_now)
                    if problem is not None:
                        if self.state_seen:
                            raise G1ControlError(problem)
                        self.root_reason = f"Waiting for valid {self.config.root_source} pelvis odometry: {problem}"
                        return None
                    odom = self.odom
                    assert odom is not None
                    quat = quaternion(
                        np.array(
                            [
                                odom.orientation.w,
                                odom.orientation.x,
                                odom.orientation.y,
                                odom.orientation.z,
                            ]
                        ),
                        "root orientation",
                    )
                    rotation = Rotation.from_quat(quat, scalar_first=True)
                    root = RootState(
                        finite(np.array([odom.x, odom.y, odom.z]), (3,), "root position"),
                        finite(
                            rotation.apply([odom.vx, odom.vy, odom.vz]), (3,), "world root velocity"
                        ),
                    )
                    if self.config.root_source == "pointlio":
                        # The scan pose is older than proprioception. Integrate
                        # captured gyro for the policy's current orientation;
                        # retain the original pose age and world linear velocity.
                        quat = self.gyro_history.orientation(odom).as_quat(scalar_first=True)
                self.state_seen = True
                self.current_root, self.current_quat = root, quat.copy()
                self.last_tick = state.t_now
                if (
                    self.kitchen
                    and self.execution
                    and self.execution.running
                    and self.kitchen.tins.execution is self.execution
                    and (transfer := self.kitchen.tins.transfer)
                ):
                    gripper = self.grippers[transfer.tin.hand]
                    self.kitchen.tins.commanded_finger_m = gripper.commanded_m
                    self.kitchen.tins.measured_finger_m = state.joints.joint_positions.get(
                        gripper.joint
                    )
                # A contact may have arrived after the tick was timestamped.
                # Check it at consumption, as for joint and root feedback.
                walk_command = self._walk_command(observed_now)
                self._advance_program(observed_now)
                target = self.current_q.copy()
                policy_output = False
                self.pd_reparameterization = None
                velocities = efforts = np.zeros(29)
                kp, kd = self.kp, self.kd
                if self.phase == "unarmed":
                    self.hold_q = target.copy()
                elif self.phase == "initializing":
                    if self.ramp_at is None:
                        self.ramp_at = state.t_now
                        self.ramp_start = self.current_q.copy()
                    u = (
                        1.0
                        if self.ramp_seconds == 0
                        else min(1.0, max(0.0, (state.t_now - self.ramp_at) / self.ramp_seconds))
                    )
                    alpha = u**3 * (10 + u * (-15 + 6 * u))
                    target = self.ramp_start + alpha * (self.default_q - self.ramp_start)
                    self.hold_q = target.copy()
                    if u == 1:
                        self.phase = "control"
                        self.reference = ReferenceMotion(
                            joint_pos=self.default_q[None].copy(),
                            joint_vel=np.zeros((1, 29)),
                            anchor_quat_w=quat[None].copy(),
                            fps=CONTROL_RATE,
                            anchor_pos_w=root.position[None].copy() if root is not None else None,
                        )
                elif not self.dry_run:
                    assert self.reference is not None
                    if self.started_at is None:
                        self.started_at = state.t_now
                    started = time.perf_counter()
                    sparse, keypoints = None, None
                    if self.learned_active:
                        assert self.learned is not None
                        if self.mode == "three_point" and not self.tracking_paused:
                            if (
                                not self.points.fresh(observed_now)
                                or not 0 <= observed_now - self.buttons_at <= THREE_POINT_TIMEOUT
                            ):
                                self.tracking_paused = True
                                self.reason = "Tracking lost; stopping locomotion and holding wrist targets. L3 recalibrates."
                            else:
                                self.learned.set_wrists(*self.points.targets())
                        drive = (
                            self.command
                            if self.mode in ("walk", "three_point")
                            and not self.tracking_paused
                            and 0 <= observed_now - self.command_at < self.config.command_timeout
                            else np.zeros(3)
                        )
                        if not drive.any() and self.command.any():
                            self.command[:] = 0
                            if not self.tracking_paused:
                                self.reason = "Drive input expired; stopping learned locomotion"
                        if self.global_reference is not None:
                            assert self.kitchen is not None
                            # Keep grasp feedback live during idle and settling.
                            drive = (
                                self.kitchen.drive(self.global_reference, drive, state.dt)
                                if self.kitchen.carry
                                else np.zeros(3)
                            )
                        offsets = self.tracker.native.lookahead_offsets
                        planner_drive = (
                            self.global_reference.carry_planner_command(drive)
                            if self.global_reference is not None
                            else drive
                        )
                        window = self.learned.step(
                            planner_drive, horizon=max(offsets), now=state.t_now
                        )
                        if self.global_reference is not None:
                            assert self.kinematics is not None and root is not None
                            keypoints = self.kinematics.world(self.current_q, root.position, quat)
                            sparse = self.global_reference.follow_lower_body(
                                [
                                    self.kinematics.world(
                                        window[i, 7:], window[i, :3], window[i, 3:7]
                                    )
                                    for i in offsets
                                ],
                                drive,
                                offsets,
                            )
                        if self._arm_return is not None:
                            frame = self.learned.frame - 1
                            if self._arm_return.remaining(frame) > 0:
                                self._arm_return.apply_reference(window[:, 7:], frame)
                            else:
                                self._arm_return = None
                        velocity = np.zeros_like(window[:, 7:])
                        velocity[:-1] = np.diff(window[:, 7:], axis=0) * CONTROL_RATE
                        self.reference = ReferenceMotion(
                            joint_pos=window[:, 7:],
                            joint_vel=velocity,
                            anchor_quat_w=window[:, 3:7],
                            anchor_pos_w=window[:, :3] if root is not None else None,
                            fps=CONTROL_RATE,
                        )
                        self.frame = 0
                    elif self.world_trajectory is not None:
                        assert self.global_reference is not None
                        assert self.kinematics is not None and root is not None
                        self.trajectory_elapsed = max(0.0, state.t_now - self.trajectory_started_at)
                        sparse = self.world_trajectory.window(
                            self.trajectory_elapsed, self.tracker.native.lookahead_offsets
                        )
                        # Stop and takeover continue from the executed pose.
                        self.global_reference.set_world_three_point(
                            sparse.positions[0, [4, 5, 1]],
                            sparse.orientations[0, [4, 5, 1]],
                        )
                        keypoints = self.kinematics.world(self.current_q, root.position, quat)
                    elif self.global_reference is not None:
                        assert self.kinematics is not None and root is not None
                        if self.mode == "three_point" and not self.tracking_paused:
                            if (
                                not self.points.fresh(observed_now)
                                or not 0 <= observed_now - self.buttons_at <= THREE_POINT_TIMEOUT
                            ):
                                self.tracking_paused = True
                                self.command[:] = 0
                                self.reason = f"{self.points.reason or 'Controller buttons timed out'}; holding last targets. L3 recalibrates."
                            else:
                                positions, orientations = self.points.targets()
                                self.global_reference.set_three_point(
                                    positions.reshape(3, 3).astype(np.float64),
                                    orientations.reshape(3, 4).astype(np.float64),
                                )
                        drive = self.command.copy()
                        if (
                            self.mode not in ("walk", "three_point")
                            or self.tracking_paused
                            or not 0 <= observed_now - self.command_at < self.config.command_timeout
                        ):
                            if drive.any() and not self.tracking_paused:
                                self.reason = "Drive input expired; holding planar reference"
                            drive[:] = 0
                            self.command[:] = 0
                        keypoints = self.kinematics.world(self.current_q, root.position, quat)
                        stance = None
                        carrying = False
                        if self.mode == "walk" and self.kitchen:
                            if walk_command is not None:
                                drive = walk_command
                            carrying = self.kitchen.carry is not None
                            stance = keypoints if carrying or self.kitchen.unloaded else None
                            drive = self.kitchen.drive(self.global_reference, drive, state.dt)
                        sparse = self.global_reference.drive(
                            drive,
                            state.dt,
                            self.tracker.native.lookahead_offsets,
                            stance=stance,
                            carrying=carrying,
                        )
                    self.tracker.set_reference(self.reference, self.frame, sparse=sparse)
                    self.last_reference_frame = self.frame
                    command = self.tracker.step(
                        self.current_q,
                        dq,
                        quat,
                        gyro,
                        elapsed_seconds=state.t_now - self.started_at,
                        root=root,
                        keypoints=keypoints,
                    )
                    self.inference_ms = (time.perf_counter() - started) * 1000
                    target, velocities, efforts, kp, kd = (
                        command.q,
                        command.dq,
                        command.tau,
                        command.kp,
                        command.kd,
                    )
                    policy_output = True
                    if self.mode == "clip":
                        self.frame = min(self.frame + 1, self.reference.terminal_frame)
                        if self.frame == self.reference.terminal_frame:
                            self.mode = "hold"
                if not self.connection.ready_for_control():
                    raise G1ControlError("G1 feedback expired during inference")
                if policy_output:
                    native_target, native_velocity, native_effort = target, velocities, efforts
                    target, velocities, efforts = bounded_pd_command(
                        target,
                        velocities,
                        kp,
                        kd,
                        efforts,
                        self.position_bounds,
                        self.velocity_bounds,
                        self.effort_bounds,
                    )
                    self.pd_reparameterization = {
                        "joints": [
                            G1_JOINT_NAMES[i]
                            for i in np.flatnonzero(
                                (target != native_target)
                                | (velocities != native_velocity)
                                | (efforts != native_effort)
                            )
                        ],
                        "max_added_feedforward_nm": float(np.max(np.abs(efforts - native_effort))),
                        "max_velocity_target_change_rad_s": float(
                            np.max(np.abs(velocities - native_velocity))
                        ),
                    }
                else:
                    target = np.clip(
                        self.hold_q if self.dry_run else target, self.lower, self.upper
                    )
                if self.learned is not None and policy_output:
                    self._last_sparse_command = (
                        MotorTargets(target, velocities, efforts, kp, kd)
                        if self.global_reference is not None
                        else None
                    )
                    if self.learned_active and self._arm_return is not None:
                        self._arm_return.apply_command(
                            self.learned.frame - 1, target, velocities, efforts
                        )
                self.last_targets = finite(target, (29,), "motor target").tolist()
                self.last_control_state = state
                body_command = JointCommandOutput(
                    joint_names=list(G1_JOINT_NAMES),
                    positions=self.last_targets,
                    velocities=velocities.tolist(),
                    efforts=efforts.tolist(),
                    stiffness=kp.tolist(),
                    damping=kd.tolist(),
                    mode=ControlMode.SERVO_POSITION,
                )
                if not self.grippers:
                    return body_command
                commands = [body_command]
                for gripper in self.grippers:
                    if self.can_command_gripper(gripper.name):
                        commands.append(gripper.command(self.gripper_calibration))
                return commands
            except Exception as error:
                self.fault_diagnostics = {
                    "variant": self.config.variant,
                    "reference_mode": self.mode,
                    "frame": self.frame,
                    "tick_dt_ms": state.dt * 1000,
                    "inference_ms": self.inference_ms,
                    "feedback_age_ms": {
                        port: age * 1000 for port, age in self.connection.reading_ages().items()
                    },
                    "root_age_ms": (observed_now - self.odom_at) * 1000
                    if self.odom is not None
                    else None,
                    "root_capture_age_ms": self._root_capture_age_ms(observed_now),
                    "root_innovation": self.root_innovation,
                    "last_targets": self.last_targets,
                    "command_velocity": self.command.tolist(),
                    "reference_generation": self.learned.status(state.t_now)
                    if self.learned_active and self.learned is not None
                    else None,
                }
                logger.exception("Holosoma control fault", **self.fault_diagnostics)
                self.latch_fault(str(error))
                return None

    def _root_capture_age_ms(self, now: float) -> float | None:
        age = self.capture_clock.age(self.odom.ts, now) if self.odom is not None else None
        return None if age is None else age * 1000

    def status(self) -> dict[str, Any]:
        with self.lock:
            world_errors = None
            world_reference = None
            measured = None
            actual = None
            if self.current_root is not None and self.kinematics is not None:
                actual = self.kinematics.world(
                    self.current_q, self.current_root.position, self.current_quat
                )
                measured = {
                    "frame_id": self.odom.frame_id if self.odom else None,
                    "pelvis_position": self.current_root.position.tolist(),
                    "pelvis_orientation_wxyz": self.current_quat.tolist(),
                    "keypoint_positions": actual.positions.tolist(),
                    "keypoint_orientations_wxyz": actual.orientations.tolist(),
                    "root_source": self.config.root_source,
                }
            anchor = None
            if self.global_reference is not None and actual is not None:
                anchor = self.global_reference.position.tolist()
                world_reference = self.global_reference.describe(
                    actual, self.odom.frame_id if self.odom else None
                )
                world_errors = world_reference["tracking_errors"]
            elif self.learned_active and self.reference is not None and actual is not None:
                anchor = self.reference.anchor_pos_w(self.last_reference_frame).tolist()
            return {
                "control_state": self.phase,
                "armed": self.phase == "control",
                "arming": self.phase == "initializing",
                "reference_mode": self.mode,
                "dry_run": self.dry_run,
                "fault_reason": self.fault_reason,
                "reason": self.fault_reason or self.root_reason or self.reason,
                "tracker": f"holosoma_{self.config.variant}",
                "manual_locomotion": "sonic"
                if self.learned
                else "procedural"
                if self.config.variant != "local"
                else None,
                "inference_ms": self.inference_ms,
                "pd_reparameterization": self.pd_reparameterization,
                "clip": self.clip_name,
                "frame": self.frame,
                "tracking_paused": self.tracking_paused,
                "arm_return_remaining_s": self._arm_return.remaining(max(0, self.learned.frame - 1))
                if self._arm_return is not None and self.learned_active and self.learned is not None
                else 0.0,
                "three_point": self.points.status(time.perf_counter()),
                "reference_generation": self.learned.status(
                    time.perf_counter(),
                    world_frame=self.odom.frame_id if self.odom and self.current_root else None,
                )
                if self.learned_active and self.learned is not None
                else None,
                "world_reference": world_reference,
                "world_observation": measured,
                "tote_execution": self.execution.status(time.perf_counter())
                if self.execution and isinstance(self.execution.program, ToteProgram)
                else None,
                "reference_anchor": anchor,
                "torso_reference": (
                    "prescribed world-frame task target; not measured body tracking"
                    if self.reference_origin == "world_targets"
                    else "prescribed robot FK at calibration, moved by drive input"
                )
                if self.global_reference
                else None,
                "world_trajectory": {
                    "frame_id": self.odom.frame_id if self.odom else None,
                    "reference_mode": "five_point"
                    if isinstance(self.world_trajectory, FivePointTrajectory)
                    else "three_point",
                    "duration_s": self.world_trajectory.duration,
                    "elapsed_s": min(self.trajectory_elapsed, self.world_trajectory.duration),
                    "reference_state": "holding_endpoint"
                    if self.trajectory_elapsed >= self.world_trajectory.duration
                    else "advancing",
                    "tracking_errors": world_errors,
                }
                if self.world_trajectory
                else None,
                "command_velocity": self.command.tolist(),
                "command_limits": [
                    self.config.max_forward_speed,
                    self.config.max_lateral_speed,
                    self.config.max_yaw_speed,
                ],
                "command_age_ms": (time.perf_counter() - self.command_at) * 1000
                if np.isfinite(self.command_at)
                else None,
                "fault_diagnostics": self.fault_diagnostics,
                "root_source": self.config.root_source if self.config.variant != "local" else None,
                "root_alignment_source": self.config.root_alignment_source
                if self.config.variant != "local"
                else None,
                "root_capture_age_ms": self._root_capture_age_ms(time.perf_counter()),
                "root_innovation": self.root_innovation,
                "root_orientation_capture_time_s": self.gyro_history.latest_capture
                if self.config.root_source == "pointlio"
                else (self.odom.ts if self.odom is not None else None),
                "root_frame": self.odom.frame_id if self.odom is not None else None,
                "root_capture_time_s": self.odom.ts if self.odom is not None else None,
                "root_receipt_age_ms": (time.perf_counter() - self.odom_at) * 1000
                if self.odom is not None
                else None,
                "capabilities": {
                    "finite_tote_program": self.config.simulation
                    and self.config.variant == "global_mocap"
                    and len(self.grippers) == 2,
                    "dense_reference": True,
                    "three_point": self.config.variant != "local" or self.learned is not None,
                    "body_tracking": False,
                    "walk_while_tracking": self.config.variant != "local"
                    or self.learned is not None,
                    "world_targets": self.config.variant != "local",
                    "root_pose_fallback": False,
                },
            }


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> G1HolosomaTask:
    config = HolosomaConfig(**cfg.params)
    grippers = {name: connections[name] for name in config.gripper_sources or ()}
    return G1HolosomaTask(cfg.name, config, connections[config.source], cfg.priority, grippers)
