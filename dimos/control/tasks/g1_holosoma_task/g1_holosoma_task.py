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
from dimos.control.holosoma.reference import ArmReturn, GlobalReference
from dimos.control.holosoma.stand import StandRamp
from dimos.control.sonic.sonic_pipeline import DEFAULT_HEIGHT
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.control.tasks.g1_holosoma_task import diagnostics
from dimos.control.tasks.g1_holosoma_task.config import HolosomaConfig as HolosomaConfig
from dimos.control.tasks.g1_holosoma_task.localization import RootFeedback
from dimos.core.introspection.module.info import ChoicesFrom
from dimos.hardware.end_effectors.unitree.dex1.gripper_target import GripperTarget
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.commissioning import StandPreview
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import (
    JOINT_VELOCITY_LIMIT,
    G1ControlError,
    check_joint_velocities,
)
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions, WorkArea
from dimos.robot.unitree.g1.kitchen_walk import AisleWalk, WalkPhase
from dimos.robot.unitree.g1.kitchen_workspace import TaskFrame
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution, ReferenceUpdate
from dimos.robot.unitree.g1.motion_stream import LearnedMotionStream
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory, WorldTrajectory
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.robot.unitree.g1.tote_artifact import load_tote_candidate
from dimos.robot.unitree.g1.tote_execution import prepare_transfer
from dimos.robot.unitree.g1.tote_program import ToteProgram
from dimos.robot.unitree.g1.workspace import WorkspaceEstimate
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action, ActionContext, ActionResult
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.three_point import THREE_POINT_TIMEOUT, ThreePointReference
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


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
            KitchenActions(
                config.tote_action_bundle,
                config.model_directory,
                surveyed=config.surveyed_workspace,
            )
            if config.interactive_kitchen
            else None
        )
        self.lock = threading.RLock()
        self.active = False
        self.phase = "stopped"
        self.mode = "hold"
        self.fault_reason: str | None = None
        self.reason: str | None = None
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
        self._arm_return: ArmReturn | None = None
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
        self.localization = RootFeedback(config)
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
        self.preview = (
            StandPreview(
                config.commissioning,
                self.connection.ready_for_control,
                self.localization.problem,
                self.effort_bounds[:, 1],
                self.position_bounds,
            )
            if config.commissioning
            else None
        )

    @property
    def control_rate_hz(self) -> float:
        return self.config.tick_rate

    def start(self) -> bool:
        with self.lock:
            if self.fault_reason:
                raise G1ControlError(self.fault_reason)
            if self.active:
                return False
            if not self.config.simulation and self.preview is None:
                raise G1ControlError(
                    "Select feedback-only or supported-stand commissioning with measured localization"
                )
            setup_models(self.config.model_directory, variants=[self.config.variant], check=True)
            self.tracker = Tracker(
                model_path(self.config.variant, self.config.model_directory),
                self.config.variant,
                backend=self.config.backend,
            )
            order = [self.tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
            self.default_q = np.asarray(self.tracker.contract.default_joint_pos)[order]
            if self.preview:
                self.preview.stand = StandRamp(self.default_q)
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
                    self.config.reference_planner_path, cpu_simulation=self.config.simulation
                )
                if not self.config.simulation:
                    self.learned.warm_up(
                        np.r_[0.0, 0.0, DEFAULT_HEIGHT, 1.0, 0.0, 0.0, 0.0, self.default_q]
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

    def previewing_drive(self) -> bool:
        """Only the writer-free onboard deployment may publish candidate PD frames."""
        return (
            self.config.commissioning == "shadow"
            and self.learned is not None
            and self.dry_run
            and self.phase == "control"
            and self.active
            and self.state_seen
            and self.fault_reason is None
        )

    def can_command(self) -> bool:
        with self.lock:
            if not self.config.simulation and (
                self.config.commissioning not in ("supported_stand", "operator")
                or self.dry_run
                or self.phase not in ("initializing", "control")
            ):
                return False
            return self.active and self.state_seen and self.fault_reason is None

    def latch_fault(self, reason: str) -> None:
        with self.lock:
            self._cancel_program(reason)
            if self.global_reference:
                self.global_reference.clear_drive()
            self.fault_reason = self.fault_reason or reason
            if self.preview:
                self.preview.reset(self.fault_reason)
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
            if self.preview:
                if not self.dry_run or self.phase != "unarmed":
                    self.reason = "Disarm before requesting another preview"
                    return False
                if duration < 3.0:
                    raise ValueError("Commissioning requires at least a three-second ramp")
                self.preview.reset()
                self.reason = None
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
            if self.preview:
                duration = (
                    self.config.default_ramp_seconds if ramp_seconds is None else ramp_seconds
                )
                direct = self.preview.mode == "operator" and self.phase == "unarmed"
                self.reason = self.preview.activate(
                    duration,
                    armed=self.dry_run
                    and (direct or self.phase == "control")
                    and self.fault_reason is None,
                    measured=self.current_q,
                )
                if self.reason:
                    return False
                self.preview.start_policy = direct
                self.phase = "control"
                self.dry_run = False
                self.reason = None
                return True
            if not self.connection.ready_for_control() or not self.arm(ramp_seconds):
                return False
            self.dry_run = False
            return True

    def engage_policy(self) -> bool:
        """Switch the supported hold to stationary tracking on a second operator action."""
        with self.lock:
            if not self.preview or not self.can_command() or not self.preview.engage():
                return False
            self.reason = None
            return True

    def disarm(self) -> bool:
        with self.lock:
            if self.fault_reason:
                return False
            if self.preview:
                self.preview.reset()
                if not self.dry_run:
                    self.latch_fault("Supported stand disarmed. Restart before reactivation")
                    return True
            self.phase = "unarmed"
            self.hold_q = self.current_q.copy()
            self.stop_motion()
            return True

    def set_dry_run(self, enabled: bool) -> None:
        with self.lock:
            if self.preview and not enabled:
                raise G1ControlError("Use operator Activate after the standing preview")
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
            if self.preview and (self.preview.start_policy or self.preview.checking):
                self.preview.reset("Operator cancelled activation")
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

    def _drive_enabled(self) -> bool:
        if self.preview is None:
            return True
        if self.previewing_drive():
            return True
        return (
            self.config.commissioning == "operator"
            and self.preview.stand is not None
            and self.preview.stand.stage == "tracking"
            and self.can_command()
        )

    def list_modes(self) -> list[str]:
        """List modes implemented by this checkpoint's reference generator."""
        if self.preview:
            return ["hold", "walk"] if self._drive_enabled() else ["hold"]
        return (
            ["hold"]
            if self.config.variant == "local" and self.learned is None
            else ["hold", "walk", "three_point"]
        )

    def set_mode(self, mode: Annotated[str, ChoicesFrom("list_modes")]) -> bool:
        return self._select_mode(mode)

    def _select_mode(self, mode: str, *, aisle_walk: bool = False) -> bool:
        with self.lock:
            if self.preview and mode != "hold" and not self._drive_enabled():
                self.reason = "Complete standing activation and engage the policy before walking"
                return False
            if mode not in self.list_modes():
                self.reason = "This mode needs a supported reference generator; Local currently requires dense references"
                return False
            if (
                self.phase != "control"
                or (self.dry_run and not self.previewing_drive())
                or self.fault_reason
            ):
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
                or self.localization.problem(now) is not None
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
            if self.current_root is None or self.localization.problem(now) is not None:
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
                self._arm_return = ArmReturn.from_pose(self.current_q, self._last_sparse_command)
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
            if self.preview:
                return []
            return [self.localization.odom.frame_id] if self.localization.odom is not None else []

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
            if self.preview:
                self.reason = "World targets are disabled during commissioning"
                return False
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
                or self.localization.odom is None
                or not self.connection.ready_for_control()
                or self.localization.problem(now) is not None
            ):
                self.reason = "Need fresh joint feedback and world pelvis pose"
                return False
            if frame_id != self.localization.odom.frame_id:
                self.reason = f"Resolve world targets into {self.localization.odom.frame_id!r}; got {frame_id!r}"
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
                or self.localization.odom is None
                or self.localization.odom.frame_id != frame_id
                or self.localization.problem(now) is not None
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
        if self.config.root_source != "simulator_truth":
            # An arbitrary manually supplied object pose bypasses the selected
            # measurement contract. Workspace transfers use contextual skills.
            return []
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
            or self.localization.odom is None
            or self.localization.problem(time.perf_counter()) is not None
            or not all(g.connection.ready_for_control() for g in self.grippers)
        ):
            raise ValueError(
                "Interaction requires active GlobalMocap simulation and fresh body/both grippers"
            )

    def _require_program_entry(self, frame_id: str) -> None:
        self._require_program_control()
        if self.execution is not None and self.execution.state == "running":
            raise ValueError("A program is already running. Cancel it before starting another.")
        if self.localization.odom is None or frame_id != self.localization.odom.frame_id:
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
            if self.preview or not self.grippers:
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
            if self.preview or self.fault_reason or not self.active:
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
            if self.kitchen is not None and self.config.root_source == "simulator_truth":
                root = self.current_root.position if self.current_root else None
                # Dispatch stamps t_now before the coordinator and task locks.
                # Subtracting the wall age here from that earlier timestamp
                # would count queue time twice and reorder fresh contacts.
                self.kitchen.observe_frame(message, time.perf_counter(), time.time(), root)

    def on_workspace_estimate(self, message: WorkspaceEstimate, t_now: float) -> None:
        with self.lock:
            if self.config.surveyed_workspace and self.kitchen:
                if message.frame_id != self.config.root_frame:
                    self.kitchen.totes.invalidate("Load estimate and pelvis have different frames")
                    return
                self.kitchen.totes.observe_estimate(message, time.perf_counter(), time.time())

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
            context = self.kitchen.context(
                time.perf_counter(),
                self.current_root.position if self.current_root else np.zeros(3),
                self.current_quat,
                reason,
            )
            if self.config.surveyed_workspace:
                return self.kitchen.surveyed_context(
                    context,
                    self.current_root.position if self.current_root else None,
                    self.config.root_frame,
                )
            return context

    def start_action(self, action: Action, revision: str) -> ActionResult:
        """Bind an offered action to the active policy."""
        with self.lock:
            self.action_context().resolve(action, revision)
            return self._dispatch_action(action)

    def _dispatch_action(self, action: Action, *, visit_id: str | None = None) -> ActionResult:
        assert self.kitchen and self.kinematics and self.current_root and self.localization.odom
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
            execution = self._begin_program(program, self.localization.odom.frame_id, owner.digest)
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
            self._receive_root(msg, t_now, t_now)

    def _posture_only(self) -> bool:
        return (
            self.preview is not None
            and self.preview.mode == "operator"
            and self.preview.stand is not None
            and self.preview.stand.stage == "aligning"
            and not self.dry_run
        )

    def _receive_root(self, msg: Odometry, received: float, t_now: float) -> None:
        if self.fault_reason:
            return
        try:
            self.localization.receive(msg, received, t_now)
        except ValueError as error:
            self.localization.reason = str(error)
            if self.state_seen and not self._posture_only():
                self.fault_diagnostics = diagnostics.rejected_root(self, msg, received, t_now)
                self.latch_fault(self.localization.reason)
                logger.error("Holosoma rejected root", reason=str(error), **self.fault_diagnostics)
            return

    def on_joint_capture(self, msg: JointState, t_now: float) -> None:
        """Preserve capture stamps locally; ConnectionSource still owns joint feedback."""
        with self.lock:
            self.localization.clock.observe(msg.ts, t_now)
            self._flush_pending_root(t_now)

    def _flush_pending_root(self, now: float) -> None:
        if not self.fault_reason and (next_pose := self.localization.ready()):
            self._receive_root(*next_pose, now)

    def on_imu_capture(self, msg: Imu, t_now: float) -> None:
        with self.lock:
            if self.config.root_source == "simulator_truth" or self.fault_reason:
                return
            try:
                self.localization.add_gyro(msg)
                self._flush_pending_root(t_now)
            except ValueError as error:
                self.localization.reason = str(error)
                if self.state_seen:
                    self.latch_fault(self.localization.reason)

    def on_twist_command(self, command: Twist, t_now: float) -> None:
        with self.lock:
            if not self._drive_enabled():
                self.command[:] = 0
                if command.linear.x or command.linear.y or command.angular.z:
                    self.reason = "Driving is disabled during commissioning"
                return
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
            if (
                self.phase != "control"
                or (self.dry_run and not self.previewing_drive())
                or self.fault_reason
            ):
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
            if buttons.all_face_buttons:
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
        if self.preview:
            return []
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

    def _body_command(
        self, velocities: FloatArray, efforts: FloatArray, kp: FloatArray, kd: FloatArray
    ) -> JointCommandOutput:
        return JointCommandOutput(
            joint_names=list(G1_JOINT_NAMES),
            positions=self.last_targets,
            velocities=velocities.tolist(),
            efforts=efforts.tolist(),
            stiffness=kp.tolist(),
            damping=kd.tolist(),
            mode=ControlMode.MOTOR_COMMAND,
        )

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
                pelvis_imu = quat
                gyro = finite(
                    np.array([imu[k] for k in ("gx", "gy", "gz")]), (3,), "body angular velocity"
                )
                # Initialize from measured joints before consuming GlobalMocap inputs.
                if self._posture_only():
                    assert self.preview is not None and self.preview.stand is not None
                    self.last_tick = state.t_now
                    self.last_control_state = state
                    safe = self.preview.command(
                        self.preview.stand.hold,
                        observed_now,
                        self.current_q,
                        None,
                        pelvis_imu,
                        gyro,
                        dq,
                        0.0,
                    )
                    self.last_targets = finite(safe.q, (29,), "motor target").tolist()
                    return self._body_command(safe.dq, safe.tau, safe.kp, safe.kd)
                root = None
                if self.config.variant != "local":
                    problem = self.localization.problem(observed_now)
                    if problem is not None:
                        if self.state_seen:
                            raise G1ControlError(problem)
                        self.localization.reason = f"Waiting for valid {self.config.root_source} pelvis odometry: {problem}"
                        return None
                    root, quat = self.localization.sample()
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
                # Keep the operator's preflight warm without arming, taking
                # ownership, publishing commands or scheduling activation.
                preparing = self.phase == "unarmed" and self.config.commissioning == "operator"
                if preparing and self.reference is None:
                    assert root is not None
                    self.reference = ReferenceMotion(
                        joint_pos=self.default_q[None].copy(),
                        joint_vel=np.zeros((1, 29)),
                        anchor_quat_w=quat[None].copy(),
                        fps=CONTROL_RATE,
                        anchor_pos_w=root.position[None].copy(),
                    )
                if self.phase == "unarmed" and not preparing:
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
                elif not self.dry_run or self.preview is not None:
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
                self.last_control_state = state
                if self.preview and (policy_output or not self.dry_run):
                    if (
                        not policy_output
                        or self.mode not in self.list_modes()
                        or self.global_reference
                        or self.world_trajectory
                    ):
                        raise G1ControlError(
                            "Reference unavailable in the current activation stage"
                        )
                    assert root is not None
                    safe = self.preview.command(
                        MotorTargets(target, velocities, efforts, kp, kd),
                        observed_now,
                        self.current_q,
                        root,
                        pelvis_imu if self.config.commissioning == "operator" else quat,
                        gyro,
                        dq,
                        self.inference_ms,
                    )
                    target, velocities, efforts = safe.q, safe.dq, safe.tau
                    kp, kd = safe.kp, safe.kd
                self.last_targets = finite(target, (29,), "motor target").tolist()
                if (
                    self.preview
                    and self.dry_run
                    and not (policy_output and self.previewing_drive())
                ):
                    return None
                body_command = self._body_command(velocities, efforts, kp, kd)
                if not self.grippers:
                    return body_command
                commands = [body_command]
                for gripper in self.grippers:
                    if self.can_command_gripper(gripper.name):
                        commands.append(gripper.command(self.gripper_calibration))
                return commands
            except Exception as error:
                self.fault_diagnostics = diagnostics.control_fault(self, state, observed_now)
                logger.exception("Holosoma control fault", **self.fault_diagnostics)
                self.latch_fault(str(error))
                return None

    def status(self) -> dict[str, Any]:
        with self.lock:
            return diagnostics.status(self, time.perf_counter())


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> G1HolosomaTask:
    config = HolosomaConfig(**cfg.params)
    grippers = {name: connections[name] for name in config.gripper_sources or ()}
    return G1HolosomaTask(cfg.name, config, connections[config.source], cfg.priority, grippers)
