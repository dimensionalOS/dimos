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

"""Read-only status and fault reports sampled while holding the control task lock."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import numpy as np

from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory
from dimos.robot.unitree.g1.tote_program import ToteProgram

if TYPE_CHECKING:
    from dimos.control.task import CoordinatorState
    from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
    from dimos.msgs.nav_msgs.Odometry import Odometry


def rejected_root(
    task: G1HolosomaTask, msg: Odometry, received: float, checked: float
) -> dict[str, Any]:
    """Keep capture skew separate from time waiting on the other callbacks."""
    clock = task.localization.clock
    age = clock.age(msg.ts, checked)
    return {
        "kind": "root_input_rejected",
        "received_root_capture": msg.ts,
        "last_accepted_root_capture": task.localization.odom.ts if task.localization.odom else None,
        "received_root_position": list(msg.position),
        "received_root_orientation": list(msg.orientation),
        "root_innovation": task.localization.innovation,
        "encoder_capture": clock.capture,
        "root_minus_encoder_ms": (msg.ts - clock.capture) * 1000
        if clock.capture is not None
        else None,
        "root_minus_encoder_receipt_ms": (received - clock.received) * 1000
        if clock.capture is not None
        else None,
        "root_buffered_ms": (checked - received) * 1000,
        "rejected_capture_age_ms": age * 1000 if age is not None else None,
        "gyro_capture": task.localization.gyro.latest_capture,
    }


def control_fault(
    task: G1HolosomaTask, state: CoordinatorState, observed_now: float
) -> dict[str, Any]:
    return {
        "variant": task.config.variant,
        "reference_mode": task.mode,
        "frame": task.frame,
        "tick_dt_ms": state.dt * 1000,
        "inference_ms": task.inference_ms,
        "feedback_age_ms": {
            port: age * 1000 for port, age in task.connection.reading_ages().items()
        },
        "root_age_ms": (observed_now - task.localization.received_at) * 1000
        if task.localization.odom is not None
        else None,
        "root_capture_age_ms": _root_capture_age_ms(task, observed_now),
        "root_innovation": task.localization.innovation,
        "last_targets": task.last_targets,
        "command_velocity": task.command.tolist(),
        "reference_generation": task.learned.status(state.t_now)
        if task.learned_active and task.learned is not None
        else None,
    }


def _root_capture_age_ms(task: G1HolosomaTask, now: float) -> float | None:
    age = (
        task.localization.clock.age(task.localization.odom.ts, now)
        if task.localization.odom is not None
        else None
    )
    return None if age is None else age * 1000


def status(task: G1HolosomaTask, now: float) -> dict[str, Any]:
    world_errors = None
    world_reference = None
    measured = None
    actual = None
    if task.current_root is not None and task.kinematics is not None:
        actual = task.kinematics.world(
            task.current_q, task.current_root.position, task.current_quat
        )
        measured = {
            "frame_id": task.localization.odom.frame_id if task.localization.odom else None,
            "pelvis_position": task.current_root.position.tolist(),
            "pelvis_orientation_wxyz": task.current_quat.tolist(),
            "keypoint_positions": actual.positions.tolist(),
            "keypoint_orientations_wxyz": actual.orientations.tolist(),
            "root_source": task.config.root_source,
        }
    anchor = None
    if task.global_reference is not None and actual is not None:
        anchor = task.global_reference.position.tolist()
        world_reference = task.global_reference.describe(
            actual, task.localization.odom.frame_id if task.localization.odom else None
        )
        world_errors = world_reference["tracking_errors"]
    elif task.learned_active and task.reference is not None and actual is not None:
        anchor = task.reference.anchor_pos_w(task.last_reference_frame).tolist()
    preview = task.preview
    stand = preview.stand if preview else None
    return {
        "control_state": task.phase,
        "simulation": task.config.simulation,
        "commissioning": preview.mode if preview else None,
        "motor_output_enabled": task.can_command(),
        "preview": {
            "stage": "fault" if task.fault_reason else stand.stage,
            "direct_activation": preview.mode == "operator",
            "activation_pending": preview.start_policy,
            "posture_steps": stand.steps,
            "posture_step": min(stand.step, stand.steps),
            "policy_output_enabled": task.can_command() and stand.blend_step is not None,
            "engagement_blocked": preview.engagement_blocked(now),
            "samples": preview.samples,
            "checking_ownership": preview.checking,
            "max_target_error_rad": preview.max_target_error_rad,
            "max_effort_fraction": preview.max_effort_fraction,
            "rejection": preview.reason,
            "activation_blocked": preview.blocked(now) if task.dry_run else None,
        }
        if preview and stand
        else None,
        "armed": task.phase == "control",
        "arming": task.phase == "initializing",
        "reference_mode": task.mode,
        "dry_run": task.dry_run,
        "fault_reason": task.fault_reason,
        "reason": task.fault_reason
        or task.localization.reason
        or task.reason
        or (preview.reason or preview.blocked(now) if preview and task.dry_run else None),
        "tracker": f"holosoma_{task.config.variant}",
        "inference_backend": task.config.backend,
        "manual_locomotion": None
        if preview and not task.learned
        else "sonic"
        if task.learned
        else "procedural"
        if task.config.variant != "local"
        else None,
        "inference_ms": task.inference_ms,
        "pd_reparameterization": task.pd_reparameterization,
        "clip": task.clip_name,
        "frame": task.frame,
        "tracking_paused": task.tracking_paused,
        "arm_return_remaining_s": task._arm_return.remaining(max(0, task.learned.frame - 1))
        if task._arm_return is not None and task.learned_active and task.learned is not None
        else 0.0,
        "three_point": task.points.status(now),
        "reference_generation": task.learned.status(
            now,
            world_frame=task.localization.odom.frame_id
            if task.localization.odom and task.current_root
            else None,
        )
        if task.learned_active and task.learned is not None
        else None,
        "world_reference": world_reference,
        "world_observation": measured,
        "tote_execution": task.execution.status(now)
        if task.execution and isinstance(task.execution.program, ToteProgram)
        else None,
        "reference_anchor": anchor,
        "torso_reference": (
            "prescribed world-frame task target; not measured body tracking"
            if task.reference_origin == "world_targets"
            else "prescribed robot FK at calibration, moved by drive input"
        )
        if task.global_reference
        else None,
        "world_trajectory": {
            "frame_id": task.localization.odom.frame_id if task.localization.odom else None,
            "reference_mode": "five_point"
            if isinstance(task.world_trajectory, FivePointTrajectory)
            else "three_point",
            "duration_s": task.world_trajectory.duration,
            "elapsed_s": min(task.trajectory_elapsed, task.world_trajectory.duration),
            "reference_state": "holding_endpoint"
            if task.trajectory_elapsed >= task.world_trajectory.duration
            else "advancing",
            "tracking_errors": world_errors,
        }
        if task.world_trajectory
        else None,
        "command_velocity": task.command.tolist(),
        "command_limits": [
            task.config.max_forward_speed,
            task.config.max_lateral_speed,
            task.config.max_yaw_speed,
        ],
        "command_age_ms": (now - task.command_at) * 1000 if np.isfinite(task.command_at) else None,
        "fault_diagnostics": task.fault_diagnostics,
        "root_source": task.config.root_source if task.config.variant != "local" else None,
        "root_alignment_source": task.config.root_alignment_source
        if task.config.variant != "local"
        else None,
        "root_capture_age_ms": _root_capture_age_ms(task, now),
        "root_innovation": task.localization.innovation,
        "root_orientation_capture_time_s": task.localization.gyro.latest_capture
        if task.config.root_source != "simulator_truth"
        else (task.localization.odom.ts if task.localization.odom is not None else None),
        "root_frame": task.localization.odom.frame_id
        if task.localization.odom is not None
        else None,
        "root_capture_time_s": task.localization.odom.ts
        if task.localization.odom is not None
        else None,
        "root_pending_time_s": task.localization.pending[0].ts
        if task.localization.pending
        else None,
        "deferred_roots": task.localization.deferred,
        "max_gyro_lag_ms": task.localization.max_gyro_lag_s * 1000,
        "root_receipt_age_ms": (now - task.localization.received_at) * 1000
        if task.localization.odom is not None
        else None,
        "capabilities": {
            "finite_tote_program": task.config.simulation
            and task.config.variant == "global_mocap"
            and len(task.grippers) == 2,
            "dense_reference": True,
            "three_point": task.config.variant != "local" or task.learned is not None,
            "body_tracking": False,
            "walk_while_tracking": task.config.variant != "local" or task.learned is not None,
            "world_targets": task.config.variant != "local",
            "root_pose_fallback": False,
        },
    }
