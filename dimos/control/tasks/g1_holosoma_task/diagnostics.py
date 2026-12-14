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

from dimos.control.holosoma.reference import FivePointTrajectory
from dimos.robot.unitree.g1.tote_program import ToteProgram

if TYPE_CHECKING:
    from dimos.control.task import CoordinatorState
    from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
    from dimos.msgs.nav_msgs.Odometry import Odometry


def rejected_root(task: G1HolosomaTask, msg: Odometry) -> dict[str, Any]:
    return {
        "kind": "root_input_rejected",
        "received_root_capture": msg.ts,
        "last_accepted_root_capture": task.odom.ts if task.odom else None,
        "received_root_position": list(msg.position),
        "received_root_orientation": list(msg.orientation),
        "root_innovation": task.root_innovation,
        "encoder_capture": task.capture_clock.capture,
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
        "root_age_ms": (observed_now - task.odom_at) * 1000 if task.odom is not None else None,
        "root_capture_age_ms": _root_capture_age_ms(task, observed_now),
        "root_innovation": task.root_innovation,
        "last_targets": task.last_targets,
        "command_velocity": task.command.tolist(),
        "reference_generation": task.learned.status(state.t_now)
        if task.learned_active and task.learned is not None
        else None,
    }


def _root_capture_age_ms(task: G1HolosomaTask, now: float) -> float | None:
    age = task.capture_clock.age(task.odom.ts, now) if task.odom is not None else None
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
            "frame_id": task.odom.frame_id if task.odom else None,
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
            actual, task.odom.frame_id if task.odom else None
        )
        world_errors = world_reference["tracking_errors"]
    elif task.learned_active and task.reference is not None and actual is not None:
        anchor = task.reference.anchor_pos_w(task.last_reference_frame).tolist()
    return {
        "control_state": task.phase,
        "armed": task.phase == "control",
        "arming": task.phase == "initializing",
        "reference_mode": task.mode,
        "dry_run": task.dry_run,
        "fault_reason": task.fault_reason,
        "reason": task.fault_reason or task.root_reason or task.reason,
        "tracker": f"holosoma_{task.config.variant}",
        "manual_locomotion": "sonic"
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
            world_frame=task.odom.frame_id if task.odom and task.current_root else None,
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
            "frame_id": task.odom.frame_id if task.odom else None,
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
        "root_innovation": task.root_innovation,
        "root_orientation_capture_time_s": task.gyro_history.latest_capture
        if task.config.root_source == "pointlio"
        else (task.odom.ts if task.odom is not None else None),
        "root_frame": task.odom.frame_id if task.odom is not None else None,
        "root_capture_time_s": task.odom.ts if task.odom is not None else None,
        "root_receipt_age_ms": (now - task.odom_at) * 1000 if task.odom is not None else None,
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
