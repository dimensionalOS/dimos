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

"""Modular v2 tote delivery skills: GraspTote -> WalkWithTote -> SetDownTote (DEC-225).

Replaces the monolithic 40-second end-to-end visuomotor ``Carry`` skill with three clean,
reusable components over the exact same 10 Hz ``SkillAction -> SkillChunkExecutor`` seam:

  1. ``GraspTote`` (~5-7 s standing manipulation): visually approach any loaded tote, hook
     both WestGrip/EastGrip rims, lift clear of the source desk, and tuck to canonical
     carry posture with zero walking.
  2. ``WalkWithTotePolicy`` (100% deployable closed-loop nav/heading + zero-lag IMU gimbal
     leveling controller over frozen SONIC): walks any distance/angle to an arbitrary
     destination standoff ``(goal_xy_m, dest_yaw_rad, dest_standoff_m)`` with zero
     privileged access and zero camera inference (``will_infer() -> False``).
  3. ``SetDownTote`` (~4-5 s standing manipulation): starting from any destination standoff
     holding a tucked loaded tote, visually align over ``goal_xy_m``, lower smoothly to
     support, release the rims cleanly, and withdraw with zero contact.

``ComposedDeliverTotePolicy`` composes all three seamlessly behind a single ``SkillPolicy``
for zero-reset end-to-end delivery (and exposes each individual subskill via
``goal.metadata["subskill"]`` without modifying ``dimos/robot/unitree/g1/`` per DEC-220).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import FloatArray
from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
)
from examples.g1_skills.carry_teacher import (
    CarryTeacherConfig,
    PrivilegedCarryTeacher,
    _level_grips_to_pelvis,
    _pelvis_yaw_world,
    _rim_quats_pelvis,
    _wrap_angle,
)
from examples.g1_skills.harness import PrivilegedSnapshot

WalkPhase = Literal["back_up", "turn_to_travel", "walk_to_standoff", "align_yaw", "settle"]
SetDownPhase = Literal["align_dest", "lower_dest", "release", "withdraw_up"]


@dataclass(frozen=True)
class WalkWithToteConfig:
    """Purely onboard closed-loop tote transport & IMU gimbal stabilization parameters."""

    # Rim grasp orientation matching GraspTote & SetDownTote handoffs.
    pinch_yaw_deg: float = 12.0
    pinch_pitch_deg: float = 66.0
    pinch_roll_deg: float = 18.0
    # Feedforward nose-up pitch trim (deg) compensating wrist elastic sag under a 6-bottle load.
    level_feedforward_deg: float = 3.0
    level_kp_wrist: float = 0.35
    level_max_deg: float = 10.0
    close_opening: float = 0.0
    # Canonical tucked carry pose in level pelvis frame.
    carry_tuck_x_m: float = 0.345
    carry_grip_z_pelvis_m: float = 0.235
    carry_grip_z_max_m: float = 0.295
    carry_pitch_torso_rad: float = 0.06
    handoff_blend_s: float = 0.60
    handoff_hold_s: float = 0.55
    # General room-agnostic navigation geometry.
    default_back_clear_m: float = 0.38
    default_dest_standoff_m: float = 0.425
    default_dest_yaw_rad: float = 0.0
    default_dest_height_m: float = 0.777
    nominal_pelvis_z_m: float = 0.775
    held_tote_offset_z_m: float = 0.092
    dest_clearance_z_m: float = 0.090
    # Closed-loop SONIC velocity steering gains & deadband clearances (above loaded-carry deadband).
    back_speed_mps: float = 0.28
    min_back_step_mps: float = 0.24
    max_turn_rate_radps: float = 0.42
    min_turn_rate_radps: float = 0.28
    max_walk_vx_mps: float = 0.30
    max_walk_vy_mps: float = 0.16
    min_walk_step_mps: float = 0.22
    min_lat_step_mps: float = 0.14
    transition_settle_s: float = 0.35
    final_settle_s: float = 0.50
    walk_kp_x: float = 1.25
    walk_kp_y: float = 1.15
    walk_kp_yaw: float = 1.15
    walk_pos_tol_m: float = 0.046
    standoff_fwd_band_m: tuple[float, float] = (-0.048, 0.036)
    walk_yaw_tol_rad: float = 0.085
    # Soft common-mode transport grip PI (no differential windup).
    kp_servo: float = 0.30 * 0.45
    ki_servo: float = 1.75 * 0.20
    servo_band_m: float = 0.095
    max_servo_corr_m: float = 0.095
    dt_decision_s: float = 0.10


class WalkWithTotePolicy:
    """Strictly deployable onboard controller walking a held tote to any desk standoff.

    Uses ONLY ``proprio.pelvis_pos``, ``proprio.pelvis_quat_wxyz``, ``proprio.grips``,
    ``proprio.wrist_quat``, and ``goal.metadata`` (``goal_xy_m`` / ``dest_standoff_pose``).
    Never reads cameras or simulator privileged state (``will_infer() -> False``).
    """

    def __init__(self, config: WalkWithToteConfig | None = None) -> None:
        self.config = config or WalkWithToteConfig()
        self._goal: SkillGoal | None = None
        self._phase: WalkPhase = "back_up"
        self._phase_time: float = 0.0
        self._total_time: float = 0.0
        self._settled_steps: int = 0
        self._start_pelvis_xy: FloatArray = np.zeros(2, dtype=np.float64)
        self._start_yaw: float = math.pi
        self._back_clear_m: float = self.config.default_back_clear_m
        self._goal_xy_world: FloatArray = np.array([1.253, 0.520], dtype=np.float64)
        self._dest_yaw: float = self.config.default_dest_yaw_rad
        self._dest_standoff_xy: FloatArray = np.array([0.828, 0.520], dtype=np.float64)
        self._dest_height_m: float = self.config.default_dest_height_m
        self._start_grips: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._start_quats: FloatArray = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (2, 1))
        self._carry_grips: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._clamped_half_span_m: float = 0.140
        self._clamped_dz_asym_m: float = 0.0
        self._handoff_yaw: float = 0.0
        self._common_integral_err: FloatArray = np.zeros(3, dtype=np.float64)
        self._level_cmd_deg: float = self.config.level_feedforward_deg
        self._start_pitch: float = self.config.carry_pitch_torso_rad

    @property
    def phase(self) -> WalkPhase:
        return self._phase

    def will_infer(self) -> bool:
        """Purely proprioceptive + odometry controller; never needs camera rendering."""
        return False

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        cfg = self.config
        self._goal = goal
        self._phase_time = 0.0
        self._total_time = 0.0
        self._settled_steps = 0
        self._common_integral_err = np.zeros(3, dtype=np.float64)
        self._level_cmd_deg = cfg.level_feedforward_deg

        p_pos = (
            np.asarray(proprio.pelvis_pos, dtype=np.float64)
            if proprio.pelvis_pos is not None and np.isfinite(proprio.pelvis_pos).all()
            else np.array([-0.152, 0.520, cfg.nominal_pelvis_z_m], dtype=np.float64)
        )
        p_quat = (
            np.asarray(proprio.pelvis_quat_wxyz, dtype=np.float64)
            if proprio.pelvis_quat_wxyz is not None and np.isfinite(proprio.pelvis_quat_wxyz).all()
            else np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        )
        self._start_pelvis_xy = p_pos[:2].copy()
        self._start_yaw = _pelvis_yaw_world(p_quat)
        self._start_pitch = float(proprio.torso_pitch)

        meta = goal.metadata or {}
        raw_goal = meta.get("goal_xy_m", (1.253, 0.520))
        self._goal_xy_world = np.array([float(raw_goal[0]), float(raw_goal[1])], dtype=np.float64)
        standoff_m = float(meta.get("dest_standoff_m", cfg.default_dest_standoff_m))
        self._dest_height_m = float(meta.get("dest_height_m", cfg.default_dest_height_m))

        raw_standoff = meta.get("dest_standoff_pose")
        if raw_standoff is not None and len(raw_standoff) >= 3:
            self._dest_standoff_xy = np.array(
                [float(raw_standoff[0]), float(raw_standoff[1])], dtype=np.float64
            )
            self._dest_yaw = float(raw_standoff[2])
        else:
            self._dest_yaw = float(meta.get("dest_yaw_rad", cfg.default_dest_yaw_rad))
            dest_fwd = np.array(
                [math.cos(self._dest_yaw), math.sin(self._dest_yaw)], dtype=np.float64
            )
            self._dest_standoff_xy = self._goal_xy_world - standoff_m * dest_fwd

        self._back_clear_m = float(meta.get("back_clear_m", cfg.default_back_clear_m))
        # Preserve rigid-body clamped grip span, tote yaw, wrist orientation, and height asymmetry at handoff
        # so WalkWithTote never twists or pries a jaw off a rotated wide-pose tote rim.
        self._start_grips = np.asarray(proprio.grips, dtype=np.float64).copy()
        self._start_quats = np.asarray(proprio.wrist_quat, dtype=np.float64).copy()
        diff_xy = self._start_grips[0, :2] - self._start_grips[1, :2]
        measured_half_span = 0.5 * float(np.linalg.norm(diff_xy))
        self._clamped_half_span_m = float(np.clip(measured_half_span, 0.134, 0.152))
        self._handoff_yaw = float(
            np.clip(math.atan2(-float(diff_xy[0]), max(0.10, float(diff_xy[1]))), -0.24, 0.24)
        )
        self._clamped_dz_asym_m = float(
            np.clip(0.5 * (self._start_grips[0, 2] - self._start_grips[1, 2]), -0.016, 0.016)
        )
        needed_z = float(
            np.clip(
                (self._dest_height_m + cfg.dest_clearance_z_m - cfg.nominal_pelvis_z_m)
                + cfg.held_tote_offset_z_m,
                cfg.carry_grip_z_pelvis_m,
                cfg.carry_grip_z_max_m,
            )
        )
        dx_half = -self._clamped_half_span_m * math.sin(self._handoff_yaw)
        dy_half = self._clamped_half_span_m * math.cos(self._handoff_yaw)
        self._carry_grips = np.array(
            [
                [cfg.carry_tuck_x_m + dx_half, +dy_half, needed_z + self._clamped_dz_asym_m],
                [cfg.carry_tuck_x_m - dx_half, -dy_half, needed_z - self._clamped_dz_asym_m],
            ],
            dtype=np.float64,
        )
        self._phase = "back_up" if self._back_clear_m > 0.03 else "turn_to_travel"

    def _enter_phase(self, phase: WalkPhase) -> None:
        self._phase = phase
        self._phase_time = 0.0
        self._settled_steps = 0

    def _apply_common_servo(self, desired: FloatArray, measured: FloatArray) -> FloatArray:
        cfg = self.config
        mid_des = 0.5 * (desired[0] + desired[1])
        mid_meas = 0.5 * (measured[0] + measured[1])
        err = np.clip(mid_des - mid_meas, -cfg.servo_band_m, cfg.servo_band_m)
        limit = cfg.max_servo_corr_m / max(cfg.ki_servo, 1e-6)
        self._common_integral_err = np.clip(
            self._common_integral_err + err * cfg.dt_decision_s, -limit, limit
        )
        corr = np.clip(
            cfg.kp_servo * err + cfg.ki_servo * self._common_integral_err,
            -cfg.max_servo_corr_m,
            cfg.max_servo_corr_m,
        )
        return np.vstack([corr, corr])

    def _update_onboard_level_deg(
        self, proprio: SkillProprioception, pelvis_quat_wxyz: FloatArray
    ) -> float:
        """Purely onboard wrist-pitch compliance leveling using joint encoders + pelvis IMU."""
        cfg = self.config
        pel_rot = Rotation.from_quat(pelvis_quat_wxyz, scalar_first=True)
        pel_yaw = _pelvis_yaw_world(pelvis_quat_wxyz)
        # Level-heading rotation of measured wrists: compare actual forward pitch against pinch_pitch_deg.
        world_to_level = Rotation.from_euler("z", -pel_yaw)
        pitch_errs: list[float] = []
        for idx, s in enumerate((-1.0, 1.0)):
            w_rot_level = world_to_level * pel_rot * Rotation.from_quat(
                proprio.wrist_quat[idx], scalar_first=True
            )
            # Undo nominal yaw/roll of oblique rim grip to read pure world-level pitch angle.
            # Nominal local +X axis (finger pointing direction) has z = -sin(pinch_pitch_deg).
            nom_base = Rotation.from_euler("z", self._handoff_yaw) * Rotation.from_euler(
                "ZYX", [-s * cfg.pinch_yaw_deg, cfg.pinch_pitch_deg, s * cfg.pinch_roll_deg], degrees=True
            )
            delta = w_rot_level * nom_base.inv()
            euler_y = float(delta.as_euler("YXZ", degrees=True)[0])
            # Positive euler_y means wrist pitched nose-down -> command positive level_deg (nose-up).
            pitch_errs.append(euler_y)
        sag_deg = 0.5 * (pitch_errs[0] + pitch_errs[1])
        target = float(
            np.clip(
                cfg.level_feedforward_deg + cfg.level_kp_wrist * sag_deg,
                -4.0,
                cfg.level_max_deg,
            )
        )
        step = float(np.clip(target - self._level_cmd_deg, -1.5, 1.5))
        self._level_cmd_deg = float(np.clip(self._level_cmd_deg + step, -4.0, cfg.level_max_deg))
        return self._level_cmd_deg

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        # Strictly deployable: ignore sensors and simulator privileged state completely.
        _ = (sensors, privileged)
        if self._goal is None:
            raise RuntimeError("WalkWithTotePolicy.reset must be called before act")

        cfg = self.config
        self._phase_time += cfg.dt_decision_s
        self._total_time += cfg.dt_decision_s

        if proprio.pelvis_pos is None or proprio.pelvis_quat_wxyz is None:
            raise RuntimeError("WalkWithTotePolicy requires onboard pelvis_pos and pelvis_quat_wxyz")
        pelvis_pos = np.asarray(proprio.pelvis_pos, dtype=np.float64)
        pelvis_quat = np.asarray(proprio.pelvis_quat_wxyz, dtype=np.float64)
        pelvis_yaw = _pelvis_yaw_world(pelvis_quat)

        # Smoothly blend grips AND SLERP wrist orientations from GraspTote handoff into carry pose.
        blend = min(1.0, self._total_time / max(cfg.handoff_blend_s, 1e-6))
        carry_lvl = _level_grips_to_pelvis(self._carry_grips, pelvis_quat)
        target_grips = self._start_grips + blend * (carry_lvl - self._start_grips)
        cmd_grips = target_grips + self._apply_common_servo(target_grips, proprio.grips)
        lvl_deg = self._update_onboard_level_deg(proprio, pelvis_quat)
        target_quats = _rim_quats_pelvis(
            self._handoff_yaw,
            cfg.pinch_yaw_deg,
            cfg.pinch_pitch_deg,
            cfg.pinch_roll_deg,
            level_deg=lvl_deg,
            pelvis_quat_wxyz=pelvis_quat,
        )
        if blend < 1.0:
            quats = np.zeros((2, 4), dtype=np.float64)
            for idx_q in range(2):
                r0 = Rotation.from_quat(self._start_quats[idx_q], scalar_first=True)
                r1 = Rotation.from_quat(target_quats[idx_q], scalar_first=True)
                rv = (r1 * r0.inv()).as_rotvec()
                quats[idx_q] = (Rotation.from_rotvec(blend * rv) * r0).as_quat(scalar_first=True)
        else:
            quats = target_quats
        torso_pitch = self._start_pitch + blend * (cfg.carry_pitch_torso_rad - self._start_pitch)
        drive = np.zeros(3, dtype=np.float64)
        done = False

        # Keep feet planted during initial handoff blend so the tote settles cleanly before walking.
        if self._total_time < cfg.handoff_hold_s:
            return SkillAction.from_grips(
                grips=cmd_grips,
                wrist_quat=quats,
                openings=(cfg.close_opening, cfg.close_opening),
                pitch=float(torso_pitch),
                yaw=0.0,
                drive=drive,
                done=False,
            )

        # Compute general 2D vector to destination standoff.
        to_standoff = self._dest_standoff_xy - pelvis_pos[:2]
        dist_standoff = float(np.linalg.norm(to_standoff))
        travel_yaw = (
            float(math.atan2(float(to_standoff[1]), float(to_standoff[0])))
            if dist_standoff > 0.30
            else self._dest_yaw
        )

        if self._phase == "back_up":
            start_fwd = np.array(
                [math.cos(self._start_yaw), math.sin(self._start_yaw)], dtype=np.float64
            )
            start_left = np.array([-start_fwd[1], start_fwd[0]], dtype=np.float64)
            backed_m = -float(np.dot(pelvis_pos[:2] - self._start_pelvis_xy, start_fwd))
            rem_back = self._back_clear_m - backed_m
            lat_err = float(np.dot(self._dest_standoff_xy - pelvis_pos[:2], start_left))
            yaw_err = _wrap_angle(self._start_yaw - pelvis_yaw)
            vx = -float(np.clip(cfg.walk_kp_x * rem_back, 0.0, cfg.back_speed_mps))
            if rem_back > 0.04 and abs(vx) < cfg.min_back_step_mps:
                vx = -cfg.min_back_step_mps
            vy = float(np.clip(cfg.walk_kp_y * lat_err, -0.08, 0.08))
            wz = float(np.clip(cfg.walk_kp_yaw * yaw_err, -0.25, 0.25))
            drive = np.array([vx, vy, wz], dtype=np.float64)
            if rem_back <= 0.04 or self._phase_time >= 4.0:
                self._enter_phase("turn_to_travel")

        elif self._phase == "turn_to_travel":
            yaw_err = _wrap_angle(travel_yaw - pelvis_yaw)
            if self._phase_time <= cfg.transition_settle_s:
                drive = np.zeros(3, dtype=np.float64)
            else:
                if abs(yaw_err) > 2.6:
                    wz = -cfg.max_turn_rate_radps
                else:
                    wz = float(
                        np.clip(
                            cfg.walk_kp_yaw * yaw_err,
                            -cfg.max_turn_rate_radps,
                            cfg.max_turn_rate_radps,
                        )
                    )
                    if abs(yaw_err) > 0.12 and abs(wz) < cfg.min_turn_rate_radps:
                        wz = math.copysign(cfg.min_turn_rate_radps, yaw_err)
                drive = np.array([0.0, 0.0, wz], dtype=np.float64)
            if abs(yaw_err) <= 0.12:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= 10.0 + cfg.transition_settle_s:
                self._enter_phase("walk_to_standoff")

        elif self._phase == "walk_to_standoff":
            c, s = math.cos(pelvis_yaw), math.sin(pelvis_yaw)
            err_x_p = c * float(to_standoff[0]) + s * float(to_standoff[1])
            err_y_p = -s * float(to_standoff[0]) + c * float(to_standoff[1])

            # Track travel_yaw across long rooms, switching smoothly to dest_yaw near the desk.
            desired_yaw = self._dest_yaw if dist_standoff <= 0.85 else travel_yaw
            yaw_err = _wrap_angle(desired_yaw - pelvis_yaw)

            # Project position error into destination-desk frame to guard against bumping the desk.
            dest_fwd = np.array([math.cos(self._dest_yaw), math.sin(self._dest_yaw)], dtype=np.float64)
            dest_left = np.array([-dest_fwd[1], dest_fwd[0]], dtype=np.float64)
            rel_dest = pelvis_pos[:2] - self._dest_standoff_xy
            fwd_offset = float(np.dot(rel_dest, dest_fwd))
            lat_offset = float(np.dot(rel_dest, dest_left))
            in_fwd_band = cfg.standoff_fwd_band_m[0] <= fwd_offset <= cfg.standoff_fwd_band_m[1]

            near_desk = dist_standoff < 0.25
            vx_cap = 0.18 if near_desk else cfg.max_walk_vx_mps
            min_vx = 0.16 if near_desk else cfg.min_walk_step_mps
            vx = float(np.clip(cfg.walk_kp_x * err_x_p, -vx_cap, vx_cap))
            vy = float(np.clip(cfg.walk_kp_y * err_y_p, -cfg.max_walk_vy_mps, cfg.max_walk_vy_mps))
            wz = float(np.clip(cfg.walk_kp_yaw * yaw_err, -0.35, 0.35))
            if abs(err_x_p) > cfg.walk_pos_tol_m and abs(vx) < min_vx:
                vx = math.copysign(min_vx, err_x_p)
            if abs(err_y_p) <= cfg.walk_pos_tol_m:
                vy = 0.0
            elif abs(vy) < cfg.min_lat_step_mps:
                vy = math.copysign(cfg.min_lat_step_mps, err_y_p)

            # Never push further forward past the destination desk guard band when facing dest.
            if abs(_wrap_angle(self._dest_yaw - pelvis_yaw)) < 0.6:
                if in_fwd_band:
                    vx = 0.0
                elif fwd_offset > cfg.standoff_fwd_band_m[1]:
                    vx = min(0.0, vx)

            if self._phase_time <= cfg.transition_settle_s:
                drive = np.zeros(3, dtype=np.float64)
                self._settled_steps = 0
            elif (
                in_fwd_band
                and abs(lat_offset) <= cfg.walk_pos_tol_m
                and abs(_wrap_angle(self._dest_yaw - pelvis_yaw)) <= cfg.walk_yaw_tol_rad
            ):
                drive = np.zeros(3, dtype=np.float64)
                self._settled_steps += 1
            elif in_fwd_band and abs(lat_offset) <= cfg.walk_pos_tol_m:
                # Arrived in XY; rotate smoothly in place to dest_yaw.
                drive = np.array([0.0, 0.0, wz], dtype=np.float64)
                self._settled_steps = 0
            else:
                drive = np.array([vx, vy, wz], dtype=np.float64)
                self._settled_steps = 0

            # Timeout scales generously with room distance (minimum 16 s).
            max_walk_s = max(16.0, dist_standoff / 0.10 + 12.0)
            if self._settled_steps >= 3:
                self._enter_phase("settle")
            elif self._phase_time >= max_walk_s + cfg.transition_settle_s:
                self._enter_phase("align_yaw")

        elif self._phase == "align_yaw":
            yaw_err = _wrap_angle(self._dest_yaw - pelvis_yaw)
            if abs(yaw_err) <= cfg.walk_yaw_tol_rad:
                drive = np.zeros(3, dtype=np.float64)
                self._settled_steps += 1
            else:
                wz = float(
                    np.clip(
                        cfg.walk_kp_yaw * yaw_err,
                        -cfg.max_turn_rate_radps,
                        cfg.max_turn_rate_radps,
                    )
                )
                if abs(wz) < cfg.min_turn_rate_radps:
                    wz = math.copysign(cfg.min_turn_rate_radps, yaw_err)
                drive = np.array([0.0, 0.0, wz], dtype=np.float64)
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= 5.0:
                self._enter_phase("settle")

        else:  # settle
            drive = np.zeros(3, dtype=np.float64)
            if self._phase_time + 1e-6 >= cfg.final_settle_s:
                done = True

        return SkillAction.from_grips(
            grips=cmd_grips,
            wrist_quat=quats,
            openings=(cfg.close_opening, cfg.close_opening),
            pitch=float(torso_pitch),
            yaw=0.0,
            drive=drive,
            done=done,
        )


class PrivilegedGraspToteTeacher(PrivilegedCarryTeacher):
    """Standing short-horizon (~5-7 s) privileged teacher for ``GraspTote``.

    Reuses the proven oblique opposing rim grasp and lift-tuck phases from
    ``PrivilegedCarryTeacher``, emitting ``done=True`` once the loaded 6-bottle tote is
    lifted clear of the source desk and settled cleanly in canonical carry posture.
    Never commands base walking velocity (``drive == 0``).
    """

    def __init__(
        self,
        config: CarryTeacherConfig | None = None,
        *,
        hold_tucked_s: float = 0.40,
    ) -> None:
        super().__init__(config)
        self.hold_tucked_s = float(hold_tucked_s)
        self._tuck_hold_time: float = 0.0

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        super().reset(goal, proprio)
        self._tuck_hold_time = 0.0

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if self._phase == "back_up":
            # Hold tucked carry posture steady for hold_tucked_s with zero walking, then finish.
            assert isinstance(privileged, PrivilegedSnapshot)
            cfg = self.config
            self._tuck_hold_time += cfg.dt_decision_s
            carry_pel = _level_grips_to_pelvis(self._carry_grips, privileged.pelvis_quat_wxyz)
            cmd_grips = carry_pel + self._apply_common_servo(
                carry_pel, proprio.grips, integrate=True, kp_scale=0.45, ki_scale=0.20
            )
            lvl = self._update_tote_pitch_level(privileged, scale=1.0)
            quats = _rim_quats_pelvis(
                0.0,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                level_deg=lvl,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            done = self._tuck_hold_time + 1e-6 >= self.hold_tucked_s
            return SkillAction.from_grips(
                grips=cmd_grips,
                wrist_quat=quats,
                openings=(cfg.close_opening, cfg.close_opening),
                pitch=cfg.carry_pitch_torso_rad,
                yaw=0.0,
                drive=np.zeros(3, dtype=np.float64),
                done=done,
            )

        action = super().act(proprio, sensors=sensors, privileged=privileged)
        # Ensure GraspTote never emits any base drive even on the lift_tuck -> back_up transition tick.
        if float(np.linalg.norm(action.drive)) > 1e-9:
            return SkillAction(
                wrists=action.wrists,
                wrist_quat=action.wrist_quat,
                openings=action.openings,
                pitch=action.pitch,
                yaw=action.yaw,
                drive=np.zeros(3, dtype=np.float64),
                done=action.done,
            )
        return action


class PrivilegedSetDownToteTeacher(PrivilegedCarryTeacher):
    """Standing short-horizon (~4-5 s) privileged teacher for ``SetDownTote``.

    Starts at any destination desk standoff holding a tucked loaded tote (either from
    isolated standoff staging or directly handed off from ``WalkWithTotePolicy``),
    aligns the tote precisely over ``goal.metadata["goal_xy_m"]``, lowers to physical desk
    support, releases cleanly, and withdraws vertically with zero contact.
    """

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        super().reset(goal, proprio)
        self._lock_clamped_carry_grips(proprio, tote_yaw=0.0)
        self._held_tote_offset = np.array(
            [0.0, 0.0, self.config.pinch_height_m], dtype=np.float64
        )
        self._offset_initialized = False
        self._enter_phase("align_dest", proprio, reset_integral=True)

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if isinstance(privileged, PrivilegedSnapshot) and not self._offset_initialized:
            live_mid = 0.5 * (proprio.grips[0] + proprio.grips[1])
            self._held_tote_offset = np.asarray(
                live_mid - privileged.tote.pos_pelvis, dtype=np.float64
            )
            self._offset_initialized = True
        action = super().act(proprio, sensors=sensors, privileged=privileged)
        if float(np.linalg.norm(action.drive)) > 1e-9:
            return SkillAction(
                wrists=action.wrists,
                wrist_quat=action.wrist_quat,
                openings=action.openings,
                pitch=action.pitch,
                yaw=action.yaw,
                drive=np.zeros(3, dtype=np.float64),
                done=action.done,
            )
        return action


def detect_tote_clamped_onboard(
    proprio: SkillProprioception,
    *,
    min_shaft_rad: float = 0.80,
    max_shaft_rad: float = 3.80,
    max_closing_effort: float = -0.14,
    min_grip_mid_z_m: float = 0.12,
) -> bool:
    """Purely onboard Dex1 bilateral rim-clamp & lift confirmation (zero simulator privilege).

    On Unitree Dex1 closing empty travels to ~0.50-0.73 rad with ~0.0 effort, whereas
    clamping both tote rims stalls both shafts in [0.85, 2.2] rad with ~-0.25..-0.31 closing effort.
    """
    grip_mid_z = 0.5 * (float(proprio.grips[0, 2]) + float(proprio.grips[1, 2]))
    if grip_mid_z < min_grip_mid_z_m:
        return False
    shafts = proprio.finger_shaft_rad
    efforts = proprio.finger_effort
    if np.isfinite(shafts[0]) and np.isfinite(shafts[1]):
        if not (
            min_shaft_rad <= float(shafts[0]) <= max_shaft_rad
            and min_shaft_rad <= float(shafts[1]) <= max_shaft_rad
        ):
            return False
        if np.isfinite(efforts[0]) and np.isfinite(efforts[1]):
            if float(efforts[0]) > max_closing_effort or float(efforts[1]) > max_closing_effort:
                return False
        return True
    return float(proprio.openings[0]) <= 0.25 and float(proprio.openings[1]) <= 0.25


class ComposedDeliverTotePolicy:
    """Zero-reset composed ``GraspTote -> WalkWithTote -> SetDownTote`` ``SkillPolicy``.

    Also supports executing any individual subskill when ``goal.metadata["subskill"]`` is
    set to ``"grasp_tote"``, ``"walk_with_tote"``, or ``"set_down_tote"``. Forwards
    ``will_infer()`` cleanly to the active stage so cameras are skipped during walking.
    Includes purely onboard bilateral Dex1 rim-clamp confirmation and automatic hover/slip
    retry (retracting cleanly via ReadyStance before re-attempting ``GraspTote``).
    """

    def __init__(
        self,
        grasp_policy: SkillPolicy,
        walk_policy: SkillPolicy,
        set_down_policy: SkillPolicy,
        *,
        max_grasp_retries: int = 1,
        grasp_timeout_s: float = 13.0,
        verify_grasp_onboard: bool = True,
    ) -> None:
        self.grasp_policy = grasp_policy
        self.walk_policy = walk_policy
        self.set_down_policy = set_down_policy
        self.max_grasp_retries = max(0, int(max_grasp_retries))
        self.grasp_timeout_s = float(grasp_timeout_s)
        self.verify_grasp_onboard = bool(verify_grasp_onboard)
        self._goal: SkillGoal | None = None
        self._stages: list[tuple[str, SkillPolicy]] = []
        self._stage_idx: int = 0
        self._is_full_deliver: bool = False
        self._grasp_steps: int = 0
        self._grasp_retries: int = 0

    @property
    def active_stage(self) -> str:
        if 0 <= self._stage_idx < len(self._stages):
            return self._stages[self._stage_idx][0]
        return "done"

    @property
    def grasp_retry_count(self) -> int:
        return self._grasp_retries

    def will_infer(self) -> bool:
        if 0 <= self._stage_idx < len(self._stages):
            pol = self._stages[self._stage_idx][1]
            fn = getattr(pol, "will_infer", None)
            if callable(fn):
                return bool(fn())
            return True
        return False

    def _stage_goal(self, stage_name: str, base_goal: SkillGoal) -> SkillGoal:
        meta = dict(base_goal.metadata or {})
        meta["subskill"] = stage_name
        return SkillGoal(
            verb="reset" if stage_name == "retry_ready" else base_goal.verb,
            target_id=base_goal.target_id,
            hand=base_goal.hand,
            target_pos_pelvis=base_goal.target_pos_pelvis,
            target_quat_pelvis=base_goal.target_quat_pelvis,
            metadata=meta,
        )

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._goal = goal
        subskill = str((goal.metadata or {}).get("subskill", "deliver")).strip().lower()
        self._is_full_deliver = subskill not in ("grasp_tote", "walk_with_tote", "set_down_tote")
        if subskill == "grasp_tote":
            self._stages = [("grasp_tote", self.grasp_policy)]
        elif subskill == "walk_with_tote":
            self._stages = [("walk_with_tote", self.walk_policy)]
        elif subskill == "set_down_tote":
            self._stages = [("set_down_tote", self.set_down_policy)]
        else:
            self._stages = [
                ("grasp_tote", self.grasp_policy),
                ("walk_with_tote", self.walk_policy),
                ("set_down_tote", self.set_down_policy),
            ]
        self._stage_idx = 0
        self._grasp_steps = 0
        self._grasp_retries = 0
        stage_name, pol = self._stages[0]
        pol.reset(self._stage_goal(stage_name, goal), proprio)

    def _make_retry_ready_policy(self) -> SkillPolicy:
        from examples.g1_skills.pack_and_deliver import ReadyStancePolicy

        return ReadyStancePolicy(retract_s=0.35, lower_s=0.75, max_settle_s=0.45)

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if self._goal is None or not self._stages:
            raise RuntimeError("ComposedDeliverTotePolicy.reset must be called before act")

        stage_name, pol = self._stages[self._stage_idx]
        # Never forward simulator privileged state into WalkWithTotePolicy or retry ReadyStance.
        stage_priv = None if stage_name in ("walk_with_tote", "retry_ready") else privileged
        out = pol.act(proprio, sensors=sensors, privileged=stage_priv)
        action = out if isinstance(out, SkillAction) else out[0]

        if stage_name == "grasp_tote" and self._is_full_deliver:
            self._grasp_steps += 1
            timed_out = (self._grasp_steps * 0.10) >= self.grasp_timeout_s
            if action.done or timed_out:
                clamped = (
                    detect_tote_clamped_onboard(proprio)
                    if self.verify_grasp_onboard
                    else True
                )
                if not clamped:
                    if self._grasp_retries < self.max_grasp_retries:
                        self._grasp_retries += 1
                        self._grasp_steps = 0
                        ready_pol = self._make_retry_ready_policy()
                        # Insert a clean retract/open recovery stage followed by a fresh GraspTote attempt.
                        self._stages.insert(self._stage_idx + 1, ("retry_ready", ready_pol))
                        self._stages.insert(self._stage_idx + 2, ("grasp_tote", self.grasp_policy))
                        self._stage_idx += 1
                        ready_pol.reset(self._stage_goal("retry_ready", self._goal), proprio)
                        return SkillAction(
                            wrists=action.wrists,
                            wrist_quat=action.wrist_quat,
                            openings=(1.0, 1.0),
                            pitch=action.pitch,
                            yaw=action.yaw,
                            drive=np.zeros(3, dtype=np.float64),
                            height=action.height,
                            gravity=action.gravity,
                            continuity_m_per_rad=action.continuity_m_per_rad,
                            done=False,
                        )
                    # Exhausted retries without a secure bilateral clamp: stop safely at Desk 10.
                    self._stage_idx = len(self._stages)
                    return SkillAction(
                        wrists=action.wrists,
                        wrist_quat=action.wrist_quat,
                        openings=(1.0, 1.0),
                        pitch=action.pitch,
                        yaw=action.yaw,
                        drive=np.zeros(3, dtype=np.float64),
                        height=action.height,
                        gravity=action.gravity,
                        continuity_m_per_rad=action.continuity_m_per_rad,
                        done=True,
                    )
                if timed_out and clamped:
                    action = SkillAction(
                        wrists=action.wrists,
                        wrist_quat=action.wrist_quat,
                        openings=action.openings,
                        pitch=action.pitch,
                        yaw=action.yaw,
                        drive=action.drive,
                        height=action.height,
                        gravity=action.gravity,
                        continuity_m_per_rad=action.continuity_m_per_rad,
                        done=True,
                    )

        if action.done and self._stage_idx + 1 < len(self._stages):
            self._stage_idx += 1
            next_name, next_pol = self._stages[self._stage_idx]
            if next_name == "grasp_tote":
                self._grasp_steps = 0
            next_pol.reset(self._stage_goal(next_name, self._goal), proprio)
            return SkillAction(
                wrists=action.wrists,
                wrist_quat=action.wrist_quat,
                openings=action.openings,
                pitch=action.pitch,
                yaw=action.yaw,
                drive=action.drive,
                height=action.height,
                gravity=action.gravity,
                continuity_m_per_rad=action.continuity_m_per_rad,
                done=False,
            )
        return action
