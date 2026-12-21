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

"""Single-pass closed-loop privileged bimanual Carry teacher over frozen SONIC + Dex1.

Operates strictly at 10 Hz through ``SkillAction.from_grips`` -> ``SkillChunkExecutor``
with zero tape replay and zero test-time rewinding:
  1. ``clear_raise``: lift both hands cleanly clear of Desk 10 edge.
  2. ``rim_over`` -> ``rim_lower`` -> ``rim_close``: oblique opposing bimanual rim
     grasp straddling WestRim/EastRim at y_tote = 0 between the two bottle rows.
  3. ``lift_tuck``: lift the 6-bottle tote clear of Desk 10 and tuck toward torso CoM.
  4. ``back_up`` -> ``turn_around`` -> ``walk_dest``: closed-loop SONIC velocity
     locomotion across the aisle to Desk 11 while maintaining elevated clearance.
  5. ``align_dest`` -> ``lower_dest`` -> ``release`` -> ``withdraw_up``: bimanual
     closed-loop tote centering onto ``goal_xy_m``, contact-confirmed set-down,
     narrow rim-clear release (0.58), and clean vertical withdrawal.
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
    SkillProprioception,
    SkillSensorPacket,
)
from examples.g1_skills.harness import PrivilegedSnapshot

CarryPhase = Literal[
    "clear_raise",
    "rim_over",
    "rim_lower",
    "rim_close",
    "rim_retry",
    "lift_tuck",
    "back_up",
    "turn_around",
    "walk_dest",
    "align_dest",
    "lower_dest",
    "release",
    "withdraw_up",
]


def _bottle_half_width_m(bottle_name: str) -> float:
    """Approximate half-width of surveyed pump bottle families (Amber is wider than Wine/Chestnut)."""
    return 0.0387 if "Amber" in bottle_name else 0.0300


@dataclass(frozen=True)
class CarryTeacherConfig:
    """Physical geometry & closed-loop servo parameters for bimanual tote Carry."""

    # Surveyed China Office 2 tote geometry (inner wall ±0.1311 m, outer rim ±0.1489 m -> rim center ±0.140 m,
    # rim top 0.1185 m, handle grip flange at z = 0.0958..0.0989 m with a 14 mm undercut below).
    # Pelvis-lean-compensated hybrid oblique pinch (yaw=12 deg, pitch=66 deg, roll=18 deg) at half-span
    # 0.143 m, pinch_height 0.092 m, and rim_opening 0.48 places both outer fingers below WestGrip/EastGrip.
    # Sweeping half-span inward (0.143 -> 0.1385 m) during rim_close hooks both outer fingers under the grip
    # shelf; zero-lag pelvis-tilt gimbal stabilization + closed-loop tote-pitch leveling keep tall bottles
    # upright across turns, walks, and stops.
    rim_half_span_m: float = 0.143
    close_half_span_m: float = 0.1385
    carry_half_span_m: float = 0.140
    pinch_along_bias_m: float = -0.005
    pinch_along_min_m: float = -0.012
    pinch_along_max_m: float = 0.006
    pinch_height_m: float = 0.092
    approach_clearance_m: float = 0.135
    pinch_yaw_deg: float = 12.0
    pinch_pitch_deg: float = 66.0
    pinch_roll_deg: float = 18.0
    level_pitch_deg: float = 0.0
    rim_opening: float = 0.48
    retry_rim_opening: float = 0.50
    close_opening: float = 0.0
    release_opening: float = 0.52
    # Phase timings & tolerances
    clear_ramp_s: float = 0.55
    rim_over_ramp_s: float = 0.95
    rim_lower_ramp_s: float = 0.95
    close_ramp_s: float = 0.45
    close_confirm_s: float = 0.30
    close_timeout_s: float = 1.60
    max_rim_retries: int = 2
    max_clamp_z_tote_m: float = 0.1045
    lift_ramp_s: float = 1.75
    # Carry posture in pelvis frame (compact X for stable turning/walking; high Z to clear Desk 11).
    carry_tuck_x_m: float = 0.345
    carry_grip_z_pelvis_m: float = 0.215
    carry_pitch_torso_rad: float = 0.06
    pickup_pitch_torso_rad: float = 0.20
    # Locomotion targets & gains (world X aisle: Desk 10 edge -0.456 m, Desk 11 edge +1.108 m).
    turn_zone_x_m: float = 0.22
    dest_standoff_x_m: float = 0.425
    back_speed_mps: float = 0.19
    min_back_step_mps: float = 0.16
    max_turn_rate_radps: float = 0.30
    min_turn_rate_radps: float = 0.20
    max_walk_vx_mps: float = 0.26
    max_walk_vy_mps: float = 0.12
    min_walk_step_mps: float = 0.18
    transition_settle_s: float = 0.35
    walk_kp_x: float = 1.25
    walk_kp_y: float = 1.05
    walk_kp_yaw: float = 1.05
    walk_pos_tol_m: float = 0.045
    walk_yaw_tol_rad: float = 0.085
    # Set-down & release
    align_dest_z_above_m: float = 0.075
    lower_dest_ramp_s: float = 1.00
    dest_touch_force_n: float = 2.0
    release_ramp_s: float = 0.25
    release_timeout_s: float = 1.60
    withdraw_rise_m: float = 0.240
    withdraw_ramp_s: float = 0.80
    withdraw_hold_s: float = 0.25
    # Closed-loop grip servo gains
    kp_servo: float = 0.30
    ki_servo: float = 1.75
    servo_band_m: float = 0.095
    max_servo_corr_m: float = 0.095
    dt_decision_s: float = 0.10


def _wrap_angle(rad: float) -> float:
    return float((rad + math.pi) % (2.0 * math.pi) - math.pi)


def _pelvis_yaw_world(quat_wxyz: FloatArray) -> float:
    rot = Rotation.from_quat(quat_wxyz, scalar_first=True)
    fwd = rot.apply(np.array([1.0, 0.0, 0.0], dtype=np.float64))
    return float(math.atan2(float(fwd[1]), float(fwd[0])))


def _level_grips_to_pelvis(grips_level: FloatArray, pelvis_quat_wxyz: FloatArray) -> FloatArray:
    """Map world-horizontal heading-aligned grip targets into tilted pelvis frame (zero-lag gimbal)."""
    pel_rot = Rotation.from_quat(pelvis_quat_wxyz, scalar_first=True)
    pel_yaw = _pelvis_yaw_world(pelvis_quat_wxyz)
    tilt_comp = pel_rot.inv() * Rotation.from_euler("z", pel_yaw)
    return np.asarray(tilt_comp.apply(grips_level), dtype=np.float64)


def _rim_quats_pelvis(
    tote_yaw_pelvis: float,
    yaw_deg: float,
    pitch_deg: float,
    roll_deg: float,
    level_deg: float = 0.0,
    pelvis_quat_wxyz: FloatArray | None = None,
) -> FloatArray:
    """Compute pelvis-frame WXYZ wrist quaternions compensating pelvis pitch/roll lean."""
    # Express desired pitch/roll in level world-horizontal frame (aligned to pelvis heading + tote_yaw)
    # and map back into tilted pelvis frame so backward pelvis lean never shallows wrist pitch!
    out = np.zeros((2, 4), dtype=np.float64)
    level_rot = Rotation.from_euler("y", -level_deg, degrees=True)
    yaw_rot = Rotation.from_euler("z", tote_yaw_pelvis)
    tilt_comp = Rotation.identity()
    if pelvis_quat_wxyz is not None:
        pel_rot = Rotation.from_quat(pelvis_quat_wxyz, scalar_first=True)
        pel_yaw = _pelvis_yaw_world(pelvis_quat_wxyz)
        # Rotation from tilted pelvis frame to level heading-aligned frame, then inverted back to pelvis:
        # R_pelvis_level = R_world_pelvis^-1 * R_z(pel_yaw)
        tilt_comp = pel_rot.inv() * Rotation.from_euler("z", pel_yaw)
    for idx, s in enumerate((-1.0, 1.0)):
        base = Rotation.from_euler(
            "ZYX", [-s * yaw_deg, pitch_deg, s * roll_deg], degrees=True
        )
        rot = tilt_comp * yaw_rot * level_rot * base
        out[idx] = np.asarray(rot.as_quat(scalar_first=True), dtype=np.float64)
    return out


class PrivilegedCarryTeacher:
    """Single-pass closed-loop bimanual Carry teacher delivering the loaded tote to Desk 11."""

    def __init__(self, config: CarryTeacherConfig | None = None) -> None:
        self.config = config or CarryTeacherConfig()
        self._goal: SkillGoal | None = None
        self._goal_xy_world: FloatArray = np.array([1.253, 0.520], dtype=np.float64)
        self._phase: CarryPhase = "clear_raise"
        self._phase_time: float = 0.0
        self._settled_steps: int = 0
        self._integral_err: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._start_grips: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._carry_grips: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._held_tote_offset: FloatArray = np.array([0.0, 0.0, 0.090], dtype=np.float64)
        self._release_anchor_grips: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._release_quats: FloatArray = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (2, 1))
        self._lower_start_tote_z: float = 0.08
        self._rim_lower_progress_s: float = 0.0
        self._tote_yaw_at_lift: float = 0.0
        self._rim_retries: int = 0
        self._retry_lift_s: float = 0.0
        self._active_rim_opening: float = self.config.rim_opening
        self._clamped_half_span_m: float = self.config.carry_half_span_m
        self._clamped_dz_asym_m: float = 0.0
        self._common_integral_err: FloatArray = np.zeros(3, dtype=np.float64)
        self._level_int_deg: float = 0.0
        self._level_cmd_deg: float = 0.0
        self._retry_along_offset_m: list[float] = [0.0, 0.0]
        self._block_y_accum: list[float] = [0.0, 0.0]
        self._block_f_accum: list[float] = [0.0, 0.0]

    @property
    def phase(self) -> CarryPhase:
        return self._phase

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._goal = goal
        raw_goal = goal.metadata.get("goal_xy_m", (1.253, 0.520))
        self._goal_xy_world = np.array([float(raw_goal[0]), float(raw_goal[1])], dtype=np.float64)
        self._phase = "clear_raise"
        self._phase_time = 0.0
        self._rim_lower_progress_s = 0.0
        self._settled_steps = 0
        self._integral_err = np.zeros((2, 3), dtype=np.float64)
        self._common_integral_err = np.zeros(3, dtype=np.float64)
        self._start_grips = proprio.grips.copy()
        self._carry_grips = proprio.grips.copy()
        self._held_tote_offset = np.array([0.0, 0.0, self.config.pinch_height_m], dtype=np.float64)
        self._release_anchor_grips = proprio.grips.copy()
        self._release_quats = proprio.wrist_quat.copy()
        self._lower_start_tote_z = self.config.align_dest_z_above_m
        self._tote_yaw_at_lift = 0.0
        self._rim_retries = 0
        self._retry_lift_s = 0.0
        self._active_rim_opening = self.config.rim_opening
        self._clamped_half_span_m = self.config.carry_half_span_m
        self._clamped_dz_asym_m = 0.0
        self._level_int_deg = 0.0
        self._level_cmd_deg = 0.0
        self._retry_along_offset_m = [0.0, 0.0]
        self._block_y_accum = [0.0, 0.0]
        self._block_f_accum = [0.0, 0.0]

    def _enter_phase(
        self,
        phase: CarryPhase,
        proprio: SkillProprioception,
        *,
        reset_integral: bool = True,
    ) -> None:
        self._phase = phase
        self._phase_time = 0.0
        self._rim_lower_progress_s = 0.0
        self._retry_lift_s = 0.0
        self._settled_steps = 0
        self._start_grips = proprio.grips.copy()
        if reset_integral:
            self._integral_err[:] = 0.0
            self._common_integral_err[:] = 0.0

    def _side_along_y(self, priv: PrivilegedSnapshot, side_x_sign: float) -> float:
        """Center this side's rim grasp in the inter-row gap between corner bottles."""
        cfg = self.config
        t_rot = Rotation.from_quat(priv.tote.quat_wxyz_world, scalar_first=True)
        front_edge = -0.010
        back_edge = +0.010
        got_front = False
        got_back = False
        for bottle_name, bp in priv.bottles.items():
            loc = t_rot.inv().apply(bp.pos_world - priv.tote.pos_world)
            if side_x_sign * float(loc[0]) > 0.04:
                radius = _bottle_half_width_m(bottle_name)
                if float(loc[1]) < 0.0:
                    edge = float(loc[1]) + radius
                    front_edge = max(front_edge, edge) if got_front else edge
                    got_front = True
                else:
                    edge = float(loc[1]) - radius
                    back_edge = min(back_edge, edge) if got_back else edge
                    got_back = True
        gap_mid = 0.5 * (front_edge + back_edge) if (got_front and got_back) else 0.0
        return float(
            np.clip(gap_mid + cfg.pinch_along_bias_m, cfg.pinch_along_min_m, cfg.pinch_along_max_m)
        )

    def _tote_rim_targets_pelvis(
        self,
        priv: PrivilegedSnapshot,
        z_offset_m: float,
        *,
        half_span_m: float | None = None,
    ) -> tuple[FloatArray, float]:
        """Return left/right rim grip targets (2, 3) in pelvis frame and tote yaw error."""
        cfg = self.config
        hs = cfg.rim_half_span_m if half_span_m is None else float(half_span_m)
        tote_rot = Rotation.from_quat(priv.tote.quat_wxyz_pelvis, scalar_first=True)
        west_probe = priv.tote.pos_pelvis + tote_rot.apply(
            np.array([-hs, 0.0, z_offset_m], dtype=np.float64)
        )
        east_probe = priv.tote.pos_pelvis + tote_rot.apply(
            np.array([+hs, 0.0, z_offset_m], dtype=np.float64)
        )
        if west_probe[1] >= east_probe[1]:
            along_l = float(np.clip(self._side_along_y(priv, -1.0) + self._retry_along_offset_m[0], -0.028, 0.028))
            along_r = float(np.clip(self._side_along_y(priv, +1.0) + self._retry_along_offset_m[1], -0.028, 0.028))
            left_p = priv.tote.pos_pelvis + tote_rot.apply(
                np.array([-hs, along_l, z_offset_m], dtype=np.float64)
            )
            right_p = priv.tote.pos_pelvis + tote_rot.apply(
                np.array([+hs, along_r, z_offset_m], dtype=np.float64)
            )
            fwd_local = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        else:
            along_l = -float(np.clip(self._side_along_y(priv, +1.0) + self._retry_along_offset_m[0], -0.028, 0.028))
            along_r = -float(np.clip(self._side_along_y(priv, -1.0) + self._retry_along_offset_m[1], -0.028, 0.028))
            left_p = priv.tote.pos_pelvis + tote_rot.apply(
                np.array([+hs, along_l, z_offset_m], dtype=np.float64)
            )
            right_p = priv.tote.pos_pelvis + tote_rot.apply(
                np.array([-hs, along_r, z_offset_m], dtype=np.float64)
            )
            fwd_local = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        fwd_p = tote_rot.apply(fwd_local)
        tote_yaw_p = float(np.clip(math.atan2(float(fwd_p[1]), float(fwd_p[0])), -0.35, 0.35))
        return np.vstack([left_p, right_p]), tote_yaw_p

    def _record_bottle_block(self, priv: PrivilegedSnapshot) -> None:
        """Accumulate force-weighted bottle Y location for each hand during rim descent/close."""
        t_rot_w = Rotation.from_quat(priv.tote.quat_wxyz_world, scalar_first=True)
        t_rot_p = Rotation.from_quat(priv.tote.quat_wxyz_pelvis, scalar_first=True)
        west_y = float((priv.tote.pos_pelvis + t_rot_p.apply([-0.14, 0.0, 0.09]))[1])
        east_y = float((priv.tote.pos_pelvis + t_rot_p.apply([+0.14, 0.0, 0.09]))[1])
        side_signs = (-1.0, +1.0) if west_y >= east_y else (+1.0, -1.0)
        for hand in (0, 1):
            for bname, bp in priv.bottles.items():
                loc = t_rot_w.inv().apply(bp.pos_world - priv.tote.pos_world)
                pads = priv.contacts.bottle_pad_forces.get(bname, ((0.0, 0.0), (0.0, 0.0)))
                f_bot = float(sum(pads[hand]))
                if side_signs[hand] * float(loc[0]) > 0.04:
                    f_bot += float(priv.contacts.bottle_other_robot_force.get(bname, 0.0))
                if f_bot > 0.5:
                    self._block_y_accum[hand] += f_bot * float(loc[1])
                    self._block_f_accum[hand] += f_bot

    def _grips_z_in_tote(self, priv: PrivilegedSnapshot, proprio: SkillProprioception) -> tuple[float, float]:
        t_rot = Rotation.from_quat(priv.tote.quat_wxyz_pelvis, scalar_first=True)
        lz = float(t_rot.inv().apply(proprio.grips[0] - priv.tote.pos_pelvis)[2])
        rz = float(t_rot.inv().apply(proprio.grips[1] - priv.tote.pos_pelvis)[2])
        return lz, rz

    def _apply_bimanual_servo(
        self, desired: FloatArray, measured: FloatArray, *, integrate: bool
    ) -> FloatArray:
        cfg = self.config
        err = np.clip(desired - measured, -cfg.servo_band_m, cfg.servo_band_m)
        if integrate:
            limit = cfg.max_servo_corr_m / max(cfg.ki_servo, 1e-6)
            self._integral_err = np.clip(
                self._integral_err + err * cfg.dt_decision_s, -limit, limit
            )
        else:
            self._integral_err[:] = 0.0
        corr = cfg.kp_servo * err + cfg.ki_servo * self._integral_err
        return np.asarray(
            np.clip(corr, -cfg.max_servo_corr_m, cfg.max_servo_corr_m), dtype=np.float64
        )

    def _apply_common_servo(
        self,
        desired: FloatArray,
        measured: FloatArray,
        *,
        integrate: bool,
        kp_scale: float = 1.0,
        ki_scale: float = 1.0,
    ) -> FloatArray:
        """Common-mode midpoint PI servo applied identically to both hands (zero differential windup)."""
        cfg = self.config
        mid_des = 0.5 * (desired[0] + desired[1])
        mid_meas = 0.5 * (measured[0] + measured[1])
        err = np.clip(mid_des - mid_meas, -cfg.servo_band_m, cfg.servo_band_m)
        if integrate:
            limit = cfg.max_servo_corr_m / max(cfg.ki_servo, 1e-6)
            self._common_integral_err = np.clip(
                self._common_integral_err + ki_scale * err * cfg.dt_decision_s, -limit, limit
            )
        else:
            self._common_integral_err[:] = 0.0
        corr = np.clip(
            (cfg.kp_servo * kp_scale) * err + cfg.ki_servo * self._common_integral_err,
            -cfg.max_servo_corr_m,
            cfg.max_servo_corr_m,
        )
        return np.vstack([corr, corr])

    def _lock_clamped_carry_grips(self, proprio: SkillProprioception, tote_yaw: float) -> None:
        """Record the rigid-body grasp geometry at clamp completion so transport never fights the tote."""
        cfg = self.config
        self._tote_yaw_at_lift = tote_yaw
        measured_half_span = 0.5 * float(np.linalg.norm(proprio.grips[0, :2] - proprio.grips[1, :2]))
        self._clamped_half_span_m = float(np.clip(measured_half_span, 0.138, 0.145))
        self._clamped_dz_asym_m = float(
            np.clip(0.5 * (proprio.grips[0, 2] - proprio.grips[1, 2]), -0.014, 0.014)
        )
        self._carry_grips = np.array(
            [
                [
                    cfg.carry_tuck_x_m,
                    +self._clamped_half_span_m,
                    cfg.carry_grip_z_pelvis_m + self._clamped_dz_asym_m,
                ],
                [
                    cfg.carry_tuck_x_m,
                    -self._clamped_half_span_m,
                    cfg.carry_grip_z_pelvis_m - self._clamped_dz_asym_m,
                ],
            ],
            dtype=np.float64,
        )

    def _update_tote_pitch_level(self, priv: PrivilegedSnapshot, *, scale: float = 1.0) -> float:
        """Closed-loop PI wrist-pitch leveling keeping the carried tote horizontal in world frame."""
        cfg = self.config
        t_rot = Rotation.from_quat(priv.tote.quat_wxyz_world, scalar_first=True)
        tote_up_w = t_rot.apply(np.array([0.0, 0.0, 1.0], dtype=np.float64))
        pyaw = _pelvis_yaw_world(priv.pelvis_quat_wxyz)
        pel_fwd_h = np.array([math.cos(pyaw), math.sin(pyaw), 0.0], dtype=np.float64)
        nose_down_deg = math.degrees(
            math.asin(float(np.clip(np.dot(tote_up_w, pel_fwd_h), -0.95, 0.95)))
        )
        self._level_int_deg = float(
            np.clip(self._level_int_deg + 0.55 * nose_down_deg * cfg.dt_decision_s, -8.0, 10.0)
        )
        target = float(np.clip(scale * (0.65 * nose_down_deg + self._level_int_deg), -10.0, 14.0))
        delta = float(np.clip(target - self._level_cmd_deg, -2.0, 2.0))
        self._level_cmd_deg = float(np.clip(self._level_cmd_deg + delta, -10.0, 14.0))
        return self._level_cmd_deg

    def _world_to_pelvis(self, priv: PrivilegedSnapshot, point_world: FloatArray) -> FloatArray:
        pelvis_rot = Rotation.from_quat(priv.pelvis_quat_wxyz, scalar_first=True)
        return np.asarray(
            pelvis_rot.inv().apply(point_world - priv.pelvis_pos_world), dtype=np.float64
        )

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if self._goal is None:
            raise RuntimeError("PrivilegedCarryTeacher.reset must be called before act")
        if not isinstance(privileged, PrivilegedSnapshot):
            raise TypeError("PrivilegedCarryTeacher requires a PrivilegedSnapshot")

        cfg = self.config
        self._phase_time += cfg.dt_decision_s

        left_pad_min = float(min(privileged.contacts.tote_pad_forces[0]))
        right_pad_min = float(min(privileged.contacts.tote_pad_forces[1]))
        tote_pad_sum = float(sum(privileged.contacts.tote_pad_forces[0])) + float(
            sum(privileged.contacts.tote_pad_forces[1])
        )
        tote_dest_force = float(privileged.contacts.tote_dest_force)
        tote_source_force = float(privileged.contacts.tote_source_force)
        pelvis_pos = privileged.pelvis_pos_world
        pelvis_yaw = _pelvis_yaw_world(privileged.pelvis_quat_wxyz)

        drive = np.zeros(3, dtype=np.float64)
        torso_pitch = cfg.pickup_pitch_torso_rad
        openings = (cfg.rim_opening, cfg.rim_opening)
        done = False

        # Live grip-center-to-tote-center offset while securely held.
        if self._phase in ("lift_tuck", "back_up", "turn_around", "walk_dest", "align_dest"):
            if left_pad_min >= 0.5 and right_pad_min >= 0.5:
                live_mid = 0.5 * (proprio.grips[0] + proprio.grips[1])
                live_off = live_mid - privileged.tote.pos_pelvis
                self._held_tote_offset = 0.85 * self._held_tote_offset + 0.15 * live_off

        if self._phase == "clear_raise":
            rim_over, tote_yaw = self._tote_rim_targets_pelvis(
                privileged, cfg.pinch_height_m + cfg.approach_clearance_m
            )
            # Pull elbows clear above Desk 10 edge before reaching over the tote.
            clear_target = np.array(
                [
                    [0.20, max(0.24, float(rim_over[0, 1]) + 0.05), float(rim_over[0, 2])],
                    [0.20, min(-0.24, float(rim_over[1, 1]) - 0.05), float(rim_over[1, 2])],
                ],
                dtype=np.float64,
            )
            frac = min(1.0, self._phase_time / cfg.clear_ramp_s)
            cmd_grips = self._start_grips + frac * (clear_target - self._start_grips)
            quats = _rim_quats_pelvis(
                tote_yaw,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (self._active_rim_opening, self._active_rim_opening)
            if frac >= 1.0 and float(proprio.grips[:, 2].min()) >= float(rim_over[:, 2].min()) - 0.05:
                self._enter_phase("rim_over", proprio, reset_integral=True)
            elif self._phase_time >= cfg.clear_ramp_s + 0.6:
                self._enter_phase("rim_over", proprio, reset_integral=True)

        elif self._phase == "rim_over":
            rim_over, tote_yaw = self._tote_rim_targets_pelvis(
                privileged, cfg.pinch_height_m + cfg.approach_clearance_m
            )
            over_ramp_s = 0.55 if self._rim_retries > 0 else cfg.rim_over_ramp_s
            over_extra_s = 1.20 if self._rim_retries > 0 else 2.00
            frac = min(1.0, self._phase_time / over_ramp_s)
            desired = self._start_grips + frac * (rim_over - self._start_grips)
            # Only integrate once the hover ramp has nearly finished to prevent forward X overshoot.
            corr = self._apply_bimanual_servo(desired, proprio.grips, integrate=(frac >= 0.85))
            cmd_grips = desired + corr
            quats = _rim_quats_pelvis(
                tote_yaw,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (self._active_rim_opening, self._active_rim_opening)
            max_y_err = float(np.abs(proprio.grips[:, 1] - rim_over[:, 1]).max())
            max_x_err = float(np.abs(proprio.grips[:, 0] - rim_over[:, 0]).max())
            max_z_err = float(np.abs(proprio.grips[:, 2] - rim_over[:, 2]).max())
            if frac >= 1.0 and max_y_err <= 0.008 and max_x_err <= 0.014 and max_z_err <= 0.025:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= over_ramp_s + over_extra_s:
                self._enter_phase("rim_lower", proprio, reset_integral=False)

        elif self._phase == "rim_lower":
            self._record_bottle_block(privileged)
            rim_over, tote_yaw = self._tote_rim_targets_pelvis(
                privileged, cfg.pinch_height_m + cfg.approach_clearance_m
            )
            rim_pinch, _ = self._tote_rim_targets_pelvis(privileged, cfg.pinch_height_m)
            # Only advance descent while both jaws are centered in X and Y over the 17.8 mm rims!
            lower_ramp_s = 0.85 if self._rim_retries > 0 else cfg.rim_lower_ramp_s
            lower_wait_s = 0.55 if self._rim_retries > 0 else 0.80
            lower_extra_s = 1.60 if self._rim_retries > 0 else 2.20
            max_y_pel_err = float(np.abs(proprio.grips[:, 1] - rim_pinch[:, 1]).max())
            max_x_pel_err = float(np.abs(proprio.grips[:, 0] - rim_pinch[:, 0]).max())
            if (max_y_pel_err <= 0.010 and max_x_pel_err <= 0.016) or (
                self._phase_time >= lower_ramp_s + lower_wait_s
            ):
                self._rim_lower_progress_s += cfg.dt_decision_s
            frac = min(1.0, self._rim_lower_progress_s / lower_ramp_s)
            desired = rim_over + frac * (rim_pinch - rim_over)
            corr = self._apply_bimanual_servo(desired, proprio.grips, integrate=True)
            cmd_grips = desired + corr
            quats = _rim_quats_pelvis(
                tote_yaw,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (self._active_rim_opening, self._active_rim_opening)
            max_z_err = float(np.abs(proprio.grips[:, 2] - rim_pinch[:, 2]).max())
            if frac >= 1.0 and max_y_pel_err <= 0.012 and max_z_err <= 0.016:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= lower_ramp_s + lower_extra_s:
                self._enter_phase("rim_close", proprio, reset_integral=False)

        elif self._phase == "rim_close":
            self._record_bottle_block(privileged)
            # Sweep half-span smoothly inward from rim_half_span_m to close_half_span_m as the jaws
            # close so both outer fingers hook positively underneath WestGrip/EastGrip (form closure).
            close_frac = min(1.0, self._phase_time / cfg.close_ramp_s)
            active_hs = cfg.rim_half_span_m + close_frac * (
                cfg.close_half_span_m - cfg.rim_half_span_m
            )
            rim_pinch, tote_yaw = self._tote_rim_targets_pelvis(
                privileged, cfg.pinch_height_m, half_span_m=active_hs
            )
            corr = self._apply_bimanual_servo(rim_pinch, proprio.grips, integrate=True)
            cmd_grips = rim_pinch + corr
            quats = _rim_quats_pelvis(
                tote_yaw,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            op = self._active_rim_opening + close_frac * (
                cfg.close_opening - self._active_rim_opening
            )
            openings = (op, op)
            lz_t, rz_t = self._grips_z_in_tote(privileged, proprio)
            both_deep = lz_t <= cfg.max_clamp_z_tote_m and rz_t <= cfg.max_clamp_z_tote_m
            both_clamped = left_pad_min >= 2.0 and right_pad_min >= 2.0 and both_deep
            if both_clamped:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            confirm_steps = max(2, round(cfg.close_confirm_s / cfg.dt_decision_s))
            shallow_stuck = (
                close_frac >= 1.0
                and self._phase_time >= 1.00
                and left_pad_min >= 2.0
                and right_pad_min >= 2.0
                and not both_deep
            )
            one_hand_miss = (
                close_frac >= 1.0
                and self._phase_time >= 0.80
                and (
                    (left_pad_min >= 2.0 and right_pad_min < 0.5)
                    or (right_pad_min >= 2.0 and left_pad_min < 0.5)
                )
            )
            can_retry = self._rim_retries < cfg.max_rim_retries
            if self._settled_steps >= confirm_steps:
                self._lock_clamped_carry_grips(proprio, tote_yaw)
                self._enter_phase("lift_tuck", proprio, reset_integral=True)
            elif (
                (can_retry and (shallow_stuck or one_hand_miss))
                or self._phase_time >= cfg.close_timeout_s
            ):
                good_enough = (
                    left_pad_min >= 1.5 and right_pad_min >= 1.5 and both_deep
                )
                if self._rim_retries < cfg.max_rim_retries and not good_enough:
                    self._rim_retries += 1
                    self._active_rim_opening = cfg.retry_rim_opening
                    # Shift any shallow/unclamped hand away from the bottle it contacted during descent!
                    for hand, z_t, pmin in ((0, lz_t, left_pad_min), (1, rz_t, right_pad_min)):
                        if z_t > cfg.max_clamp_z_tote_m or pmin < 1.5:
                            if self._block_f_accum[hand] > 1.0:
                                avg_y = self._block_y_accum[hand] / self._block_f_accum[hand]
                                step = -0.014 if avg_y >= 0.0 else +0.014
                            else:
                                step = +0.012 if self._rim_retries == 1 else -0.012
                            self._retry_along_offset_m[hand] = float(
                                np.clip(self._retry_along_offset_m[hand] + step, -0.024, 0.024)
                            )
                    self._block_y_accum = [0.0, 0.0]
                    self._block_f_accum = [0.0, 0.0]
                    self._enter_phase("rim_retry", proprio, reset_integral=True)
                else:
                    self._lock_clamped_carry_grips(proprio, tote_yaw)
                    self._enter_phase("lift_tuck", proprio, reset_integral=True)

        elif self._phase == "rim_retry":
            # Open jaws first while holding steady so a clamped hand never yanks the tote, then
            # lift straight up clear of the rim before re-aligning.
            rim_over, tote_yaw = self._tote_rim_targets_pelvis(
                privileged, cfg.pinch_height_m + cfg.approach_clearance_m
            )
            retry_release_op = max(cfg.release_opening, 0.62)
            openings = (retry_release_op, retry_release_op)
            released = tote_pad_sum <= 1e-6 or self._phase_time >= 0.55
            if released:
                self._retry_lift_s += cfg.dt_decision_s
            frac = min(1.0, self._retry_lift_s / 0.55)
            lift_top = self._start_grips.copy()
            lift_top[:, 2] = rim_over[:, 2]
            desired = self._start_grips + frac * (lift_top - self._start_grips)
            cmd_grips = desired
            quats = _rim_quats_pelvis(
                tote_yaw,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            if frac >= 1.0 and tote_pad_sum <= 1e-6:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= 1.4:
                self._enter_phase("rim_over", proprio, reset_integral=True)

        elif self._phase == "lift_tuck":
            # Lift smoothly straight up (first 75%), then tuck gently toward chest CoM without bounce.
            frac = min(1.0, self._phase_time / cfg.lift_ramp_s)
            z_frac = min(1.0, frac / 0.75)
            xy_frac = float(np.clip((frac - 0.35) / 0.65, 0.0, 1.0))
            desired = self._start_grips.copy()
            desired[:, 0] = self._start_grips[:, 0] + xy_frac * (
                self._carry_grips[:, 0] - self._start_grips[:, 0]
            )
            desired[:, 1] = self._start_grips[:, 1] + xy_frac * (
                self._carry_grips[:, 1] - self._start_grips[:, 1]
            )
            desired[:, 2] = self._start_grips[:, 2] + z_frac * (
                self._carry_grips[:, 2] - self._start_grips[:, 2]
            )
            corr = self._apply_common_servo(desired, proprio.grips, integrate=True)
            cmd_grips = desired + corr
            yaw_blend = (1.0 - frac) * self._tote_yaw_at_lift
            lvl = self._update_tote_pitch_level(privileged, scale=frac)
            quats = _rim_quats_pelvis(
                yaw_blend,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                level_deg=lvl,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.pickup_pitch_torso_rad + frac * (
                cfg.carry_pitch_torso_rad - cfg.pickup_pitch_torso_rad
            )
            tote_clear = (
                tote_source_force <= 1e-6
                and float(privileged.tote.pos_world[2]) >= privileged.source_height_m + 0.08
            )
            if frac >= 1.0 and tote_clear:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 3 or self._phase_time >= cfg.lift_ramp_s + 1.0:
                self._enter_phase("back_up", proprio, reset_integral=False)

        elif self._phase == "back_up":
            # Walk straight backward into the middle of the aisle clear of Desk 10 before turning.
            # Smoothly engage gimbal stabilization against pelvis roll/pitch sway + soft transport PI.
            gimbal_frac = min(1.0, self._phase_time / 0.40)
            carry_lvl = _level_grips_to_pelvis(self._carry_grips, privileged.pelvis_quat_wxyz)
            carry_pel = self._carry_grips + gimbal_frac * (carry_lvl - self._carry_grips)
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
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.carry_pitch_torso_rad
            rem_x = cfg.turn_zone_x_m - float(pelvis_pos[0])
            yaw_err = _wrap_angle(math.pi - pelvis_yaw)
            y_err = float(self._goal_xy_world[1] - pelvis_pos[1])
            # Facing -X: backward is +X_world => negative vx_pelvis; +Y_world is -Y_pelvis.
            vx = -float(np.clip(cfg.walk_kp_x * rem_x, 0.0, cfg.back_speed_mps))
            if rem_x > 0.04 and abs(vx) < cfg.min_back_step_mps:
                vx = -cfg.min_back_step_mps
            vy = float(np.clip(-cfg.walk_kp_y * y_err, -0.08, 0.08))
            wz = float(np.clip(cfg.walk_kp_yaw * yaw_err, -0.25, 0.25))
            drive = np.array([vx, vy, wz], dtype=np.float64)
            if rem_x <= 0.04 or self._phase_time >= 4.0:
                self._enter_phase("turn_around", proprio, reset_integral=False)

        elif self._phase == "turn_around":
            # Rotate smoothly 180 deg in the clear aisle midpoint to face Desk 11 (+X_world, yaw=0).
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
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.carry_pitch_torso_rad
            yaw_err = _wrap_angle(0.0 - pelvis_yaw)
            if self._phase_time <= cfg.transition_settle_s:
                drive = np.zeros(3, dtype=np.float64)
            else:
                # Pick deterministic CW turn (-wz) near ±pi so yaw doesn't chatter across the cut.
                if abs(yaw_err) > 2.6:
                    wz = -cfg.max_turn_rate_radps
                else:
                    wz = float(
                        np.clip(cfg.walk_kp_yaw * yaw_err, -cfg.max_turn_rate_radps, cfg.max_turn_rate_radps)
                    )
                    if abs(yaw_err) > 0.12 and abs(wz) < cfg.min_turn_rate_radps:
                        wz = math.copysign(cfg.min_turn_rate_radps, yaw_err)
                drive = np.array([0.0, 0.0, wz], dtype=np.float64)
            if abs(yaw_err) <= 0.12:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= 9.5 + cfg.transition_settle_s:
                self._enter_phase("walk_dest", proprio, reset_integral=False)

        elif self._phase == "walk_dest":
            # Walk across the aisle to the Desk 11 standoff while keeping tote elevated above Desk 11.
            # Use nominal standing pelvis Z (0.775 m) instead of live oscillating pelvis_pos[2] so
            # walking bob never feeds back into the arm height command.
            tote_z_target_world = privileged.dest_height_m + cfg.align_dest_z_above_m
            needed_grip_z_p = float(
                np.clip(
                    (tote_z_target_world - 0.775) + float(self._held_tote_offset[2]),
                    cfg.carry_grip_z_pelvis_m,
                    0.30,
                )
            )
            walk_grips_lvl = self._carry_grips.copy()
            walk_grips_lvl[0, 2] = needed_grip_z_p + self._clamped_dz_asym_m
            walk_grips_lvl[1, 2] = needed_grip_z_p - self._clamped_dz_asym_m
            walk_grips = _level_grips_to_pelvis(walk_grips_lvl, privileged.pelvis_quat_wxyz)
            cmd_grips = walk_grips + self._apply_common_servo(
                walk_grips, proprio.grips, integrate=True, kp_scale=0.45, ki_scale=0.20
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
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.carry_pitch_torso_rad

            target_pelvis_xy = np.array(
                [float(self._goal_xy_world[0]) - cfg.dest_standoff_x_m, float(self._goal_xy_world[1])],
                dtype=np.float64,
            )
            err_w = target_pelvis_xy - pelvis_pos[:2]
            c, s = math.cos(pelvis_yaw), math.sin(pelvis_yaw)
            err_x_p = c * float(err_w[0]) + s * float(err_w[1])
            err_y_p = -s * float(err_w[0]) + c * float(err_w[1])
            yaw_err = _wrap_angle(0.0 - pelvis_yaw)
            vx = float(np.clip(cfg.walk_kp_x * err_x_p, -cfg.max_walk_vx_mps, cfg.max_walk_vx_mps))
            vy = float(np.clip(cfg.walk_kp_y * err_y_p, -cfg.max_walk_vy_mps, cfg.max_walk_vy_mps))
            wz = float(np.clip(cfg.walk_kp_yaw * yaw_err, -0.35, 0.35))
            # Clear SONIC's low-speed locomotion deadband while still > tolerance from target,
            # and never drive forward once past the Desk 11 standoff guard line.
            if abs(err_x_p) > cfg.walk_pos_tol_m and abs(vx) < cfg.min_walk_step_mps:
                vx = math.copysign(cfg.min_walk_step_mps, err_x_p)
            if abs(err_y_p) > cfg.walk_pos_tol_m and abs(vy) < 0.08:
                vy = math.copysign(0.08, err_y_p)
            in_x_zone = (
                float(self._goal_xy_world[0]) - 0.48
                <= float(pelvis_pos[0])
                <= float(self._goal_xy_world[0]) - 0.33
            )
            if in_x_zone:
                vx = 0.0
            elif float(pelvis_pos[0]) > float(self._goal_xy_world[0]) - 0.33:
                vx = min(0.0, vx)
            if self._phase_time <= cfg.transition_settle_s:
                drive = np.zeros(3, dtype=np.float64)
                self._settled_steps = 0
            elif in_x_zone and abs(err_y_p) <= cfg.walk_pos_tol_m and abs(yaw_err) <= cfg.walk_yaw_tol_rad:
                drive = np.zeros(3, dtype=np.float64)
                self._settled_steps += 1
            else:
                drive = np.array([vx, vy, wz], dtype=np.float64)
                self._settled_steps = 0
            if self._settled_steps >= 3 or self._phase_time >= 16.0 + cfg.transition_settle_s:
                self._enter_phase("align_dest", proprio, reset_integral=True)

        elif self._phase == "align_dest":
            # Feet planted; extend & center the held tote precisely over goal_xy_m on Desk 11.
            goal_world = np.array(
                [
                    float(self._goal_xy_world[0]),
                    float(self._goal_xy_world[1]),
                    privileged.dest_height_m + cfg.align_dest_z_above_m,
                ],
                dtype=np.float64,
            )
            goal_tote_p = self._world_to_pelvis(privileged, goal_world)
            mid_desired = goal_tote_p + self._held_tote_offset
            desired = np.array(
                [
                    [
                        mid_desired[0],
                        mid_desired[1] + self._clamped_half_span_m,
                        mid_desired[2] + self._clamped_dz_asym_m,
                    ],
                    [
                        mid_desired[0],
                        mid_desired[1] - self._clamped_half_span_m,
                        mid_desired[2] - self._clamped_dz_asym_m,
                    ],
                ],
                dtype=np.float64,
            )
            # Blend from current grips over 0.7 s, then hold full closed-loop tote centering.
            frac = min(1.0, self._phase_time / 0.70)
            target_nom = self._start_grips + frac * (desired - self._start_grips)
            corr = self._apply_bimanual_servo(
                np.vstack([goal_tote_p, goal_tote_p]),
                np.vstack([privileged.tote.pos_pelvis, privileged.tote.pos_pelvis]),
                integrate=(frac >= 1.0),
            )
            cmd_grips = target_nom + corr
            lvl = self._update_tote_pitch_level(privileged, scale=0.6)
            quats = _rim_quats_pelvis(
                0.0,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                level_deg=lvl,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.pickup_pitch_torso_rad
            xy_err = float(np.linalg.norm(privileged.tote.pos_world[:2] - self._goal_xy_world))
            if frac >= 1.0 and xy_err <= 0.020:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 3 or self._phase_time >= 2.2:
                self._lower_start_tote_z = float(
                    privileged.tote.pos_world[2] - privileged.dest_height_m
                )
                self._enter_phase("lower_dest", proprio, reset_integral=False)

        elif self._phase == "lower_dest":
            frac = min(1.0, self._phase_time / cfg.lower_dest_ramp_s)
            z_above = self._lower_start_tote_z + frac * (-0.008 - self._lower_start_tote_z)
            goal_world = np.array(
                [
                    float(self._goal_xy_world[0]),
                    float(self._goal_xy_world[1]),
                    privileged.dest_height_m + z_above,
                ],
                dtype=np.float64,
            )
            goal_tote_p = self._world_to_pelvis(privileged, goal_world)
            mid_desired = goal_tote_p + self._held_tote_offset
            desired = np.array(
                [
                    [
                        mid_desired[0],
                        mid_desired[1] + self._clamped_half_span_m,
                        mid_desired[2] + self._clamped_dz_asym_m,
                    ],
                    [
                        mid_desired[0],
                        mid_desired[1] - self._clamped_half_span_m,
                        mid_desired[2] - self._clamped_dz_asym_m,
                    ],
                ],
                dtype=np.float64,
            )
            corr = self._apply_bimanual_servo(
                np.vstack([goal_tote_p, goal_tote_p]),
                np.vstack([privileged.tote.pos_pelvis, privileged.tote.pos_pelvis]),
                integrate=True,
            )
            cmd_grips = desired + corr
            quats = _rim_quats_pelvis(
                0.0,
                cfg.pinch_yaw_deg,
                cfg.pinch_pitch_deg,
                cfg.pinch_roll_deg,
                level_deg=0.0,
                pelvis_quat_wxyz=privileged.pelvis_quat_wxyz,
            )
            openings = (cfg.close_opening, cfg.close_opening)
            torso_pitch = cfg.pickup_pitch_torso_rad
            seated = (
                tote_dest_force >= cfg.dest_touch_force_n
                and float(privileged.tote.pos_world[2]) <= privileged.dest_height_m + 0.012
            )
            if seated:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 3 or self._phase_time >= cfg.lower_dest_ramp_s + 1.4:
                self._release_anchor_grips = cmd_grips.copy()
                # Never keep downward lower_dest windup pushing fingers deeper during release.
                self._release_anchor_grips[:, 2] = np.maximum(
                    self._release_anchor_grips[:, 2], proprio.grips[:, 2]
                )
                self._release_quats = quats.copy()
                self._enter_phase("release", proprio, reset_integral=True)

        elif self._phase == "release":
            # Hold steady anchor grips while opening gently to release_opening so inner pads clear
            # the 17.8 mm rim cleanly without disturbing adjacent packed bottles.
            cmd_grips = self._release_anchor_grips.copy()
            quats = self._release_quats.copy()
            frac = min(1.0, self._phase_time / cfg.release_ramp_s)
            op = cfg.close_opening + frac * (cfg.release_opening - cfg.close_opening)
            openings = (op, op)
            torso_pitch = cfg.pickup_pitch_torso_rad
            if tote_pad_sum <= 1e-6 and tote_dest_force >= 1.0:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= cfg.release_timeout_s:
                self._enter_phase("withdraw_up", proprio, reset_integral=True)

        else:  # withdraw_up
            frac = min(1.0, self._phase_time / cfg.withdraw_ramp_s)
            cmd_grips = self._release_anchor_grips.copy()
            cmd_grips[:, 2] += frac * cfg.withdraw_rise_m
            quats = self._release_quats.copy()
            openings = (cfg.release_opening, cfg.release_opening)
            torso_pitch = cfg.pickup_pitch_torso_rad * (1.0 - frac)
            bottle_robot_force = sum(
                float(sum(pads[0])) + float(sum(pads[1]))
                for pads in privileged.contacts.bottle_pad_forces.values()
            ) + sum(float(v) for v in privileged.contacts.bottle_other_robot_force.values())
            clear_contact = (
                tote_pad_sum <= 1e-6
                and float(privileged.contacts.tote_other_robot_force) <= 1e-6
                and bottle_robot_force <= 1e-6
            )
            if frac >= 1.0 and clear_contact:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= max(2, round(cfg.withdraw_hold_s / cfg.dt_decision_s)) or (
                self._phase_time >= cfg.withdraw_ramp_s + 1.0
            ):
                done = True

        return SkillAction.from_grips(
            grips=cmd_grips,
            wrist_quat=quats,
            openings=openings,
            pitch=torso_pitch,
            yaw=0.0,
            drive=drive,
            done=done,
        )
