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

"""Single-pass closed-loop privileged Pick teacher over frozen SONIC + Dex1.

Operates strictly at 10 Hz through ``SkillAction.from_grips`` -> ``SkillChunkExecutor``
with zero recorded tapes, zero test-time state rewinding, and explicit closed-loop
miss/slip recovery.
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

PickPhase = Literal[
    "clear_raise", "pre_approach", "insert", "close", "lift", "hold", "recover"
]


@dataclass(frozen=True)
class PickTeacherConfig:
    """Physical geometry & closed-loop servo parameters for the privileged Pick teacher."""

    # Grasp on the upper vertical barrel (z ≈ 0.088 m, below the 0.122 m shoulder):
    # balances low tipping moment during Pick insertion with +22 mm extra palm clearance
    # above tote rims and neighboring bottle caps for downstream crowded Place.
    grasp_height_m: float = 0.088
    # With GRIP_PIVOT_M=0.154 m, palm front at +0.114 m, and fingertips at +0.188 m:
    # seat_forward_m = -0.008 m places fingertips at bottle_x + 26 mm (never protruding behind
    # the 35.4 mm barrel) and palm front at bottle_x - 48 mm (~13 mm clear of the barrel).
    seat_forward_m: float = -0.008
    clear_x_max_m: float = 0.175
    clear_z_above_table_m: float = 0.16
    # Fingertips extend 34 mm ahead of GRIP_PIVOT_M and bottle radius is 35.4 mm (69.4 mm total).
    # Standing back 110 mm keeps ~40 mm air gap while converging lateral/vertical alignment.
    standoff_m: float = 0.110
    insert_ramp_s: float = 0.85
    lift_clearance_m: float = 0.215
    hold_duration_s: float = 0.65
    wrist_pitch_rad: float = 0.05
    max_wrist_yaw_rad: float = 0.45
    kp_servo: float = 0.25
    ki_servo: float = 1.40
    servo_active_band_m: float = 0.09
    max_servo_corr_m: float = 0.055
    pre_align_yz_tol_m: float = 0.009
    pre_align_x_tol_m: float = 0.025
    close_ramp_s: float = 0.45
    close_confirm_s: float = 0.25
    close_timeout_s: float = 0.95
    max_retries: int = 2
    dt_decision_s: float = 0.10


def _wrist_quat_from_yaw_pitch(yaw: float, pitch: float) -> FloatArray:
    """Build pelvis-frame WXYZ wrist quaternion with +X forward-pitched and ±Y horizontal."""
    rot = Rotation.from_euler("zy", [yaw, pitch])
    return np.asarray(rot.as_quat(scalar_first=True), dtype=np.float64)


class PrivilegedPickTeacher:
    """Single-pass closed-loop Pick teacher using live proprioception and simulator ground truth."""

    def __init__(self, config: PickTeacherConfig | None = None) -> None:
        self.config = config or PickTeacherConfig()
        self._goal: SkillGoal | None = None
        self._hand: int = 0
        self._phase: PickPhase = "clear_raise"
        self._phase_time: float = 0.0
        self._close_pinch_time: float = 0.0
        self._hold_time: float = 0.0
        self._aligned_steps: int = 0
        self._insert_settled_steps: int = 0
        self._retries: int = 0
        self._integral_err: FloatArray = np.zeros(3, dtype=np.float64)
        self._idle_grip: FloatArray = np.zeros(3, dtype=np.float64)
        self._idle_quat: FloatArray = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self._lift_anchor_xy: FloatArray = np.zeros(2, dtype=np.float64)
        self._close_anchor_grip: FloatArray = np.zeros(3, dtype=np.float64)
        self._lift_yaw: float = 0.0
        self._recovery_target: FloatArray = np.zeros(3, dtype=np.float64)
        self._last_desired_grip: FloatArray | None = None

    @property
    def phase(self) -> PickPhase:
        return self._phase

    @property
    def retry_count(self) -> int:
        return self._retries

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._goal = goal
        self._hand = int(goal.hand) if goal.hand is not None else 0
        self._phase = "clear_raise"
        self._phase_time = 0.0
        self._close_pinch_time = 0.0
        self._hold_time = 0.0
        self._aligned_steps = 0
        self._insert_settled_steps = 0
        self._retries = 0
        self._integral_err = np.zeros(3, dtype=np.float64)
        self._last_desired_grip = None

        idle = 1 - self._hand
        self._idle_grip = proprio.grips[idle].copy()
        self._idle_quat = proprio.wrist_quat[idle].copy()

    def _enter_phase(self, phase: PickPhase, *, reset_integral: bool = False) -> None:
        self._phase = phase
        self._phase_time = 0.0
        self._aligned_steps = 0
        self._insert_settled_steps = 0
        if reset_integral:
            self._integral_err[:] = 0.0
        if phase == "close":
            self._close_pinch_time = 0.0
        elif phase == "hold":
            self._hold_time = 0.0
        elif phase == "recover":
            self._retries += 1
            self._integral_err[:] = 0.0

    def _bottle_grasp_point_pelvis(self, priv: PrivilegedSnapshot, target_id: str) -> FloatArray:
        snap = priv.bottles[target_id]
        if snap.tilt_deg <= 25.0:
            rot = Rotation.from_quat(snap.quat_wxyz_pelvis, scalar_first=True)
            offset = rot.apply(np.array([0.0, 0.0, self.config.grasp_height_m], dtype=np.float64))
        else:
            offset = np.array([0.0, 0.0, self.config.grasp_height_m], dtype=np.float64)
        return np.asarray(snap.pos_pelvis + offset, dtype=np.float64)

    def _approach_yaw_and_dir(
        self,
        bottle_xy_pelvis: FloatArray,
        bottle_quat_pelvis: FloatArray,
        tote_xy_pelvis: FloatArray,
    ) -> tuple[float, FloatArray]:
        # Align the Dex1 jaw plane to the bottle's nearest 90° narrow face (70.8 mm wide vs
        # 93.6 mm diagonal at 45°), while guarding against angling inward into the tote wall
        # when the bottle sits right next to the tote rim.
        bottle_yaw = float(
            Rotation.from_quat(bottle_quat_pelvis, scalar_first=True).as_euler("zyx")[0]
        )
        face_yaw = ((bottle_yaw + math.pi / 4.0) % (math.pi / 2.0)) - math.pi / 4.0
        yaw = float(
            np.clip(face_yaw, -self.config.max_wrist_yaw_rad, self.config.max_wrist_yaw_rad)
        )
        if self._hand == 0 and float(bottle_xy_pelvis[1] - tote_xy_pelvis[1]) < 0.225:
            yaw = max(yaw, 0.08)
        elif self._hand == 1 and float(tote_xy_pelvis[1] - bottle_xy_pelvis[1]) < 0.225:
            yaw = min(yaw, -0.08)
        direction = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=np.float64)
        return yaw, direction

    def _desired_torso_pitch(self, target_x_pelvis: float) -> float:
        if self._phase in ("clear_raise", "recover"):
            return 0.0
        return float(np.clip((target_x_pelvis - 0.39) * 0.85, 0.0, 0.22))

    def _apply_servo(
        self,
        desired_grip: FloatArray,
        measured_grip: FloatArray,
        *,
        integrate: bool,
        allow_forward_x_int: bool = True,
    ) -> FloatArray:
        cfg = self.config
        err = desired_grip - measured_grip
        if integrate:
            limit = cfg.max_servo_corr_m / max(cfg.ki_servo, 1e-6)
            for axis in range(3):
                if axis == 0 and not allow_forward_x_int and err[0] > 0.0:
                    continue
                if abs(float(err[axis])) <= cfg.servo_active_band_m:
                    self._integral_err[axis] = float(
                        np.clip(self._integral_err[axis] + err[axis] * cfg.dt_decision_s, -limit, limit)
                    )
        else:
            self._integral_err[:] = 0.0

        corr = np.zeros(3, dtype=np.float64)
        for axis in range(3):
            kp_eff = cfg.kp_servo if abs(float(err[axis])) <= cfg.servo_active_band_m else 0.0
            c = kp_eff * float(err[axis]) + cfg.ki_servo * float(self._integral_err[axis])
            corr[axis] = float(np.clip(c, -cfg.max_servo_corr_m, cfg.max_servo_corr_m))
        return np.asarray(desired_grip + corr, dtype=np.float64)

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if self._goal is None:
            raise RuntimeError("PrivilegedPickTeacher.reset must be called before act")
        if not isinstance(privileged, PrivilegedSnapshot):
            raise TypeError("PrivilegedPickTeacher requires a PrivilegedSnapshot")

        cfg = self.config
        hand = self._hand
        idle = 1 - hand
        target_id = self._goal.target_id
        bottle = privileged.bottles[target_id]
        grasp_pt = self._bottle_grasp_point_pelvis(privileged, target_id)
        measured_grip = proprio.grips[hand]
        pinch_force = float(min(privileged.contacts.bottle_pad_forces[target_id][hand]))
        source_force = float(privileged.contacts.bottle_source_force[target_id])
        lift_m = float(bottle.pos_world[2] - privileged.source_height_m)

        table_z_pelvis = float(privileged.source_height_m - privileged.pelvis_pos_world[2])
        yaw, approach_dir = self._approach_yaw_and_dir(
            grasp_pt[:2], bottle.quat_wxyz_pelvis, privileged.tote.pos_pelvis[:2]
        )
        lateral_dir = np.array([-approach_dir[1], approach_dir[0], 0.0], dtype=np.float64)

        self._phase_time += cfg.dt_decision_s
        opening_active = 1.0
        done = False
        integrate = False
        allow_forward_x_int = True
        desired_grip = grasp_pt.copy()
        desired_yaw = yaw
        desired_pitch_wrist = cfg.wrist_pitch_rad

        if self._phase == "clear_raise":
            clear_y = (
                float(np.clip(grasp_pt[1], 0.20, 0.34))
                if hand == 0
                else float(np.clip(grasp_pt[1], -0.34, -0.20))
            )
            desired_grip = np.array(
                [
                    cfg.clear_x_max_m,
                    clear_y,
                    table_z_pelvis + cfg.clear_z_above_table_m,
                ],
                dtype=np.float64,
            )
            opening_active = 1.0
            if (
                float(measured_grip[2]) >= table_z_pelvis + cfg.grasp_height_m + 0.04
                and float(np.linalg.norm(measured_grip - desired_grip)) < 0.06
            ) or self._phase_time >= 1.1:
                self._enter_phase("pre_approach", reset_integral=True)

        elif self._phase == "pre_approach":
            # Converge tightly onto the bottle's lateral & vertical axis at safe standoff
            # before advancing into the ±9 mm jaw clearance corridor.
            integrate = True
            desired_grip = grasp_pt - cfg.standoff_m * approach_dir
            opening_active = 1.0
            err_vec = desired_grip - measured_grip
            err_along = abs(float(np.dot(err_vec, approach_dir)))
            err_lat = abs(float(np.dot(err_vec, lateral_dir)))
            err_z = abs(float(err_vec[2]))
            if (
                err_lat <= cfg.pre_align_yz_tol_m
                and err_z <= cfg.pre_align_yz_tol_m + 0.004
                and err_along <= cfg.pre_align_x_tol_m
            ):
                self._aligned_steps += 1
            else:
                self._aligned_steps = 0
            if self._aligned_steps >= 2 or self._phase_time >= 2.2:
                # Retain learned steady-state sag integral across the phase boundary!
                self._enter_phase("insert", reset_integral=False)

        elif self._phase == "insert":
            # Glide straight onto the barrel center while keeping lateral/vertical servo locked
            # and preventing forward-X integral windup.
            integrate = True
            allow_forward_x_int = False
            frac = min(1.0, self._phase_time / cfg.insert_ramp_s)
            rem_standoff = (1.0 - frac) * cfg.standoff_m
            desired_grip = grasp_pt + (cfg.seat_forward_m - rem_standoff) * approach_dir
            opening_active = 1.0
            final_seat = grasp_pt + cfg.seat_forward_m * approach_dir
            err_norm = float(np.linalg.norm(measured_grip - final_seat))
            if frac >= 1.0 and err_norm < 0.018:
                self._insert_settled_steps += 1
            else:
                self._insert_settled_steps = 0
            if self._insert_settled_steps >= 2 or self._phase_time >= cfg.insert_ramp_s + 0.7:
                self._close_anchor_grip = final_seat.copy()
                self._enter_phase("close", reset_integral=False)

        elif self._phase == "close":
            integrate = True
            allow_forward_x_int = False
            # Hold the entry grasp pose while closing so closing jaws never sweep sideways
            # into a shifted bottle; abort straight to recover if the target moved out of reach.
            desired_grip = self._close_anchor_grip.copy()
            opening_active = float(np.clip(1.0 - self._phase_time / cfg.close_ramp_s, 0.0, 1.0))
            dist_xy = float(np.linalg.norm(grasp_pt[:2] - self._close_anchor_grip[:2]))
            if dist_xy > 0.045 and self._retries < cfg.max_retries:
                self._recovery_target = (
                    measured_grip
                    - 0.09 * approach_dir
                    + np.array([0.0, 0.0, 0.09], dtype=np.float64)
                )
                self._enter_phase("recover", reset_integral=True)
                opening_active = 1.0
                desired_grip = self._recovery_target.copy()
                integrate = False
            else:
                if pinch_force >= 0.8:
                    self._close_pinch_time += cfg.dt_decision_s
                else:
                    self._close_pinch_time = 0.0

                if self._close_pinch_time >= cfg.close_confirm_s:
                    self._lift_anchor_xy = measured_grip[:2].copy()
                    self._lift_yaw = yaw
                    self._integral_err[:2] *= 0.25
                    self._enter_phase("lift", reset_integral=False)
                elif self._phase_time >= cfg.close_timeout_s:
                    if pinch_force >= 0.5:
                        self._lift_anchor_xy = measured_grip[:2].copy()
                        self._lift_yaw = yaw
                        self._integral_err[:2] *= 0.25
                        self._enter_phase("lift", reset_integral=False)
                    elif self._retries < cfg.max_retries:
                        self._recovery_target = (
                            measured_grip
                            - 0.09 * approach_dir
                            + np.array([0.0, 0.0, 0.09], dtype=np.float64)
                        )
                        self._enter_phase("recover", reset_integral=True)
                    else:
                        self._lift_anchor_xy = measured_grip[:2].copy()
                        self._lift_yaw = yaw
                        self._integral_err[:2] *= 0.25
                        self._enter_phase("lift", reset_integral=False)

        elif self._phase == "lift":
            integrate = True
            desired_yaw = self._lift_yaw
            opening_active = 0.0
            target_z = table_z_pelvis + cfg.lift_clearance_m + cfg.grasp_height_m
            ramp = min(1.0, self._phase_time / 0.85)
            start_z = table_z_pelvis + cfg.grasp_height_m
            # Pull gently back toward open air (-X) while lifting vertically to stay clear
            # of cluttered neighbors behind the bottle and the tote wall alongside it.
            tote_clear_y = 0.0
            if hand == 0 and float(self._lift_anchor_xy[1] - privileged.tote.pos_pelvis[1]) < 0.235:
                tote_clear_y = 0.022
            elif (
                hand == 1
                and float(privileged.tote.pos_pelvis[1] - self._lift_anchor_xy[1]) < 0.235
            ):
                tote_clear_y = -0.022
            desired_grip = np.array(
                [
                    float(self._lift_anchor_xy[0]) - 0.038 * ramp,
                    float(self._lift_anchor_xy[1]) + tote_clear_y * ramp,
                    start_z + ramp * (target_z - start_z),
                ],
                dtype=np.float64,
            )
            if self._phase_time >= 0.65 and (lift_m < 0.04 or pinch_force < 0.35):
                if self._retries < cfg.max_retries:
                    self._recovery_target = (
                        grasp_pt
                        - (cfg.standoff_m + 0.03) * approach_dir
                        + np.array([0.0, 0.0, 0.09], dtype=np.float64)
                    )
                    self._enter_phase("recover", reset_integral=True)
            elif lift_m >= 0.155 and pinch_force >= 0.5 and source_force <= 1e-6:
                self._enter_phase("hold", reset_integral=False)

        elif self._phase == "hold":
            integrate = True
            desired_yaw = self._lift_yaw
            opening_active = 0.0
            target_z = table_z_pelvis + cfg.lift_clearance_m + cfg.grasp_height_m
            tote_clear_y = 0.0
            if hand == 0 and float(self._lift_anchor_xy[1] - privileged.tote.pos_pelvis[1]) < 0.235:
                tote_clear_y = 0.022
            elif (
                hand == 1
                and float(privileged.tote.pos_pelvis[1] - self._lift_anchor_xy[1]) < 0.235
            ):
                tote_clear_y = -0.022
            desired_grip = np.array(
                [
                    float(self._lift_anchor_xy[0]) - 0.038,
                    float(self._lift_anchor_xy[1]) + tote_clear_y,
                    target_z,
                ],
                dtype=np.float64,
            )
            if lift_m >= 0.145 and pinch_force >= 0.5 and source_force <= 1e-6:
                self._hold_time += cfg.dt_decision_s
                if self._hold_time >= cfg.hold_duration_s:
                    done = True
            else:
                self._hold_time = 0.0
                if self._phase_time >= 0.4 and self._retries < cfg.max_retries:
                    self._recovery_target = (
                        grasp_pt
                        - (cfg.standoff_m + 0.03) * approach_dir
                        + np.array([0.0, 0.0, 0.09], dtype=np.float64)
                    )
                    self._enter_phase("recover", reset_integral=True)

        elif self._phase == "recover":
            integrate = False
            opening_active = 1.0
            desired_grip = self._recovery_target.copy()
            dist_from_bottle = float(np.linalg.norm(measured_grip - grasp_pt))
            if (
                self._phase_time >= 0.55
                and proprio.openings[hand] >= 0.85
                and dist_from_bottle >= 0.10
            ) or self._phase_time >= 1.2:
                self._enter_phase("pre_approach", reset_integral=True)

        cmd_grip = self._apply_servo(
            desired_grip,
            measured_grip,
            integrate=integrate,
            allow_forward_x_int=allow_forward_x_int,
        )
        self._last_desired_grip = desired_grip.copy()

        grips = np.zeros((2, 3), dtype=np.float64)
        quats = np.zeros((2, 4), dtype=np.float64)
        grips[hand] = cmd_grip
        grips[idle] = self._idle_grip
        quats[hand] = _wrist_quat_from_yaw_pitch(desired_yaw, desired_pitch_wrist)
        quats[idle] = self._idle_quat

        openings = (opening_active, 1.0) if hand == 0 else (1.0, opening_active)
        torso_pitch = self._desired_torso_pitch(float(grasp_pt[0]))
        return SkillAction.from_grips(
            grips=grips,
            wrist_quat=quats,
            openings=openings,
            pitch=torso_pitch,
            done=done,
        )
