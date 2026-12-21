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

"""Single-pass closed-loop privileged crowded Place teacher over frozen SONIC + Dex1.

Operates strictly at 10 Hz through ``SkillAction.from_grips`` -> ``SkillChunkExecutor``
handling tote occupancies 0..5 across all 6 slots on both hands with zero test-time
rewinding, waist-yaw workspace alignment for center/back slots, live bottle-base
servoing, rim/shoulder-clear release height, and straight vertical withdrawal.
"""

from __future__ import annotations

from dataclasses import dataclass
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

PlacePhase = Literal["carry_over", "align_above", "lower", "release", "withdraw_up"]


@dataclass(frozen=True)
class PlaceTeacherConfig:
    """Physical geometry & closed-loop servo parameters for crowded tote placement."""

    transit_base_z_m: float = 0.260
    carry_ramp_s: float = 1.15
    align_base_z_m: float = 0.205
    align_xy_tol_m: float = 0.010
    align_z_tol_m: float = 0.024
    # Seated bottle caps reach z = 0.179 m above tote base, tote rim sits at 0.1185 m,
    # Dex1 fingers extend 14.5 mm below grip, and dex1/base sits 81 mm behind grip extending
    # 39 mm below the wrist axis. Keeping grip_z >= 0.193 m (front row, pitch 0.10 rad) and
    # >= 0.208 m (back row, pitch 0.18 rad) guarantees:
    #   (a) finger bottoms (>= 0.1785 m) clear ALL seated bottle pump spouts on release/withdraw;
    #   (b) dex1/base clears SouthRim (front row) AND front-row bottle plungers (back row);
    #   (c) bottle base enters cleanly into the pocket before vertical release.
    front_min_grip_z_above_tote_m: float = 0.193
    back_min_grip_z_above_tote_m: float = 0.208
    front_wrist_pitch_rad: float = 0.10
    back_wrist_pitch_rad: float = 0.18
    min_release_base_z_m: float = 0.030
    lower_ramp_s: float = 0.85
    # 0.45 gives crisp ~0.9 rad squeeze on 77 mm Amber; 0.25 matches that squeeze on 60-64 mm Wine/Chestnut.
    hold_opening: float = 0.45
    narrow_hold_opening: float = 0.25
    release_opening: float = 1.00
    release_ramp_s: float = 0.15
    release_timeout_s: float = 1.90
    withdraw_grip_z_above_tote_m: float = 0.295
    withdraw_ramp_s: float = 0.55
    withdraw_hold_s: float = 0.25
    max_waist_yaw_rad: float = 0.18
    waist_yaw_rate_radps: float = 0.45
    kp_servo: float = 0.26
    ki_servo: float = 1.50
    servo_active_band_m: float = 0.095
    max_servo_corr_m: float = 0.085
    dt_decision_s: float = 0.10


def _wrist_quat_from_yaw_pitch(yaw: float, pitch: float) -> FloatArray:
    rot = Rotation.from_euler("zy", [yaw, pitch])
    return np.asarray(rot.as_quat(scalar_first=True), dtype=np.float64)


class PrivilegedPlaceTeacher:
    """Single-pass closed-loop Place teacher inserting a held bottle into any tote slot (occ 0..5)."""

    def __init__(self, config: PlaceTeacherConfig | None = None) -> None:
        self.config = config or PlaceTeacherConfig()
        self._goal: SkillGoal | None = None
        self._hand: int = 0
        self._slot_local_xy: tuple[float, float] = (-0.084, -0.0387)
        self._phase: PlacePhase = "carry_over"
        self._phase_time: float = 0.0
        self._settled_steps: int = 0
        self._release_clear_steps: int = 0
        self._integral_err: FloatArray = np.zeros(3, dtype=np.float64)
        self._idle_grip: FloatArray = np.zeros(3, dtype=np.float64)
        self._idle_quat: FloatArray = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self._held_offset_pelvis: FloatArray = np.array([0.0, 0.0, 0.088], dtype=np.float64)
        self._has_held_offset: bool = False
        self._carry_start_bottle: FloatArray | None = None
        self._release_anchor_grip: FloatArray = np.zeros(3, dtype=np.float64)
        self._release_yaw: float = 0.0
        self._lower_start_base_z: float = 0.205
        self._lower_progress_s: float = 0.0
        self._waist_yaw: float = 0.0
        self._start_wrist_pitch: float = 0.05

    @property
    def phase(self) -> PlacePhase:
        return self._phase

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._goal = goal
        self._hand = int(goal.hand) if goal.hand is not None else 0
        raw_slot = goal.metadata.get("slot_local_xy", (-0.084, -0.0387))
        self._slot_local_xy = (float(raw_slot[0]), float(raw_slot[1]))
        self._phase = "carry_over"
        self._phase_time = 0.0
        self._lower_progress_s = 0.0
        self._settled_steps = 0
        self._release_clear_steps = 0
        self._integral_err = np.zeros(3, dtype=np.float64)
        self._held_offset_pelvis = np.array([0.0, 0.0, 0.088], dtype=np.float64)
        self._has_held_offset = False
        self._carry_start_bottle = None
        self._waist_yaw = float(proprio.encoder_q[12])
        _, start_pitch, _ = Rotation.from_quat(
            proprio.wrist_quat[self._hand], scalar_first=True
        ).as_euler("zyx")
        self._start_wrist_pitch = float(np.clip(start_pitch, -0.35, 0.45))

        idle = 1 - self._hand
        self._idle_grip = proprio.grips[idle].copy()
        self._idle_quat = proprio.wrist_quat[idle].copy()

    def _enter_phase(self, phase: PlacePhase, *, reset_integral: bool = False) -> None:
        self._phase = phase
        self._phase_time = 0.0
        self._lower_progress_s = 0.0
        self._settled_steps = 0
        self._release_clear_steps = 0
        if reset_integral:
            self._integral_err[:] = 0.0

    def _slot_base_pelvis(self, priv: PrivilegedSnapshot) -> tuple[FloatArray, float]:
        """Return exact target slot floor position in pelvis frame and tote yaw error."""
        tote_rot = Rotation.from_quat(priv.tote.quat_wxyz_pelvis, scalar_first=True)
        sx, sy = self._slot_local_xy
        local_pt = np.array([sx, sy, 0.0], dtype=np.float64)
        slot_p = np.asarray(priv.tote.pos_pelvis + tote_rot.apply(local_pt), dtype=np.float64)
        tote_y_in_pelvis = tote_rot.apply(np.array([0.0, 1.0, 0.0], dtype=np.float64))
        tote_yaw_err = float(np.arctan2(tote_y_in_pelvis[1], tote_y_in_pelvis[0]))
        return slot_p, float(np.clip(tote_yaw_err, -0.25, 0.25))

    def _desired_torso_pitch(self, target_x_pelvis: float) -> float:
        return float(np.clip((target_x_pelvis - 0.35) * 1.20, 0.0, 0.34))

    def _step_waist_yaw(self, slot_pelvis: FloatArray) -> float:
        """Rotate waist smoothly toward the active shoulder's reach envelope (no cross-body lock)."""
        cfg = self.config
        if self._hand == 0:
            # Left hand (+Y shoulder): rotate CW (negative yaw) when placing near/across midline.
            desired = float(
                np.clip((float(slot_pelvis[1]) - 0.15) * 1.45, -cfg.max_waist_yaw_rad, 0.05)
            )
        else:
            # Right hand (-Y shoulder): rotate CCW (positive yaw) when placing near/across midline.
            desired = float(
                np.clip((float(slot_pelvis[1]) + 0.15) * 1.45, -0.05, cfg.max_waist_yaw_rad)
            )
        max_step = cfg.waist_yaw_rate_radps * cfg.dt_decision_s
        delta = float(np.clip(desired - self._waist_yaw, -max_step, max_step))
        self._waist_yaw += delta
        return self._waist_yaw

    def _apply_servo(
        self,
        desired_pt: FloatArray,
        measured_pt: FloatArray,
        *,
        integrate_xy: bool,
        integrate_z: bool,
    ) -> FloatArray:
        cfg = self.config
        raw_err = desired_pt - measured_pt
        err = np.clip(raw_err, -cfg.servo_active_band_m, cfg.servo_active_band_m)
        limit = cfg.max_servo_corr_m / max(cfg.ki_servo, 1e-6)
        for axis, do_int in ((0, integrate_xy), (1, integrate_xy), (2, integrate_z)):
            if do_int:
                self._integral_err[axis] = float(
                    np.clip(
                        self._integral_err[axis] + float(err[axis]) * cfg.dt_decision_s,
                        -limit,
                        limit,
                    )
                )
            else:
                self._integral_err[axis] = 0.0
        corr = cfg.kp_servo * err + cfg.ki_servo * self._integral_err
        return np.asarray(
            np.clip(corr, -cfg.max_servo_corr_m, cfg.max_servo_corr_m), dtype=np.float64
        )

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        if self._goal is None:
            raise RuntimeError("PrivilegedPlaceTeacher.reset must be called before act")
        if not isinstance(privileged, PrivilegedSnapshot):
            raise TypeError("PrivilegedPlaceTeacher requires a PrivilegedSnapshot")

        cfg = self.config
        hand = self._hand
        idle = 1 - hand
        target_id = self._goal.target_id
        bottle = privileged.bottles[target_id]
        measured_grip = proprio.grips[hand]
        pinch_force = float(min(privileged.contacts.bottle_pad_forces[target_id][hand]))
        pad_sum = float(sum(privileged.contacts.bottle_pad_forces[target_id][hand]))
        tote_floor_force = float(privileged.contacts.bottle_tote_floor_force[target_id])
        shaft_rad = float(proprio.finger_shaft_rad[hand])

        if self._phase in ("carry_over", "align_above", "lower") and pinch_force >= 0.5:
            live_offset = measured_grip - bottle.pos_pelvis
            if not self._has_held_offset:
                self._held_offset_pelvis = live_offset.copy()
                self._has_held_offset = True
            else:
                self._held_offset_pelvis = 0.8 * self._held_offset_pelvis + 0.2 * live_offset

        slot_pelvis, tote_yaw = self._slot_base_pelvis(privileged)
        tote_z_pelvis = float(privileged.tote.pos_pelvis[2])
        is_back_row = self._slot_local_xy[1] > 0.0
        # Check whether any seated neighbor bottle occupies a pocket near the target slot (or in front
        # of a back-row slot where dex1/base passes). When the local pocket is unobstructed, we can
        # lower deeper and hold the bottle vertical so narrow round-foot Chestnut bottles never bounce
        # and tip on release in empty/sparse totes.
        tote_r_world = Rotation.from_quat(privileged.tote.quat_wxyz_world, scalar_first=True)
        slot_world_xy = privileged.tote.pos_world[:2] + tote_r_world.apply(
            np.array([self._slot_local_xy[0], self._slot_local_xy[1], 0.0], dtype=np.float64)
        )[:2]
        tote_z_world = float(privileged.tote.pos_world[2])
        has_close_neighbor = False
        for bid, b_snap in privileged.bottles.items():
            if bid == target_id:
                continue
            if abs(float(b_snap.pos_world[2]) - tote_z_world) > 0.08:
                continue
            d_tote = float(np.linalg.norm(b_snap.pos_world[:2] - privileged.tote.pos_world[:2]))
            if d_tote > 0.19:
                continue
            d_slot = float(np.linalg.norm(b_snap.pos_world[:2] - slot_world_xy))
            if d_slot < 0.135:
                has_close_neighbor = True
                break
        is_chestnut = "Chestnut" in target_id
        if has_close_neighbor:
            min_grip_z = (
                cfg.back_min_grip_z_above_tote_m if is_back_row else cfg.front_min_grip_z_above_tote_m
            )
            target_pitch_wrist = (
                cfg.back_wrist_pitch_rad if is_back_row else cfg.front_wrist_pitch_rad
            )
        else:
            # Clear the 0.1185 m tote rim without dropping bottles 11-12 cm onto a bare floor.
            min_grip_z = 0.146 if is_chestnut else (0.165 if is_back_row else 0.158)
            target_pitch_wrist = 0.03 if is_chestnut else 0.06
        held_z = float(np.clip(self._held_offset_pelvis[2], 0.045, 0.125))
        release_base_z = max(cfg.min_release_base_z_m, min_grip_z - held_z)
        waist_yaw = self._step_waist_yaw(slot_pelvis)

        self._phase_time += cfg.dt_decision_s
        active_hold_opening = (
            cfg.hold_opening if "Amber" in target_id else cfg.narrow_hold_opening
        )
        opening_active = active_hold_opening
        done = False
        desired_yaw = tote_yaw
        desired_pitch_wrist = target_pitch_wrist

        if self._phase == "carry_over":
            if self._carry_start_bottle is None:
                self._carry_start_bottle = bottle.pos_pelvis.copy()
            frac = min(1.0, self._phase_time / cfg.carry_ramp_s)
            # High-arch transit: climb to transit height in the first 35% of carry_over
            # before sweeping laterally across packed bottle caps.
            z_frac = min(1.0, frac / 0.35)
            desired_pitch_wrist = self._start_wrist_pitch + frac * (
                target_pitch_wrist - self._start_wrist_pitch
            )
            start_z = float(self._carry_start_bottle[2])
            transit_z = max(start_z, tote_z_pelvis + cfg.transit_base_z_m)
            desired_bottle = np.array(
                [
                    float(self._carry_start_bottle[0])
                    + frac * (float(slot_pelvis[0]) - float(self._carry_start_bottle[0])),
                    float(self._carry_start_bottle[1])
                    + frac * (float(slot_pelvis[1]) - float(self._carry_start_bottle[1])),
                    start_z + z_frac * (transit_z - start_z),
                ],
                dtype=np.float64,
            )
            desired_grip = desired_bottle + self._held_offset_pelvis
            corr = self._apply_servo(
                desired_bottle, bottle.pos_pelvis, integrate_xy=False, integrate_z=True
            )
            cmd_grip = desired_grip + corr
            opening_active = active_hold_opening

            xy_err = float(np.linalg.norm(bottle.pos_pelvis[:2] - slot_pelvis[:2]))
            z_above_tote = float(bottle.pos_world[2] - privileged.tote.pos_world[2])
            if (frac >= 1.0 and xy_err <= 0.045 and z_above_tote >= cfg.align_base_z_m - 0.015) or (
                self._phase_time >= cfg.carry_ramp_s + 0.8
            ):
                self._enter_phase("align_above", reset_integral=False)
                self._integral_err[:2] = 0.0

        elif self._phase == "align_above":
            desired_bottle = np.array(
                [slot_pelvis[0], slot_pelvis[1], tote_z_pelvis + cfg.align_base_z_m],
                dtype=np.float64,
            )
            desired_grip = desired_bottle + self._held_offset_pelvis
            corr = self._apply_servo(
                desired_bottle, bottle.pos_pelvis, integrate_xy=True, integrate_z=True
            )
            cmd_grip = desired_grip + corr
            opening_active = active_hold_opening

            xy_err = float(np.linalg.norm(bottle.pos_pelvis[:2] - slot_pelvis[:2]))
            z_err = abs(float(bottle.pos_pelvis[2] - desired_bottle[2]))
            if xy_err <= cfg.align_xy_tol_m and z_err <= cfg.align_z_tol_m:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= 2.6:
                self._lower_start_base_z = float(bottle.pos_world[2] - privileged.tote.pos_world[2])
                self._enter_phase("lower", reset_integral=False)

        elif self._phase == "lower":
            xy_err = float(np.linalg.norm(bottle.pos_pelvis[:2] - slot_pelvis[:2]))
            z_actual = float(bottle.pos_world[2] - privileged.tote.pos_world[2])
            # Only advance vertical descent while horizontally centered over the pocket
            # (never lower onto a neighbor's shoulder during a transient sway).
            if xy_err <= 0.018 or z_actual <= 0.140 or self._phase_time >= cfg.lower_ramp_s + 0.5:
                self._lower_progress_s += cfg.dt_decision_s
            frac = min(1.0, self._lower_progress_s / cfg.lower_ramp_s)
            z_rel = self._lower_start_base_z + frac * (release_base_z - self._lower_start_base_z)
            desired_bottle = np.array(
                [slot_pelvis[0], slot_pelvis[1], tote_z_pelvis + z_rel],
                dtype=np.float64,
            )
            desired_grip = desired_bottle + self._held_offset_pelvis
            corr = self._apply_servo(
                desired_bottle, bottle.pos_pelvis, integrate_xy=True, integrate_z=True
            )
            cmd_grip = desired_grip + corr
            opening_active = active_hold_opening

            if frac >= 1.0 and xy_err <= 0.014 and abs(z_actual - release_base_z) <= 0.018:
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= 2 or self._phase_time >= cfg.lower_ramp_s + 1.2:
                self._release_anchor_grip = cmd_grip.copy()
                self._release_yaw = tote_yaw
                self._enter_phase("release", reset_integral=False)

        elif self._phase == "release":
            desired_yaw = self._release_yaw
            cmd_grip = self._release_anchor_grip.copy()
            opening_active = float(
                active_hold_opening
                + np.clip(self._phase_time / cfg.release_ramp_s, 0.0, 1.0)
                * (cfg.release_opening - active_hold_opening)
            )
            jaw_open = np.isnan(shaft_rad) or shaft_rad >= 4.85
            if pad_sum <= 1e-6 and tote_floor_force > 0.1 and jaw_open:
                self._release_clear_steps += 1
            else:
                self._release_clear_steps = 0
            if self._release_clear_steps >= 2 or self._phase_time >= cfg.release_timeout_s:
                self._enter_phase("withdraw_up", reset_integral=False)

        else:  # withdraw_up
            # Rise straight vertically from the anchored release XY (elevator exit, zero lateral sway)
            # so open fingers clear both the bottle's pump spout and adjacent bottles cleanly.
            desired_yaw = self._release_yaw
            opening_active = cfg.release_opening
            frac = min(1.0, self._phase_time / cfg.withdraw_ramp_s)
            target_z = tote_z_pelvis + cfg.withdraw_grip_z_above_tote_m
            start_z = float(self._release_anchor_grip[2])
            cmd_grip = np.array(
                [
                    float(self._release_anchor_grip[0]),
                    float(self._release_anchor_grip[1]),
                    start_z + frac * (target_z - start_z),
                ],
                dtype=np.float64,
            )

            grip_above_tote = float(measured_grip[2] - tote_z_pelvis)
            tote_contact = float(sum(privileged.contacts.tote_pad_forces[hand])) + float(
                privileged.contacts.tote_other_robot_force
            )
            if (
                frac >= 1.0
                and grip_above_tote >= cfg.withdraw_grip_z_above_tote_m - 0.05
                and pad_sum <= 1e-6
                and tote_contact <= 1e-6
            ):
                self._settled_steps += 1
            else:
                self._settled_steps = 0
            if self._settled_steps >= round(cfg.withdraw_hold_s / cfg.dt_decision_s) or (
                self._phase_time >= cfg.withdraw_ramp_s + 0.9
            ):
                done = True

        grips = np.zeros((2, 3), dtype=np.float64)
        quats = np.zeros((2, 4), dtype=np.float64)
        grips[hand] = cmd_grip
        grips[idle] = self._idle_grip
        quats[hand] = _wrist_quat_from_yaw_pitch(desired_yaw, desired_pitch_wrist)
        quats[idle] = self._idle_quat

        openings = (opening_active, 1.0) if hand == 0 else (1.0, opening_active)
        torso_pitch = self._desired_torso_pitch(float(slot_pelvis[0]))
        return SkillAction.from_grips(
            grips=grips,
            wrist_quat=quats,
            openings=openings,
            pitch=torso_pitch,
            yaw=waist_yaw,
            done=done,
        )
