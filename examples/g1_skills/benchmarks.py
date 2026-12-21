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

"""Deterministic randomized skill benchmarks and purely physical unit graders."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.evals.environments.g1_packing import PackingConfig
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE
from dimos.robot.unitree.g1.skill_control import SkillGoal
from examples.g1_skills.harness import EpisodeResult, SetDownStagingSpec

SplitName = Literal["train", "dev", "eval"]
PackLayout = Literal["office", "front_arc", "two_loose", "one_loose"]


def _sample_camera_noise(seed: int, *, enabled: bool, wide: bool = False) -> dict[str, Any]:
    """Sample realistic onboard camera delay & RealSense depth noise from an independent RNG."""
    if not enabled:
        return {
            "image_delay_ticks": 0,
            "depth_sigma_m": 0.0,
            "depth_bias_m": 0.0,
            "lost_depth": 0.0,
        }
    cam_rng = np.random.default_rng([int(seed), 9001])
    if wide:
        return {
            "image_delay_ticks": int(cam_rng.integers(1, 6)),
            "depth_sigma_m": float(cam_rng.uniform(0.001, 0.0055)),
            "depth_bias_m": float(cam_rng.uniform(-0.009, 0.009)),
            "lost_depth": float(cam_rng.uniform(0.0, 0.14)),
        }
    return {
        "image_delay_ticks": int(cam_rng.integers(1, 4)),
        "depth_sigma_m": float(cam_rng.uniform(0.001, 0.0035)),
        "depth_bias_m": float(cam_rng.uniform(-0.005, 0.005)),
        "lost_depth": float(cam_rng.uniform(0.0, 0.06)),
    }


@dataclass(frozen=True)
class SkillCase:
    """One deterministic benchmark trial (config + skill goal + split tag)."""

    case_id: str
    split: SplitName
    hand: int
    cluttered: bool
    config: PackingConfig
    goal: SkillGoal


@dataclass(frozen=True)
class PickGrade:
    """Purely physical outcome grading for an isolated Pick skill episode."""

    passed: bool
    case_id: str
    hand: int
    target_id: str
    max_lift_m: float
    final_lift_m: float
    sustained_hold_s: float
    final_held: bool
    pinch_hand: int | None
    max_bilateral_force_n: float
    final_tilt_deg: float
    collateral_knocks: int
    min_pelvis_z_m: float
    elapsed_sim_s: float
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "case_id": self.case_id,
            "hand": self.hand,
            "target_id": self.target_id,
            "max_lift_m": round(self.max_lift_m, 4),
            "final_lift_m": round(self.final_lift_m, 4),
            "sustained_hold_s": round(self.sustained_hold_s, 3),
            "final_held": self.final_held,
            "pinch_hand": self.pinch_hand,
            "max_bilateral_force_n": round(self.max_bilateral_force_n, 3),
            "final_tilt_deg": round(self.final_tilt_deg, 2),
            "collateral_knocks": self.collateral_knocks,
            "min_pelvis_z_m": round(self.min_pelvis_z_m, 4),
            "elapsed_sim_s": round(self.elapsed_sim_s, 3),
            "reasons": list(self.reasons),
        }


TOTE_SLOTS_LOCAL: tuple[tuple[float, float], ...] = (
    # (x_local along tote length [world +Y / pelvis -Y], y_local along tote width [world -X / pelvis +X])
    (-0.084, 0.0387),  # 0: back-left
    (0.0, 0.0387),  # 1: back-center
    (0.084, 0.0387),  # 2: back-right
    (-0.084, -0.0387),  # 3: front-left
    (0.0, -0.0387),  # 4: front-center
    (0.084, -0.0387),  # 5: front-right
)


@dataclass(frozen=True)
class PlaceCase:
    """One deterministic randomized Pick -> Place benchmark trial."""

    case_id: str
    split: SplitName
    hand: int
    occupancy: int
    target_slot_idx: int
    target_slot_local_xy: tuple[float, float]
    pre_packed_bottles: tuple[str, ...]
    config: PackingConfig
    pick_goal: SkillGoal
    place_goal: SkillGoal


@dataclass(frozen=True)
class PlaceGrade:
    """Purely physical outcome grading for an isolated Place skill episode."""

    passed: bool
    case_id: str
    hand: int
    occupancy: int
    target_id: str
    target_slot_idx: int
    inside_tote: bool
    supported_in_tote: bool
    target_upright: bool
    target_tilt_deg: float
    slot_error_m: float
    zero_robot_contact_at_end: bool
    retained_bottles: int
    total_expected_bottles: int
    min_pelvis_z_m: float
    elapsed_sim_s: float
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "case_id": self.case_id,
            "hand": self.hand,
            "occupancy": self.occupancy,
            "target_id": self.target_id,
            "target_slot_idx": self.target_slot_idx,
            "inside_tote": self.inside_tote,
            "supported_in_tote": self.supported_in_tote,
            "target_upright": self.target_upright,
            "target_tilt_deg": round(self.target_tilt_deg, 2),
            "slot_error_m": round(self.slot_error_m, 4),
            "zero_robot_contact_at_end": self.zero_robot_contact_at_end,
            "retained_bottles": self.retained_bottles,
            "total_expected_bottles": self.total_expected_bottles,
            "min_pelvis_z_m": round(self.min_pelvis_z_m, 4),
            "elapsed_sim_s": round(self.elapsed_sim_s, 3),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class CarryCase:
    """One deterministic randomized 6-bottle bimanual Carry benchmark trial."""

    case_id: str
    split: SplitName
    sixth_slot_local_xy: tuple[float, float]
    config: PackingConfig
    goal: SkillGoal


@dataclass(frozen=True)
class GraspToteCase:
    """One deterministic randomized standing 6-bottle ``GraspTote`` trial."""

    case_id: str
    split: SplitName
    sixth_slot_local_xy: tuple[float, float]
    config: PackingConfig
    goal: SkillGoal


@dataclass(frozen=True)
class GraspToteGrade:
    """Purely physical outcome grading for standing ``GraspTote`` (lift + tuck clear of Desk 10)."""

    passed: bool
    case_id: str
    tote_lifted: bool
    both_hands_clamped: bool
    tucked_in_band: bool
    bottles_inside_tote: int
    total_bottles: int
    tote_clearance_m: float
    tote_tilt_deg: float
    min_pelvis_z_m: float
    elapsed_sim_s: float
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "case_id": self.case_id,
            "tote_lifted": self.tote_lifted,
            "both_hands_clamped": self.both_hands_clamped,
            "tucked_in_band": self.tucked_in_band,
            "bottles_inside_tote": self.bottles_inside_tote,
            "total_bottles": self.total_bottles,
            "tote_clearance_m": round(self.tote_clearance_m, 4),
            "tote_tilt_deg": round(self.tote_tilt_deg, 2),
            "min_pelvis_z_m": round(self.min_pelvis_z_m, 4),
            "elapsed_sim_s": round(self.elapsed_sim_s, 3),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class SetDownToteCase:
    """One deterministic randomized standing Desk-11 ``SetDownTote`` trial."""

    case_id: str
    split: SplitName
    sixth_slot_local_xy: tuple[float, float]
    staging: SetDownStagingSpec
    goal_xy_m: tuple[float, float]
    config: PackingConfig
    goal: SkillGoal


@dataclass(frozen=True)
class CarryGrade:
    """Purely physical outcome grading for an isolated Carry skill episode."""

    passed: bool
    case_id: str
    tote_on_dest: bool
    zero_robot_contact_at_end: bool
    bottles_inside_tote: int
    total_bottles: int
    placement_error_m: float
    tote_tilt_deg: float
    min_pelvis_z_m: float
    elapsed_sim_s: float
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "case_id": self.case_id,
            "tote_on_dest": self.tote_on_dest,
            "zero_robot_contact_at_end": self.zero_robot_contact_at_end,
            "bottles_inside_tote": self.bottles_inside_tote,
            "total_bottles": self.total_bottles,
            "placement_error_m": round(self.placement_error_m, 4),
            "tote_tilt_deg": round(self.tote_tilt_deg, 2),
            "min_pelvis_z_m": round(self.min_pelvis_z_m, 4),
            "elapsed_sim_s": round(self.elapsed_sim_s, 3),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class PackStepSpec:
    """One bottle's semantic pick-and-place assignment inside a 6-bottle routine."""

    step_idx: int
    bottle_id: str
    hand: int
    slot_idx: int
    slot_local_xy: tuple[float, float]


@dataclass(frozen=True)
class PackAndDeliverCase:
    """One deterministic randomized end-to-end 6-bottle Pack & Deliver benchmark trial."""

    case_id: str
    split: SplitName
    layout: PackLayout
    config: PackingConfig
    plan: tuple[PackStepSpec, ...]
    carry_goal: SkillGoal


@dataclass(frozen=True)
class PackAndDeliverGrade:
    """Purely physical outcome grading for composed 6-bottle Pack & Deliver."""

    passed: bool
    case_id: str
    layout: PackLayout
    bottles_packed_before_carry: int
    bottles_delivered_upright: int
    total_bottles: int
    carry_reached: bool
    tote_on_dest: bool
    zero_robot_contact_at_end: bool
    placement_error_m: float
    tote_tilt_deg: float
    min_pelvis_z_m: float
    elapsed_sim_s: float
    pick_attempts: int
    pick_retries: int
    place_attempts: int
    stage_count: int
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "case_id": self.case_id,
            "layout": self.layout,
            "bottles_packed_before_carry": self.bottles_packed_before_carry,
            "bottles_delivered_upright": self.bottles_delivered_upright,
            "total_bottles": self.total_bottles,
            "carry_reached": self.carry_reached,
            "tote_on_dest": self.tote_on_dest,
            "zero_robot_contact_at_end": self.zero_robot_contact_at_end,
            "placement_error_m": round(self.placement_error_m, 4),
            "tote_tilt_deg": round(self.tote_tilt_deg, 2),
            "min_pelvis_z_m": round(self.min_pelvis_z_m, 4),
            "elapsed_sim_s": round(self.elapsed_sim_s, 3),
            "pick_attempts": self.pick_attempts,
            "pick_retries": self.pick_retries,
            "place_attempts": self.place_attempts,
            "stage_count": self.stage_count,
            "reasons": list(self.reasons),
        }


def _longest_run(mask: np.ndarray[Any, Any]) -> int:
    if mask.size == 0:
        return 0
    borders = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    if borders.size == 0:
        return 0
    return int(np.diff(borders)[::2].max(initial=0))


def _inside_tote_xy(
    point_world_xy: np.ndarray[Any, Any],
    tote_pos_world: np.ndarray[Any, Any],
    tote_quat_wxyz: np.ndarray[Any, Any],
    tote_dims_m: tuple[float, float, float],
    margin_m: float = 0.015,
) -> bool:
    rot = Rotation.from_quat(tote_quat_wxyz, scalar_first=True)
    delta = np.array(
        [point_world_xy[0] - tote_pos_world[0], point_world_xy[1] - tote_pos_world[1], 0.0],
        dtype=np.float64,
    )
    local = rot.inv().apply(delta)
    length, width, _ = tote_dims_m
    return bool(
        abs(local[0]) <= length / 2.0 - margin_m and abs(local[1]) <= width / 2.0 - margin_m
    )


def generate_pick_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 24,
    *,
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
    wide: bool = False,
) -> list[SkillCase]:
    """Generate a deterministic, disjoint train, dev, or eval split of randomized Pick trials.

    Balances left-hand (hand=0) and right-hand (hand=1) targets, and alternates
    open-desk (5 bottles in tote + 1 loose) with cluttered-desk (all 6 bottles on desk).
    When ``wide=True``, broadens pose, physics, delay, workspace, and cycles all three
    bottle families (Amber, Chestnut, Wine) for true multi-bottle generalization.
    """
    seed_base = {"train": 100_000, "dev": 10_000, "eval": 20_000}[split]
    cases: list[SkillCase] = []
    base_dump = base_config.model_dump(mode="python")
    park_spots = [(-0.88, 0.14), (-0.88, 0.28), (-0.88, 0.88), (-0.88, 0.98)]

    for offset in range(count):
        idx = start_idx + offset
        seed = seed_base + idx
        rng = np.random.default_rng(seed)
        hand = idx % 2  # 0 = left (+Y pelvis / low world Y), 1 = right (-Y pelvis / high world Y)
        cluttered = (idx // 2) % 2 == 1

        # Sample valid PackingConfig with rejection if rare random jitter overlaps tote/neighbors.
        cfg: PackingConfig | None = None
        target_id = base_config.bodies.loose if hand == 0 else base_config.bodies.packed[0]
        for _attempt in range(64):
            r_max = 0.049 if wide else 0.040
            yaw_max = 0.050 if wide else 0.045
            r = math.sqrt(float(rng.uniform(0.0, 1.0))) * r_max
            theta = float(rng.uniform(0.0, 2.0 * math.pi))
            robot_err = (r * math.cos(theta), r * math.sin(theta))
            start_yaw_err = float(rng.uniform(-yaw_max, yaw_max))

            tote_xy = (
                -0.600 + float(rng.uniform(-0.032, 0.032) if wide else rng.uniform(-0.025, 0.025)),
                0.520 + float(rng.uniform(-0.028, 0.028) if wide else rng.uniform(-0.020, 0.020)),
            )
            tote_yaw_err = float(
                rng.uniform(-0.08, 0.08) if wide else rng.uniform(-0.07, 0.07)
            )
            packed_offsets_world = base_config.packed_offsets_m

            if not cluttered:
                # Single loose bottle on either left or right side. In wide mode, cycle all
                # three bottle families (Amber02, Chestnut01/02, Wine01/02) on both hands!
                tx = float(rng.uniform(-0.620, -0.495) if wide else rng.uniform(-0.605, -0.505))
                ty = (
                    float(rng.uniform(0.200, 0.345) if wide else rng.uniform(0.225, 0.340))
                    if hand == 0
                    else float(rng.uniform(0.695, 0.840) if wide else rng.uniform(0.700, 0.815))
                )
                family_idx = (idx // 4) % 3 if wide else 0
                if family_idx == 0:
                    target_id = base_config.bodies.loose
                    loose_xy = (tx, ty)
                    additional_loose: dict[str, tuple[float, float]] = {}
                else:
                    # Target Chestnut (1/3) or Wine (2/4); park Amber02 well out of reach.
                    packed_idx = (1 if hand == 0 else 3) if family_idx == 1 else (2 if hand == 0 else 4)
                    target_id = base_config.bodies.packed[packed_idx]
                    loose_xy = park_spots[(idx + hand) % len(park_spots)]
                    additional_loose = {target_id: (tx, ty)}
            else:
                # All 6 bottles loose on Desk 10 with jittered positions & yaws.
                if wide and (idx // 4) % 2 == 1:
                    # Front-arc clutter matching full 6-bottle Pack & Deliver standing reach!
                    left_front = (-0.515 + float(rng.uniform(-0.025, 0.025)), 0.305 + float(rng.uniform(-0.025, 0.025)))
                    right_front = (-0.515 + float(rng.uniform(-0.025, 0.025)), 0.735 + float(rng.uniform(-0.025, 0.025)))
                    left_mid = (-0.562 + float(rng.uniform(-0.022, 0.022)), 0.208 + float(rng.uniform(-0.020, 0.020)))
                    right_mid = (-0.562 + float(rng.uniform(-0.022, 0.022)), 0.832 + float(rng.uniform(-0.020, 0.020)))
                    left_back = (-0.618 + float(rng.uniform(-0.020, 0.020)), 0.268 + float(rng.uniform(-0.020, 0.020)))
                    right_back = (-0.618 + float(rng.uniform(-0.020, 0.020)), 0.772 + float(rng.uniform(-0.020, 0.020)))
                else:
                    left_front = (
                        -0.550 + float(rng.uniform(-0.030, 0.030)),
                        0.300 + float(rng.uniform(-0.035, 0.025)),
                    )
                    right_front = (
                        -0.550 + float(rng.uniform(-0.030, 0.030)),
                        0.740 + float(rng.uniform(-0.025, 0.035)),
                    )
                    left_mid = (
                        -0.635 + float(rng.uniform(-0.020, 0.020)),
                        0.205 + float(rng.uniform(-0.025, 0.020)),
                    )
                    right_mid = (
                        -0.635 + float(rng.uniform(-0.020, 0.020)),
                        0.835 + float(rng.uniform(-0.020, 0.025)),
                    )
                    left_back = (
                        -0.715 + float(rng.uniform(-0.020, 0.020)),
                        0.300 + float(rng.uniform(-0.020, 0.020)),
                    )
                    right_back = (
                        -0.715 + float(rng.uniform(-0.020, 0.020)),
                        0.740 + float(rng.uniform(-0.020, 0.020)),
                    )
                loose_xy = left_front
                additional_loose = {
                    base_config.bodies.packed[0]: right_front,  # Amber01
                    base_config.bodies.packed[1]: left_mid,  # Chestnut01
                    base_config.bodies.packed[2]: left_back,  # Wine01
                    base_config.bodies.packed[3]: right_mid,  # Chestnut02
                    base_config.bodies.packed[4]: right_back,  # Wine02
                }
                if wide:
                    # Cycle picking Amber (front), Chestnut (mid), and Wine (back, when front_arc) on each side!
                    left_choices = (
                        base_config.bodies.loose,
                        base_config.bodies.packed[1],
                        base_config.bodies.packed[2] if (idx // 4) % 2 == 1 else base_config.bodies.packed[1],
                    )
                    right_choices = (
                        base_config.bodies.packed[0],
                        base_config.bodies.packed[3],
                        base_config.bodies.packed[4] if (idx // 4) % 2 == 1 else base_config.bodies.packed[3],
                    )
                    fam = (idx // 4) % 3
                    target_id = left_choices[fam] if hand == 0 else right_choices[fam]
                else:
                    # Pick front-left (Amber02) on left hand, front-right (Amber01) on right hand.
                    target_id = base_config.bodies.loose if hand == 0 else base_config.bodies.packed[0]

            bottle_yaw = float(rng.uniform(-0.12, 0.12))
            packed_yaws = tuple(float(rng.uniform(-math.pi, math.pi)) for _ in range(5))

            if randomize_physics:
                bottle_mass_scale = float(rng.uniform(0.70, 1.40) if wide else rng.uniform(0.80, 1.25))
                handling_friction = float(rng.uniform(0.70, 1.35) if wide else rng.uniform(0.80, 1.20))
                left_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
                right_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
            else:
                bottle_mass_scale = 1.0
                handling_friction = 1.0
                left_force = 1.0
                right_force = 1.0

            delay_hi = 5 if wide else 3
            pose_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            jaw_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            delay_steps = int(rng.integers(0, 4 if wide else 3)) if randomize_delays else 0

            candidate = {
                **base_dump,
                "seed": seed,
                "profile": "station",
                "tote_xy_m": tote_xy,
                "loose_xy_m": loose_xy,
                "additional_loose_xy_m": additional_loose,
                "packed_offsets_m": packed_offsets_world,
                "robot_error_m": robot_err,
                "start_yaw_error_rad": start_yaw_err,
                "tote_yaw_error_rad": tote_yaw_err,
                "bottle_yaw_rad": bottle_yaw,
                "packed_yaw_rad": packed_yaws,
                "bottle_mass_scale": bottle_mass_scale,
                "handling_friction_scale": handling_friction,
                "left_finger_force_scale": left_force,
                "right_finger_force_scale": right_force,
                "pose_delay_ticks": pose_delay,
                "jaw_delay_ticks": jaw_delay,
                **_sample_camera_noise(seed, enabled=randomize_camera_noise, wide=wide),
                "delay_steps": delay_steps,
            }
            try:
                cfg = PackingConfig.model_validate(candidate)
                break
            except ValueError:
                continue
        if cfg is None:
            raise RuntimeError(f"Failed to sample valid PackingConfig for {split}-{idx}")

        case_id = f"{split}_{idx:03d}_{'L' if hand == 0 else 'R'}_{'clut' if cluttered else 'open'}"
        goal = SkillGoal(
            verb="pick",
            target_id=target_id,
            hand=hand,
            metadata={"case_id": case_id, "cluttered": cluttered},
        )
        cases.append(
            SkillCase(
                case_id=case_id,
                split=split,
                hand=hand,
                cluttered=cluttered,
                config=cfg,
                goal=goal,
            )
        )
    return cases


def grade_pick(
    result: EpisodeResult,
    *,
    case_id: str = "",
    min_lift_m: float = 0.14,
    min_hold_s: float = 0.50,
    min_pinch_force_n: float = 0.50,
    max_collateral_tilt_deg: float = 35.0,
) -> PickGrade:
    """Grade an isolated Pick episode strictly on physical contact and pose outcomes."""
    target_id = result.goal.target_id
    expected_hand = result.goal.hand if result.goal.hand is not None else 0
    reasons: list[str] = []

    if result.fault is not None:
        reasons.append(f"controller fault: {result.fault}")
    if not result.ticks:
        reasons.append("no ticks recorded")
        return PickGrade(
            passed=False,
            case_id=case_id,
            hand=expected_hand,
            target_id=target_id,
            max_lift_m=0.0,
            final_lift_m=0.0,
            sustained_hold_s=0.0,
            final_held=False,
            pinch_hand=None,
            max_bilateral_force_n=0.0,
            final_tilt_deg=180.0,
            collateral_knocks=0,
            min_pelvis_z_m=0.0,
            elapsed_sim_s=result.elapsed_sim_s,
            reasons=tuple(reasons),
        )

    source_z = result.config.site.source.height
    lifts = np.array(
        [rec.privileged.bottles[target_id].pos_world[2] - source_z for rec in result.ticks],
        dtype=np.float64,
    )
    source_forces = np.array(
        [rec.privileged.contacts.bottle_source_force[target_id] for rec in result.ticks],
        dtype=np.float64,
    )
    other_robot = np.array(
        [rec.privileged.contacts.bottle_other_robot_force[target_id] for rec in result.ticks],
        dtype=np.float64,
    )
    left_pinch = np.array(
        [min(rec.privileged.contacts.bottle_pad_forces[target_id][0]) for rec in result.ticks],
        dtype=np.float64,
    )
    right_pinch = np.array(
        [min(rec.privileged.contacts.bottle_pad_forces[target_id][1]) for rec in result.ticks],
        dtype=np.float64,
    )
    pelvis_zs = np.array(
        [float(rec.privileged.pelvis_pos_world[2]) for rec in result.ticks],
        dtype=np.float64,
    )

    # Identify active hand purely from bilateral pinch force (never pool two hands).
    hand_pinch = left_pinch if expected_hand == 0 else right_pinch
    other_hand_pad_sum = np.array(
        [
            sum(rec.privileged.contacts.bottle_pad_forces[target_id][1 - expected_hand])
            for rec in result.ticks
        ],
        dtype=np.float64,
    )
    pinch_hand: int | None = None
    if float(hand_pinch.max()) >= min_pinch_force_n:
        pinch_hand = expected_hand
    elif float((right_pinch if expected_hand == 0 else left_pinch).max()) >= min_pinch_force_n:
        pinch_hand = 1 - expected_hand

    clean_hold_mask = (
        (lifts >= min_lift_m)
        & (source_forces <= 1e-6)
        & (hand_pinch >= min_pinch_force_n)
        & (other_robot <= 1e-6)
        & (other_hand_pad_sum <= 1e-6)
    )
    sustained_ticks = _longest_run(clean_hold_mask)
    sustained_hold_s = sustained_ticks / CONTROL_RATE
    final_held = bool(clean_hold_mask[-1])

    # Check collateral damage to any other bottle at the end of the episode.
    last_priv = result.ticks[-1].privileged
    collateral_knocks = 0
    for name, snap in last_priv.bottles.items():
        if name == target_id:
            continue
        if snap.tilt_deg > max_collateral_tilt_deg or snap.pos_world[2] < source_z - 0.02:
            collateral_knocks += 1

    min_pelvis_z = float(pelvis_zs.min())
    max_lift = float(lifts.max())
    final_lift = float(lifts[-1])
    final_tilt = float(last_priv.bottles[target_id].tilt_deg)
    max_bilateral = float(hand_pinch.max())

    if min_pelvis_z < 0.65:
        reasons.append(f"robot lost balance (min_pelvis_z={min_pelvis_z:.3f}m)")
    if sustained_hold_s < min_hold_s:
        reasons.append(
            f"sustained clean hold {sustained_hold_s:.2f}s < {min_hold_s:.2f}s "
            f"(max_lift={max_lift:.3f}m, max_pinch={max_bilateral:.2f}N)"
        )
    if not final_held:
        reasons.append(
            f"bottle not cleanly held at end (final_lift={final_lift:.3f}m, "
            f"final_pinch={float(hand_pinch[-1]):.2f}N, other_robot={float(other_robot[-1]):.2f}N)"
        )
    if collateral_knocks > 0:
        reasons.append(f"knocked {collateral_knocks} non-target bottle(s)")

    return PickGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        hand=expected_hand,
        target_id=target_id,
        max_lift_m=max_lift,
        final_lift_m=final_lift,
        sustained_hold_s=sustained_hold_s,
        final_held=final_held,
        pinch_hand=pinch_hand,
        max_bilateral_force_n=max_bilateral,
        final_tilt_deg=final_tilt,
        collateral_knocks=collateral_knocks,
        min_pelvis_z_m=min_pelvis_z,
        elapsed_sim_s=result.elapsed_sim_s,
        reasons=tuple(reasons),
    )


def generate_place_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 24,
    *,
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
    wide: bool = False,
) -> list[PlaceCase]:
    """Generate a deterministic, disjoint train, dev, or eval split of randomized Pick -> Place trials.

    Covers occupancies 0..5 (weighted toward crowded 3..5), both hands, and all 6 tote slots,
    with full pose, yaw, mass, friction, finger-force, and latency randomization.
    When ``wide=True``, also cycles held bottles across Amber/Chestnut/Wine (for occ 0..4),
    keeps visible loose desk distractors on 50% of occ < 5 episodes, and widens pose/physics/delays.
    """
    seed_base = {"train": 200_000, "dev": 30_000, "eval": 40_000}[split]
    # Weight heavily toward hardest crowded placements (occupancy 3, 4, 5) while testing 0..2 too.
    occ_cycle = (0, 1, 2, 3, 4, 5, 5, 5)
    left_slots = (0, 1, 3, 4)  # back-left, back-center, front-left, front-center
    right_slots = (2, 1, 5, 4)  # back-right, back-center, front-right, front-center
    # Park unused bottles cleanly out of the active reach corridor on Desk 10.
    park_spots_left = [
        (-0.88, 0.14),
        (-0.88, 0.28),
        (-0.88, 0.42),
        (-0.88, 0.88),
        (-0.88, 0.98),
    ]
    # Realistic foreground Desk 10 loose distractor spots (matching two_loose / front_arc).
    fg_distractors_left = [(-0.545, 0.745), (-0.575, 0.835), (-0.635, 0.775), (-0.585, 0.205), (-0.640, 0.275)]
    fg_distractors_right = [(-0.545, 0.295), (-0.575, 0.205), (-0.635, 0.265), (-0.585, 0.835), (-0.640, 0.765)]
    base_dump = base_config.model_dump(mode="python")
    cases: list[PlaceCase] = []

    for offset in range(count):
        idx = start_idx + offset
        seed = seed_base + idx
        rng = np.random.default_rng(seed)
        hand = idx % 2
        occupancy = occ_cycle[idx % len(occ_cycle)]
        slot_pool = left_slots if hand == 0 else right_slots
        # Shift slot phase each occ_cycle so every (hand, occupancy, slot) pair is covered
        # evenly across 32-case blocks (avoids period-8 aliasing that starved occ=5, slot=3).
        target_slot_idx = slot_pool[((idx // 2) + (idx // len(occ_cycle))) % len(slot_pool)]
        other_slots = [s for s in range(6) if s != target_slot_idx]
        # Pick which `occupancy` of the other 5 slots are occupied (for occupancy=5, all 5!).
        rng.shuffle(other_slots)
        # Keep all 5 packed_offsets_m distinct (PackingConfig requires 5 offsets even for parked ones).
        ordered_5_slots = other_slots
        packed_offsets_world = tuple(
            (-TOTE_SLOTS_LOCAL[s][1], TOTE_SLOTS_LOCAL[s][0]) for s in ordered_5_slots
        )
        packed_names = base_config.bodies.packed
        # In wide mode with occ < 5, cycle picking & placing Amber02, Chestnut01, or Wine01!
        target_id = base_config.bodies.loose
        non_target_packed = list(packed_names)
        if wide and occupancy < 5:
            fam_sel = (idx // 3) % 3
            if fam_sel == 1:
                target_id = packed_names[1]  # Chestnut01
                non_target_packed = [n for n in packed_names if n != target_id]
            elif fam_sel == 2:
                target_id = packed_names[2]  # Wine01
                non_target_packed = [n for n in packed_names if n != target_id]
        in_tote_names = tuple(non_target_packed[:occupancy])
        parked_names = non_target_packed[occupancy:]
        use_fg_distractors = wide and occupancy < 5 and ((idx // 2) % 2 == 1)
        fg_pool = fg_distractors_left if hand == 0 else fg_distractors_right

        cfg: PackingConfig | None = None
        for _attempt in range(64):
            r_max = 0.049 if wide else 0.038
            yaw_max = 0.050 if wide else 0.045
            r = math.sqrt(float(rng.uniform(0.0, 1.0))) * r_max
            theta = float(rng.uniform(0.0, 2.0 * math.pi))
            robot_err = (r * math.cos(theta), r * math.sin(theta))
            start_yaw_err = float(rng.uniform(-yaw_max, yaw_max))

            tote_xy = (
                -0.595 + float(rng.uniform(-0.030, 0.030) if wide else rng.uniform(-0.022, 0.022)),
                0.520 + float(rng.uniform(-0.025, 0.025) if wide else rng.uniform(-0.018, 0.018)),
            )
            tote_yaw_err = float(
                rng.uniform(-0.08, 0.08) if wide else rng.uniform(-0.06, 0.06)
            )

            tx = float(rng.uniform(-0.600, -0.505) if wide else rng.uniform(-0.585, -0.515))
            ty = (
                float(rng.uniform(0.215, 0.335) if wide else rng.uniform(0.235, 0.325))
                if hand == 0
                else float(rng.uniform(0.705, 0.825) if wide else rng.uniform(0.715, 0.805))
            )
            pick_xy = (tx, ty)
            spot_list = fg_pool if use_fg_distractors else park_spots_left
            if target_id == base_config.bodies.loose:
                loose_xy = pick_xy
                additional_loose = {
                    name: (
                        spot_list[k][0] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                        spot_list[k][1] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                    )
                    for k, name in enumerate(parked_names)
                }
            else:
                # Place Amber02 at a distractor/parked spot and target packed bottle at pick_xy.
                loose_xy = (
                    spot_list[0][0] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                    spot_list[0][1] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                )
                additional_loose = {target_id: pick_xy}
                for k, name in enumerate(parked_names):
                    sp = spot_list[(k + 1) % len(spot_list)]
                    additional_loose[name] = (
                        sp[0] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                        sp[1] + (float(rng.uniform(-0.015, 0.015)) if use_fg_distractors else 0.0),
                    )

            bottle_yaw = float(rng.uniform(-0.12, 0.12))
            packed_yaws = tuple(
                float(rng.uniform(-0.30, 0.30) if wide else rng.uniform(-0.12, 0.12))
                for _ in range(5)
            )
            if randomize_physics:
                bottle_mass_scale = float(rng.uniform(0.70, 1.40) if wide else rng.uniform(0.80, 1.25))
                handling_friction = float(rng.uniform(0.70, 1.35) if wide else rng.uniform(0.80, 1.20))
                left_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
                right_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
            else:
                bottle_mass_scale = 1.0
                handling_friction = 1.0
                left_force = 1.0
                right_force = 1.0
            delay_hi = 5 if wide else 3
            pose_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            jaw_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            delay_steps = int(rng.integers(0, 4 if wide else 3)) if randomize_delays else 0

            candidate = {
                **base_dump,
                "seed": seed,
                "profile": "station",
                "tote_xy_m": tote_xy,
                "loose_xy_m": loose_xy,
                "additional_loose_xy_m": additional_loose,
                "packed_offsets_m": packed_offsets_world,
                "robot_error_m": robot_err,
                "start_yaw_error_rad": start_yaw_err,
                "tote_yaw_error_rad": tote_yaw_err,
                "bottle_yaw_rad": bottle_yaw,
                "packed_yaw_rad": packed_yaws,
                "bottle_mass_scale": bottle_mass_scale,
                "handling_friction_scale": handling_friction,
                "left_finger_force_scale": left_force,
                "right_finger_force_scale": right_force,
                "pose_delay_ticks": pose_delay,
                "jaw_delay_ticks": jaw_delay,
                **_sample_camera_noise(seed, enabled=randomize_camera_noise, wide=wide),
                "delay_steps": delay_steps,
            }
            try:
                cfg = PackingConfig.model_validate(candidate)
                break
            except ValueError:
                continue
        if cfg is None:
            raise RuntimeError(f"Failed to sample valid Place PackingConfig for {split}-{idx}")

        slot_xy = TOTE_SLOTS_LOCAL[target_slot_idx]
        case_id = f"{split}_{idx:03d}_{'L' if hand == 0 else 'R'}_occ{occupancy}_s{target_slot_idx}"
        pick_goal = SkillGoal(
            verb="pick",
            target_id=target_id,
            hand=hand,
            metadata={"case_id": case_id},
        )
        place_goal = SkillGoal(
            verb="place",
            target_id=target_id,
            hand=hand,
            metadata={
                "case_id": case_id,
                "occupancy": occupancy,
                "slot_idx": target_slot_idx,
                "slot_local_xy": slot_xy,
            },
        )
        cases.append(
            PlaceCase(
                case_id=case_id,
                split=split,
                hand=hand,
                occupancy=occupancy,
                target_slot_idx=target_slot_idx,
                target_slot_local_xy=slot_xy,
                pre_packed_bottles=in_tote_names,
                config=cfg,
                pick_goal=pick_goal,
                place_goal=place_goal,
            )
        )
    return cases


def grade_place(
    result: EpisodeResult,
    *,
    case_id: str = "",
    expected_in_tote: tuple[str, ...] | None = None,
    slot_local_xy: tuple[float, float] | None = None,
    max_tilt_deg: float = 30.0,
) -> PlaceGrade:
    """Grade an isolated Place episode strictly on physical placement & retention outcomes."""
    target_id = result.goal.target_id
    hand = int(result.goal.hand) if result.goal.hand is not None else 0
    occupancy = int(result.goal.metadata.get("occupancy", len(expected_in_tote or (target_id,)) - 1))
    slot_idx = int(result.goal.metadata.get("slot_idx", -1))
    reasons: list[str] = []
    check_names = expected_in_tote if expected_in_tote is not None else (target_id,)

    if result.fault is not None or not result.ticks:
        reasons.append(result.fault or "no ticks recorded")
        return PlaceGrade(
            passed=False,
            case_id=case_id,
            hand=hand,
            occupancy=occupancy,
            target_id=target_id,
            target_slot_idx=slot_idx,
            inside_tote=False,
            supported_in_tote=False,
            target_upright=False,
            target_tilt_deg=180.0,
            slot_error_m=float("inf"),
            zero_robot_contact_at_end=False,
            retained_bottles=0,
            total_expected_bottles=len(check_names),
            min_pelvis_z_m=0.0,
            elapsed_sim_s=result.elapsed_sim_s,
            reasons=tuple(reasons),
        )

    last = result.ticks[-1].privileged
    tote_dims = result.config.site.tote_m
    target_snap = last.bottles[target_id]
    min_pelvis_z = float(min(rec.privileged.pelvis_pos_world[2] for rec in result.ticks))
    inside_tote = _inside_tote_xy(
        target_snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
    )
    # Must rest on the tote floor (within 20 mm of floor top) with physical support force.
    tote_floor_z = float(last.tote.pos_world[2]) + 0.009
    seated_z = abs(float(target_snap.pos_world[2]) - tote_floor_z) <= 0.025
    supported_in_tote = last.contacts.bottle_tote_floor_force[target_id] > 0.1 and seated_z
    target_upright = float(target_snap.tilt_deg) <= max_tilt_deg

    # Compute horizontal error from requested tote-local slot center if provided.
    slot_err = 0.0
    if slot_local_xy is not None:
        tote_rot = Rotation.from_quat(last.tote.quat_wxyz_world, scalar_first=True)
        slot_world = last.tote.pos_world + tote_rot.apply(
            np.array([slot_local_xy[0], slot_local_xy[1], 0.0], dtype=np.float64)
        )
        slot_err = float(np.linalg.norm(target_snap.pos_world[:2] - slot_world[:2]))

    pad_sum = sum(last.contacts.bottle_pad_forces[target_id][0]) + sum(
        last.contacts.bottle_pad_forces[target_id][1]
    )
    tote_pad_sum = sum(last.contacts.tote_pad_forces[0]) + sum(last.contacts.tote_pad_forces[1])
    zero_contact = (
        pad_sum <= 1e-6
        and tote_pad_sum <= 1e-6
        and last.contacts.bottle_other_robot_force[target_id] <= 1e-6
        and last.contacts.tote_other_robot_force <= 1e-6
    )

    retained = 0
    for name in check_names:
        snap = last.bottles[name]
        if (
            _inside_tote_xy(
                snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
            )
            and snap.tilt_deg <= max_tilt_deg
            and abs(float(snap.pos_world[2]) - tote_floor_z) <= 0.025
        ):
            retained += 1

    if min_pelvis_z < 0.65:
        reasons.append(f"robot lost balance (min_pelvis_z={min_pelvis_z:.3f}m)")
    if not inside_tote:
        reasons.append("target bottle base not inside tote")
    if not supported_in_tote:
        reasons.append(
            f"target bottle not seated on tote floor "
            f"(force={last.contacts.bottle_tote_floor_force[target_id]:.2f}N, "
            f"dz={float(target_snap.pos_world[2]) - tote_floor_z:+.3f}m)"
        )
    if not target_upright:
        reasons.append(f"target bottle tilted ({target_snap.tilt_deg:.1f}deg)")
    if not zero_contact:
        reasons.append("robot still contacting bottle or tote after withdrawal")
    if retained < len(check_names):
        reasons.append(f"only {retained}/{len(check_names)} expected bottles retained upright")

    return PlaceGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        hand=hand,
        occupancy=occupancy,
        target_id=target_id,
        target_slot_idx=slot_idx,
        inside_tote=inside_tote,
        supported_in_tote=supported_in_tote,
        target_upright=target_upright,
        target_tilt_deg=float(target_snap.tilt_deg),
        slot_error_m=slot_err,
        zero_robot_contact_at_end=zero_contact,
        retained_bottles=retained,
        total_expected_bottles=len(check_names),
        min_pelvis_z_m=min_pelvis_z,
        elapsed_sim_s=result.elapsed_sim_s,
        reasons=tuple(reasons),
    )


def generate_carry_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 16,
    *,
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
    wide: bool = False,
) -> list[CarryCase]:
    """Generate a deterministic, disjoint train, dev, or eval split of 6-bottle Carry trials."""
    seed_base = {"train": 300_000, "dev": 50_000, "eval": 60_000}[split]
    base_dump = base_config.model_dump(mode="python")
    cases: list[CarryCase] = []

    for offset in range(count):
        idx = start_idx + offset
        seed = seed_base + idx
        rng = np.random.default_rng(seed)
        # Rotate which slot gets the 6th bottle (loose) while the other 5 are packed_offsets_m.
        sixth_idx = idx % len(TOTE_SLOTS_LOCAL)
        other_slots = [s for s in range(len(TOTE_SLOTS_LOCAL)) if s != sixth_idx]
        packed_offsets_world = tuple(
            (-TOTE_SLOTS_LOCAL[s][1], TOTE_SLOTS_LOCAL[s][0]) for s in other_slots
        )

        cfg: PackingConfig | None = None
        for _attempt in range(64):
            r_max = 0.049 if wide else 0.038
            yaw_max = 0.050 if wide else 0.045
            r = math.sqrt(float(rng.uniform(0.0, 1.0))) * r_max
            theta = float(rng.uniform(0.0, 2.0 * math.pi))
            robot_err = (r * math.cos(theta), r * math.sin(theta))
            start_yaw_err = float(rng.uniform(-yaw_max, yaw_max))

            tote_xy = (
                -0.595 + float(rng.uniform(-0.032, 0.032) if wide else rng.uniform(-0.022, 0.022)),
                0.520 + float(rng.uniform(-0.028, 0.028) if wide else rng.uniform(-0.020, 0.020)),
            )
            tote_yaw_err = float(
                rng.uniform(-0.08, 0.08) if wide else rng.uniform(-0.06, 0.06)
            )
            # Nominal valid loose_xy for PackingConfig validator; harness stages it into 6th slot.
            loose_xy = (-0.550, 0.270)

            bottle_yaw = float(rng.uniform(-0.12, 0.12) if wide else rng.uniform(-0.10, 0.10))
            packed_yaws = tuple(
                float(rng.uniform(-0.25, 0.25) if wide else rng.uniform(-0.10, 0.10))
                for _ in range(5)
            )
            if randomize_physics:
                bottle_mass_scale = float(rng.uniform(0.70, 1.40) if wide else rng.uniform(0.80, 1.25))
                tote_mass_scale = float(rng.uniform(0.70, 1.40) if wide else rng.uniform(0.80, 1.25))
                handling_friction = float(rng.uniform(0.70, 1.35) if wide else rng.uniform(0.80, 1.20))
                left_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
                right_force = float(rng.uniform(0.78, 1.00) if wide else rng.uniform(0.85, 1.00))
            else:
                bottle_mass_scale = 1.0
                tote_mass_scale = 1.0
                handling_friction = 1.0
                left_force = 1.0
                right_force = 1.0
            delay_hi = 5 if wide else 3
            pose_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            jaw_delay = int(rng.integers(0, delay_hi)) if randomize_delays else 0
            delay_steps = int(rng.integers(0, 4 if wide else 3)) if randomize_delays else 0

            candidate = {
                **base_dump,
                "seed": seed,
                "profile": "station",
                "tote_xy_m": tote_xy,
                "loose_xy_m": loose_xy,
                "additional_loose_xy_m": {},
                "packed_offsets_m": packed_offsets_world,
                "robot_error_m": robot_err,
                "start_yaw_error_rad": start_yaw_err,
                "tote_yaw_error_rad": tote_yaw_err,
                "bottle_yaw_rad": bottle_yaw,
                "packed_yaw_rad": packed_yaws,
                "bottle_mass_scale": bottle_mass_scale,
                "tote_mass_scale": tote_mass_scale,
                "handling_friction_scale": handling_friction,
                "left_finger_force_scale": left_force,
                "right_finger_force_scale": right_force,
                "pose_delay_ticks": pose_delay,
                "jaw_delay_ticks": jaw_delay,
                **_sample_camera_noise(seed, enabled=randomize_camera_noise, wide=wide),
                "delay_steps": delay_steps,
            }
            try:
                cfg = PackingConfig.model_validate(candidate)
                break
            except ValueError:
                continue
        if cfg is None:
            raise RuntimeError(f"Failed to sample valid Carry PackingConfig for {split}-{idx}")

        case_id = f"{split}_{idx:03d}_carry6"
        goal = SkillGoal(
            verb="carry",
            target_id=base_config.bodies.tote,
            hand=None,
            metadata={"case_id": case_id, "goal_xy_m": tuple(cfg.site.goal_xy_m)},
        )
        cases.append(
            CarryCase(
                case_id=case_id,
                split=split,
                sixth_slot_local_xy=TOTE_SLOTS_LOCAL[sixth_idx],
                config=cfg,
                goal=goal,
            )
        )
    return cases


def grade_carry(
    result: EpisodeResult,
    *,
    case_id: str = "",
    max_placement_err_m: float = 0.12,
    max_bottle_tilt_deg: float = 35.0,
) -> CarryGrade:
    """Grade an isolated Carry episode strictly on physical delivery to Desk 11."""
    reasons: list[str] = []
    if result.fault is not None or not result.ticks:
        reasons.append(result.fault or "no ticks recorded")
        return CarryGrade(
            passed=False,
            case_id=case_id,
            tote_on_dest=False,
            zero_robot_contact_at_end=False,
            bottles_inside_tote=0,
            total_bottles=0,
            placement_error_m=float("inf"),
            tote_tilt_deg=180.0,
            min_pelvis_z_m=0.0,
            elapsed_sim_s=result.elapsed_sim_s,
            reasons=tuple(reasons),
        )

    last = result.ticks[-1].privileged
    min_pelvis_z = float(min(rec.privileged.pelvis_pos_world[2] for rec in result.ticks))
    tote_on_dest = last.contacts.tote_dest_force >= 1.0 and last.tote.tilt_deg <= 15.0
    tote_pad_sum = sum(last.contacts.tote_pad_forces[0]) + sum(last.contacts.tote_pad_forces[1])
    bottle_robot_sum = sum(
        sum(pads[0]) + sum(pads[1]) for pads in last.contacts.bottle_pad_forces.values()
    ) + sum(last.contacts.bottle_other_robot_force.values())
    zero_contact = (
        tote_pad_sum <= 1e-6
        and last.contacts.tote_other_robot_force <= 1e-6
        and bottle_robot_sum <= 1e-6
    )
    tote_dims = result.config.site.tote_m
    tote_floor_z = float(last.tote.pos_world[2]) + 0.009
    inside_count = sum(
        1
        for snap in last.bottles.values()
        if _inside_tote_xy(
            snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
        )
        and snap.tilt_deg <= max_bottle_tilt_deg
        and abs(float(snap.pos_world[2]) - tote_floor_z) <= 0.030
    )
    goal_xy = np.asarray(result.config.site.goal_xy_m, dtype=np.float64)
    err_m = float(np.linalg.norm(last.tote.pos_world[:2] - goal_xy))

    if min_pelvis_z < 0.65:
        reasons.append(f"robot lost balance (min_pelvis_z={min_pelvis_z:.3f}m)")
    if not tote_on_dest:
        reasons.append(
            f"tote not stably supported on destination desk "
            f"(force={last.contacts.tote_dest_force:.2f}N, tilt={last.tote.tilt_deg:.1f}deg)"
        )
    if not zero_contact:
        reasons.append("robot still contacting tote or bottles at episode end")
    if inside_count < len(last.bottles):
        reasons.append(f"only {inside_count}/{len(last.bottles)} bottles upright inside tote")
    if err_m > max_placement_err_m:
        reasons.append(f"placement error {err_m * 1000:.1f}mm > {max_placement_err_m * 1000:.0f}mm")

    return CarryGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        tote_on_dest=tote_on_dest,
        zero_robot_contact_at_end=zero_contact,
        bottles_inside_tote=inside_count,
        total_bottles=len(last.bottles),
        placement_error_m=err_m,
        tote_tilt_deg=float(last.tote.tilt_deg),
        min_pelvis_z_m=min_pelvis_z,
        elapsed_sim_s=result.elapsed_sim_s,
        reasons=tuple(reasons),
    )


def generate_grasp_tote_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 16,
    *,
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
    wide: bool = False,
) -> list[GraspToteCase]:
    """Generate disjoint standing ``GraspTote`` trials reusing the exact 6-bottle Carry distribution."""
    carry_cases = generate_carry_split(
        base_config,
        split,
        count=count,
        start_idx=start_idx,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
        wide=wide,
    )
    out: list[GraspToteCase] = []
    for c in carry_cases:
        cid = c.case_id.replace("_carry6", "_grasp_tote")
        goal = SkillGoal(
            verb="carry",
            target_id=c.goal.target_id,
            hand=None,
            metadata={**c.goal.metadata, "case_id": cid, "subskill": "grasp_tote"},
        )
        out.append(
            GraspToteCase(
                case_id=cid,
                split=c.split,
                sixth_slot_local_xy=c.sixth_slot_local_xy,
                config=c.config,
                goal=goal,
            )
        )
    return out


def grade_grasp_tote(
    result: EpisodeResult,
    *,
    case_id: str = "",
    min_clearance_m: float = 0.08,
    max_tote_tilt_deg: float = 18.0,
    max_bottle_tilt_deg: float = 35.0,
) -> GraspToteGrade:
    """Grade standing ``GraspTote`` strictly on physical lift, bilateral hold, tuck & 6/6 bottles."""
    reasons: list[str] = []
    if result.fault is not None or not result.ticks:
        reasons.append(result.fault or "no ticks recorded")
        return GraspToteGrade(
            passed=False,
            case_id=case_id,
            tote_lifted=False,
            both_hands_clamped=False,
            tucked_in_band=False,
            bottles_inside_tote=0,
            total_bottles=0,
            tote_clearance_m=0.0,
            tote_tilt_deg=180.0,
            min_pelvis_z_m=0.0,
            elapsed_sim_s=result.elapsed_sim_s,
            reasons=tuple(reasons),
        )

    last_tick = result.ticks[-1]
    last = last_tick.privileged
    min_pelvis_z = float(min(rec.privileged.pelvis_pos_world[2] for rec in result.ticks))
    clearance_m = float(last.tote.pos_world[2]) - float(last.source_height_m)
    tote_lifted = (
        last.contacts.tote_source_force <= 1e-6
        and clearance_m >= min_clearance_m
        and last.tote.tilt_deg <= max_tote_tilt_deg
    )
    left_pad_min = float(min(last.contacts.tote_pad_forces[0]))
    right_pad_min = float(min(last.contacts.tote_pad_forces[1]))
    both_clamped = left_pad_min >= 0.5 and right_pad_min >= 0.5
    grip_mid = 0.5 * (last_tick.proprio.grips[0] + last_tick.proprio.grips[1])
    tucked = (0.24 <= float(grip_mid[0]) <= 0.44) and (0.14 <= float(grip_mid[2]) <= 0.34)

    tote_dims = result.config.site.tote_m
    tote_floor_z = float(last.tote.pos_world[2]) + 0.009
    inside_count = sum(
        1
        for snap in last.bottles.values()
        if _inside_tote_xy(
            snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
        )
        and snap.tilt_deg <= max_bottle_tilt_deg
        and abs(float(snap.pos_world[2]) - tote_floor_z) <= 0.032
    )

    if min_pelvis_z < 0.65:
        reasons.append(f"robot lost balance (min_pelvis_z={min_pelvis_z:.3f}m)")
    if not tote_lifted:
        reasons.append(
            f"tote not lifted clear (source_f={last.contacts.tote_source_force:.2f}N, "
            f"clear={clearance_m:.3f}m, tilt={last.tote.tilt_deg:.1f}deg)"
        )
    if not both_clamped:
        reasons.append(
            f"tote not securely clamped by both hands (L_min={left_pad_min:.2f}N, R_min={right_pad_min:.2f}N)"
        )
    if not tucked:
        reasons.append(
            f"grips not tucked in carry band (mid_x={float(grip_mid[0]):.3f}m, mid_z={float(grip_mid[2]):.3f}m)"
        )
    if inside_count < len(last.bottles):
        reasons.append(f"only {inside_count}/{len(last.bottles)} bottles upright inside tote")

    return GraspToteGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        tote_lifted=tote_lifted,
        both_hands_clamped=both_clamped,
        tucked_in_band=tucked,
        bottles_inside_tote=inside_count,
        total_bottles=len(last.bottles),
        tote_clearance_m=clearance_m,
        tote_tilt_deg=float(last.tote.tilt_deg),
        min_pelvis_z_m=min_pelvis_z,
        elapsed_sim_s=result.elapsed_sim_s,
        reasons=tuple(reasons),
    )


def generate_set_down_tote_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 16,
    *,
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
    wide: bool = False,
) -> list[SetDownToteCase]:
    """Generate disjoint randomized Desk-11 standoff ``SetDownTote`` trials.

    Randomizes both the destination landing zone ``goal_xy_m`` across Desk 11 and the
    robot's arrival standoff pose ``(x, y, yaw)`` + carry tuck height/offset so learned
    ``SetDownTote`` policies generalize across arrival noise and arbitrary landing spots.
    """
    carry_cases = generate_carry_split(
        base_config,
        split,
        count=count,
        start_idx=start_idx,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
        wide=wide,
    )
    out: list[SetDownToteCase] = []
    for c in carry_cases:
        rng = np.random.default_rng([int(c.config.seed), 77_321])
        nom_gx, nom_gy = float(c.config.site.goal_xy_m[0]), float(c.config.site.goal_xy_m[1])
        if wide:
            gx = nom_gx + float(rng.uniform(-0.025, 0.045))
            gy = nom_gy + float(rng.uniform(-0.140, 0.140))
            err_x = float(rng.uniform(-0.035, 0.045))
            err_y = float(rng.uniform(-0.045, 0.045))
            yaw_err = float(rng.uniform(-0.080, 0.080))
            carry_x = float(rng.uniform(0.335, 0.355))
            carry_z = float(rng.uniform(0.220, 0.255))
            tote_yaw_jit = float(rng.uniform(-0.04, 0.04))
        else:
            gx = nom_gx + float(rng.uniform(-0.020, 0.030))
            gy = nom_gy + float(rng.uniform(-0.060, 0.060))
            err_x = float(rng.uniform(-0.035, 0.035))
            err_y = float(rng.uniform(-0.035, 0.035))
            yaw_err = float(rng.uniform(-0.070, 0.070))
            carry_x = float(rng.uniform(0.338, 0.352))
            carry_z = float(rng.uniform(0.220, 0.248))
            tote_yaw_jit = float(rng.uniform(-0.03, 0.03))

        dest_edge_x = float(c.config.site.destination.x[0])
        standoff_x = min(gx - 0.425 + err_x, dest_edge_x - 0.225)
        standoff_xy = (standoff_x, gy + err_y)
        cid = c.case_id.replace("_carry6", "_set_down_tote")
        staging = SetDownStagingSpec(
            standoff_xy_world=standoff_xy,
            standoff_yaw_rad=yaw_err,
            sixth_slot_local_xy=c.sixth_slot_local_xy,
            carry_x_m=carry_x,
            carry_z_m=carry_z,
            tote_yaw_jitter_rad=tote_yaw_jit,
        )
        goal = SkillGoal(
            verb="carry",
            target_id=c.goal.target_id,
            hand=None,
            metadata={
                "case_id": cid,
                "goal_xy_m": (gx, gy),
                "dest_height_m": float(c.config.site.destination.height),
                "subskill": "set_down_tote",
            },
        )
        out.append(
            SetDownToteCase(
                case_id=cid,
                split=c.split,
                sixth_slot_local_xy=c.sixth_slot_local_xy,
                staging=staging,
                goal_xy_m=(gx, gy),
                config=c.config,
                goal=goal,
            )
        )
    return out


def grade_set_down_tote(
    result: EpisodeResult,
    *,
    case_id: str = "",
    goal_xy_m: tuple[float, float] | None = None,
    max_placement_err_m: float = 0.12,
    max_bottle_tilt_deg: float = 35.0,
) -> CarryGrade:
    """Grade standing ``SetDownTote`` strictly on Desk-11 support, zero contact, accuracy & 6/6 bottles."""
    grade = grade_carry(
        result,
        case_id=case_id,
        max_placement_err_m=max_placement_err_m,
        max_bottle_tilt_deg=max_bottle_tilt_deg,
    )
    if goal_xy_m is None or result.fault is not None or not result.ticks:
        return grade
    # Recompute placement error against the trial's randomized goal_xy_m (instead of static site.goal_xy_m).
    last = result.ticks[-1].privileged
    err_m = float(np.linalg.norm(last.tote.pos_world[:2] - np.asarray(goal_xy_m, dtype=np.float64)))
    reasons = [r for r in grade.reasons if not r.startswith("placement error ")]
    if err_m > max_placement_err_m:
        reasons.append(f"placement error {err_m * 1000:.1f}mm > {max_placement_err_m * 1000:.0f}mm")
    return CarryGrade(
        passed=len(reasons) == 0,
        case_id=grade.case_id,
        tote_on_dest=grade.tote_on_dest,
        zero_robot_contact_at_end=grade.zero_robot_contact_at_end,
        bottles_inside_tote=grade.bottles_inside_tote,
        total_bottles=grade.total_bottles,
        placement_error_m=err_m,
        tote_tilt_deg=grade.tote_tilt_deg,
        min_pelvis_z_m=grade.min_pelvis_z_m,
        elapsed_sim_s=grade.elapsed_sim_s,
        reasons=tuple(reasons),
    )


def generate_pack_and_deliver_split(
    base_config: PackingConfig,
    split: SplitName,
    count: int = 8,
    *,
    layout: PackLayout = "office",
    start_idx: int = 0,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = False,
) -> list[PackAndDeliverCase]:
    """Generate deterministic disjoint trials starting with all 6 bottles loose + empty tote.

    Front-to-back loose clearing schedule separating the two wide 70.8 mm Amber bottles across
    distinct columns (>=10-23 mm air gap between every adjacent bottle) and packing back row
    before front row:
      L->s1 (back-center), R->s2 (back-right), L->s0 (back-left),
      R->s4 (front-center), L->s3 (front-left), R->s5 (front-right).
    For ``layout="two_loose"`` (4 narrow bottles pre-packed in s0/s3/s4/s2, 2 loose Ambers),
    packs L->s1 (back-center, occ4->5) then R->s5 (front-right, occ5->6) before Carry.
    """
    seed_base = {"train": 400_000, "dev": 70_000, "eval": 80_000}[split]
    base_dump = base_config.model_dump(mode="python")
    packed_names = base_config.bodies.packed
    cases: list[PackAndDeliverCase] = []

    for offset in range(count):
        idx = start_idx + offset
        seed = seed_base + idx
        rng = np.random.default_rng(seed)

        cfg: PackingConfig | None = None
        for _attempt in range(64):
            r = math.sqrt(float(rng.uniform(0.0, 1.0))) * 0.032
            theta = float(rng.uniform(0.0, 2.0 * math.pi))
            robot_err = (r * math.cos(theta), r * math.sin(theta))
            start_yaw_err = float(rng.uniform(-0.04, 0.04))

            tote_xy = (
                -0.595 + float(rng.uniform(-0.018, 0.018)),
                0.520 + float(rng.uniform(-0.015, 0.015)),
            )
            tote_yaw_err = float(rng.uniform(-0.05, 0.05))

            if layout == "one_loose":
                hand_one = idx % 2
                if hand_one == 0:
                    loose_xy = (
                        -0.540 + float(rng.uniform(-0.025, 0.025)),
                        0.295 + float(rng.uniform(-0.025, 0.020)),
                    )
                    # Pre-pack Amber01->s2, Chestnut01->s0, Wine01->s3, Chestnut02->s4, Wine02->s5;
                    # leaves s1 (back-center, L) open with 10-17 mm air gaps and clean Carry rims.
                    packed_offsets_world = tuple(
                        (-TOTE_SLOTS_LOCAL[s][1], TOTE_SLOTS_LOCAL[s][0]) for s in (2, 0, 3, 4, 5)
                    )
                else:
                    loose_xy = (
                        -0.540 + float(rng.uniform(-0.025, 0.025)),
                        0.745 + float(rng.uniform(-0.020, 0.025)),
                    )
                    # Pre-pack Amber01->s2, Chestnut01->s0, Wine01->s3, Chestnut02->s1, Wine02->s5;
                    # leaves s4 (front-center, R) open with 10-20 mm air gaps and clean Carry rims.
                    packed_offsets_world = tuple(
                        (-TOTE_SLOTS_LOCAL[s][1], TOTE_SLOTS_LOCAL[s][0]) for s in (2, 0, 3, 1, 5)
                    )
                additional_loose = {}
            elif layout == "two_loose":
                left_front = (
                    -0.540 + float(rng.uniform(-0.025, 0.025)),
                    0.295 + float(rng.uniform(-0.025, 0.020)),
                )
                right_front = (
                    -0.540 + float(rng.uniform(-0.025, 0.025)),
                    0.745 + float(rng.uniform(-0.020, 0.025)),
                )
                loose_xy = left_front
                additional_loose = {packed_names[0]: right_front}
                # Stage the 4 narrow bottles in (s0, s3, s4, s2) leaving s1 (L) & s5 (R) open
                # with 10-20 mm air gap around both 70.8 mm Amber bottles; slot s5 entry for
                # packed_names[0] (Amber01) is overridden by additional_loose_xy_m.
                packed_offsets_world = tuple(
                    (-TOTE_SLOTS_LOCAL[s][1], TOTE_SLOTS_LOCAL[s][0]) for s in (5, 0, 3, 4, 2)
                )
            elif layout == "office":
                left_front = (
                    -0.550 + float(rng.uniform(-0.022, 0.022)),
                    0.300 + float(rng.uniform(-0.022, 0.022)),
                )
                right_front = (
                    -0.550 + float(rng.uniform(-0.022, 0.022)),
                    0.740 + float(rng.uniform(-0.022, 0.022)),
                )
                left_mid = (
                    -0.630 + float(rng.uniform(-0.018, 0.018)),
                    0.215 + float(rng.uniform(-0.018, 0.018)),
                )
                right_mid = (
                    -0.630 + float(rng.uniform(-0.018, 0.018)),
                    0.825 + float(rng.uniform(-0.018, 0.018)),
                )
                left_back = (
                    -0.710 + float(rng.uniform(-0.018, 0.018)),
                    0.300 + float(rng.uniform(-0.018, 0.018)),
                )
                right_back = (
                    -0.710 + float(rng.uniform(-0.018, 0.018)),
                    0.740 + float(rng.uniform(-0.018, 0.018)),
                )
                loose_xy = left_front
                additional_loose = {
                    packed_names[0]: right_front,  # Amber01
                    packed_names[1]: left_mid,  # Chestnut01
                    packed_names[2]: left_back,  # Wine01
                    packed_names[3]: right_mid,  # Chestnut02
                    packed_names[4]: right_back,  # Wine02
                }
                packed_offsets_world = base_config.packed_offsets_m
            else:  # front_arc: all 6 bottles within Pick's trained standing reach, clear of tote walls
                left_front = (
                    -0.515 + float(rng.uniform(-0.012, 0.012)),
                    0.305 + float(rng.uniform(-0.012, 0.012)),
                )
                right_front = (
                    -0.515 + float(rng.uniform(-0.012, 0.012)),
                    0.735 + float(rng.uniform(-0.012, 0.012)),
                )
                left_mid = (
                    -0.562 + float(rng.uniform(-0.012, 0.012)),
                    0.208 + float(rng.uniform(-0.012, 0.012)),
                )
                right_mid = (
                    -0.562 + float(rng.uniform(-0.012, 0.012)),
                    0.832 + float(rng.uniform(-0.012, 0.012)),
                )
                left_back = (
                    -0.618 + float(rng.uniform(-0.012, 0.012)),
                    0.268 + float(rng.uniform(-0.012, 0.012)),
                )
                right_back = (
                    -0.618 + float(rng.uniform(-0.012, 0.012)),
                    0.772 + float(rng.uniform(-0.012, 0.012)),
                )
                loose_xy = left_front
                additional_loose = {
                    packed_names[0]: right_front,  # Amber01
                    packed_names[1]: left_mid,  # Chestnut01
                    packed_names[2]: left_back,  # Wine01
                    packed_names[3]: right_mid,  # Chestnut02
                    packed_names[4]: right_back,  # Wine02
                }
                packed_offsets_world = base_config.packed_offsets_m

            bottle_yaw = float(rng.uniform(-0.12, 0.12))
            packed_yaws = tuple(float(rng.uniform(-0.12, 0.12)) for _ in range(5))
            bottle_mass_scale = float(rng.uniform(0.80, 1.25)) if randomize_physics else 1.0
            tote_mass_scale = float(rng.uniform(0.80, 1.25)) if randomize_physics else 1.0
            handling_friction = float(rng.uniform(0.80, 1.20)) if randomize_physics else 1.0
            left_force = float(rng.uniform(0.85, 1.00)) if randomize_physics else 1.0
            right_force = float(rng.uniform(0.85, 1.00)) if randomize_physics else 1.0
            pose_delay = int(rng.integers(0, 3)) if randomize_delays else 0
            jaw_delay = int(rng.integers(0, 3)) if randomize_delays else 0
            delay_steps = int(rng.integers(0, 3)) if randomize_delays else 0

            candidate = {
                **base_dump,
                "seed": seed,
                "profile": "station",
                "tote_xy_m": tote_xy,
                "loose_xy_m": loose_xy,
                "additional_loose_xy_m": additional_loose,
                "packed_offsets_m": packed_offsets_world,
                "robot_error_m": robot_err,
                "start_yaw_error_rad": start_yaw_err,
                "tote_yaw_error_rad": tote_yaw_err,
                "bottle_yaw_rad": bottle_yaw,
                "packed_yaw_rad": packed_yaws,
                "bottle_mass_scale": bottle_mass_scale,
                "tote_mass_scale": tote_mass_scale,
                "handling_friction_scale": handling_friction,
                "left_finger_force_scale": left_force,
                "right_finger_force_scale": right_force,
                "pose_delay_ticks": pose_delay,
                "jaw_delay_ticks": jaw_delay,
                **_sample_camera_noise(seed, enabled=randomize_camera_noise),
                "delay_steps": delay_steps,
            }
            try:
                cfg = PackingConfig.model_validate(candidate)
                break
            except ValueError:
                continue
        if cfg is None:
            raise RuntimeError(
                f"Failed to sample valid PackAndDeliver PackingConfig for {split}-{idx}"
            )

        if layout == "one_loose":
            hand_one = idx % 2
            slot_one = 1 if hand_one == 0 else 4
            case_id = f"{split}_{idx:03d}_pack1_{'L' if hand_one == 0 else 'R'}_one_loose"
            plan: tuple[PackStepSpec, ...] = (
                PackStepSpec(
                    0, base_config.bodies.loose, hand_one, slot_one, TOTE_SLOTS_LOCAL[slot_one]
                ),
            )
        elif layout == "two_loose":
            case_id = f"{split}_{idx:03d}_pack2_two_loose"
            plan = (
                PackStepSpec(0, base_config.bodies.loose, 0, 1, TOTE_SLOTS_LOCAL[1]),
                PackStepSpec(1, packed_names[0], 1, 5, TOTE_SLOTS_LOCAL[5]),
            )
        else:
            case_id = f"{split}_{idx:03d}_pack6_{layout}"
            plan = (
                PackStepSpec(0, base_config.bodies.loose, 0, 1, TOTE_SLOTS_LOCAL[1]),
                PackStepSpec(1, packed_names[0], 1, 2, TOTE_SLOTS_LOCAL[2]),
                PackStepSpec(2, packed_names[1], 0, 0, TOTE_SLOTS_LOCAL[0]),
                PackStepSpec(3, packed_names[3], 1, 4, TOTE_SLOTS_LOCAL[4]),
                PackStepSpec(4, packed_names[2], 0, 3, TOTE_SLOTS_LOCAL[3]),
                PackStepSpec(5, packed_names[4], 1, 5, TOTE_SLOTS_LOCAL[5]),
            )
        carry_goal = SkillGoal(
            verb="carry",
            target_id=base_config.bodies.tote,
            hand=None,
            metadata={"case_id": case_id, "goal_xy_m": tuple(cfg.site.goal_xy_m)},
        )
        cases.append(
            PackAndDeliverCase(
                case_id=case_id,
                split=split,
                layout=layout,
                config=cfg,
                plan=plan,
                carry_goal=carry_goal,
            )
        )
    return cases


def _count_upright_bottles_in_tote(
    priv: Any,
    tote_dims: tuple[float, float, float],
    *,
    max_bottle_tilt_deg: float = 35.0,
) -> int:
    tote_floor_z = float(priv.tote.pos_world[2]) + 0.009
    return sum(
        1
        for snap in priv.bottles.values()
        if _inside_tote_xy(
            snap.pos_world[:2], priv.tote.pos_world, priv.tote.quat_wxyz_world, tote_dims
        )
        and snap.tilt_deg <= max_bottle_tilt_deg
        and abs(float(snap.pos_world[2]) - tote_floor_z) <= 0.030
    )


def grade_pack_and_deliver(
    stage_results: list[EpisodeResult],
    *,
    case_id: str = "",
    layout: PackLayout = "office",
    max_placement_err_m: float = 0.12,
    max_bottle_tilt_deg: float = 35.0,
) -> PackAndDeliverGrade:
    """Grade a composed 6-bottle Pack & Deliver episode strictly on physical outcomes."""
    reasons: list[str] = []
    if not stage_results or not any(r.ticks for r in stage_results):
        return PackAndDeliverGrade(
            passed=False,
            case_id=case_id,
            layout=layout,
            bottles_packed_before_carry=0,
            bottles_delivered_upright=0,
            total_bottles=6,
            carry_reached=False,
            tote_on_dest=False,
            zero_robot_contact_at_end=False,
            placement_error_m=float("inf"),
            tote_tilt_deg=180.0,
            min_pelvis_z_m=0.0,
            elapsed_sim_s=0.0,
            pick_attempts=0,
            pick_retries=0,
            place_attempts=0,
            stage_count=len(stage_results),
            reasons=("no stages recorded",),
        )

    faults = [r.fault for r in stage_results if r.fault is not None]
    if faults:
        reasons.append(f"controller fault: {faults[0]}")

    total_sim_s = sum(float(r.elapsed_sim_s) for r in stage_results)
    min_pelvis_z = min(
        float(rec.privileged.pelvis_pos_world[2])
        for r in stage_results
        for rec in r.ticks
    )
    pick_attempts = sum(1 for r in stage_results if r.goal.verb == "pick")
    pick_retries = sum(
        1 for r in stage_results if r.goal.verb == "pick" and r.goal.metadata.get("retry", 0) > 0
    )
    place_attempts = sum(
        1
        for r in stage_results
        if r.goal.verb == "place" and "transition" not in r.goal.metadata
    )

    carry_stages = [r for r in stage_results if r.goal.verb == "carry" and r.ticks]
    carry_reached = bool(carry_stages)

    tote_dims = stage_results[-1].config.site.tote_m
    if carry_reached:
        pre_carry_priv = carry_stages[0].ticks[0].privileged
    else:
        pre_carry_priv = stage_results[-1].ticks[-1].privileged
    bottles_packed_before_carry = _count_upright_bottles_in_tote(
        pre_carry_priv, tote_dims, max_bottle_tilt_deg=max_bottle_tilt_deg
    )

    last_stage = next(r for r in reversed(stage_results) if r.ticks)
    last = last_stage.ticks[-1].privileged
    total_bottles = len(last.bottles)
    tote_on_dest = last.contacts.tote_dest_force >= 1.0 and last.tote.tilt_deg <= 15.0
    tote_pad_sum = sum(last.contacts.tote_pad_forces[0]) + sum(last.contacts.tote_pad_forces[1])
    bottle_robot_sum = sum(
        sum(pads[0]) + sum(pads[1]) for pads in last.contacts.bottle_pad_forces.values()
    ) + sum(last.contacts.bottle_other_robot_force.values())
    zero_contact = (
        tote_pad_sum <= 1e-6
        and last.contacts.tote_other_robot_force <= 1e-6
        and bottle_robot_sum <= 1e-6
    )
    bottles_delivered = _count_upright_bottles_in_tote(
        last, tote_dims, max_bottle_tilt_deg=max_bottle_tilt_deg
    )
    goal_xy = np.asarray(last_stage.config.site.goal_xy_m, dtype=np.float64)
    err_m = float(np.linalg.norm(last.tote.pos_world[:2] - goal_xy))

    if min_pelvis_z < 0.65:
        reasons.append(f"robot lost balance (min_pelvis_z={min_pelvis_z:.3f}m)")
    if not carry_reached:
        reasons.append("carry stage never reached")
    if not tote_on_dest:
        reasons.append(
            f"tote not stably supported on destination desk "
            f"(force={last.contacts.tote_dest_force:.2f}N, tilt={last.tote.tilt_deg:.1f}deg)"
        )
    if not zero_contact:
        reasons.append("robot still contacting tote or bottles at episode end")
    if bottles_delivered < total_bottles:
        reasons.append(
            f"only {bottles_delivered}/{total_bottles} bottles upright inside tote at end "
            f"({bottles_packed_before_carry}/{total_bottles} before carry)"
        )
    if err_m > max_placement_err_m:
        reasons.append(f"placement error {err_m * 1000:.1f}mm > {max_placement_err_m * 1000:.0f}mm")

    return PackAndDeliverGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        layout=layout,
        bottles_packed_before_carry=bottles_packed_before_carry,
        bottles_delivered_upright=bottles_delivered,
        total_bottles=total_bottles,
        carry_reached=carry_reached,
        tote_on_dest=tote_on_dest,
        zero_robot_contact_at_end=zero_contact,
        placement_error_m=err_m,
        tote_tilt_deg=float(last.tote.tilt_deg),
        min_pelvis_z_m=min_pelvis_z,
        elapsed_sim_s=total_sim_s,
        pick_attempts=pick_attempts,
        pick_retries=pick_retries,
        place_attempts=place_attempts,
        stage_count=len(stage_results),
        reasons=tuple(reasons),
    )
