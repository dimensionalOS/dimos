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
from examples.g1_skills.harness import EpisodeResult

SplitName = Literal["dev", "eval"]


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


@dataclass(frozen=True)
class PlaceGrade:
    """Purely physical outcome grading for an isolated Place skill episode."""

    passed: bool
    case_id: str
    target_id: str
    inside_tote: bool
    supported_in_tote: bool
    zero_robot_contact_at_end: bool
    retained_bottles: int
    total_expected_bottles: int
    reasons: tuple[str, ...]


@dataclass(frozen=True)
class CarryGrade:
    """Purely physical outcome grading for an isolated Carry skill episode."""

    passed: bool
    case_id: str
    tote_on_dest: bool
    zero_robot_contact_at_end: bool
    bottles_inside_tote: int
    placement_error_m: float
    reasons: tuple[str, ...]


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
    randomize_physics: bool = True,
    randomize_delays: bool = True,
) -> list[SkillCase]:
    """Generate a deterministic, disjoint dev or eval split of randomized Pick trials.

    Balances left-hand (hand=0) and right-hand (hand=1) targets, and alternates
    open-desk (5 bottles in tote + 1 loose) with cluttered-desk (all 6 bottles on desk).
    """
    seed_base = 10_000 if split == "dev" else 20_000
    cases: list[SkillCase] = []
    base_dump = base_config.model_dump(mode="python")

    for idx in range(count):
        seed = seed_base + idx
        rng = np.random.default_rng(seed)
        hand = idx % 2  # 0 = left (+Y pelvis / low world Y), 1 = right (-Y pelvis / high world Y)
        cluttered = (idx // 2) % 2 == 1

        # Sample valid PackingConfig with rejection if rare random jitter overlaps tote/neighbors.
        cfg: PackingConfig | None = None
        target_id = base_config.bodies.loose if hand == 0 else base_config.bodies.packed[0]
        for _attempt in range(64):
            # Robot start error inside 40 mm circle, start yaw ±0.045 rad.
            r = math.sqrt(float(rng.uniform(0.0, 1.0))) * 0.040
            theta = float(rng.uniform(0.0, 2.0 * math.pi))
            robot_err = (r * math.cos(theta), r * math.sin(theta))
            start_yaw_err = float(rng.uniform(-0.045, 0.045))

            # Tote slight jitter near center of Desk 10.
            tote_xy = (
                -0.600 + float(rng.uniform(-0.025, 0.025)),
                0.520 + float(rng.uniform(-0.020, 0.020)),
            )
            tote_yaw_err = float(rng.uniform(-0.07, 0.07))

            # Target bottle position across wide reachable front/mid desk zone.
            # Robot faces -X from mark (-0.152, 0.520):
            #   pelvis_x ≈ -0.152 - world_x (so world_x in [-0.60, -0.50] => pelvis_x in [0.35, 0.45])
            #   pelvis_y ≈ 0.520 - world_y  (left: world_y in [0.22, 0.34] => pelvis_y in [+0.18, +0.30])
            #                               (right: world_y in [0.70, 0.82] => pelvis_y in [-0.18, -0.30])
            if not cluttered:
                # Single loose bottle (Amber02) placed on either left or right side!
                target_id = base_config.bodies.loose
                tx = float(rng.uniform(-0.605, -0.505))
                ty = (
                    float(rng.uniform(0.225, 0.340))
                    if hand == 0
                    else float(rng.uniform(0.700, 0.815))
                )
                loose_xy = (tx, ty)
                additional_loose: dict[str, tuple[float, float]] = {}
            else:
                # All 6 bottles loose on Desk 10 with jittered positions & yaws.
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
                # Pick front-left (Amber02) on left hand, front-right (Amber01) on right hand.
                target_id = base_config.bodies.loose if hand == 0 else base_config.bodies.packed[0]

            bottle_yaw = float(rng.uniform(-0.12, 0.12))
            packed_yaws = tuple(float(rng.uniform(-math.pi, math.pi)) for _ in range(5))

            bottle_mass_scale = float(rng.uniform(0.80, 1.25)) if randomize_physics else 1.0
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
                "image_delay_ticks": 0,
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


def grade_place(
    result: EpisodeResult,
    *,
    case_id: str = "",
    expected_in_tote: tuple[str, ...] | None = None,
) -> PlaceGrade:
    """Grade an isolated Place episode strictly on physical placement & retention outcomes."""
    target_id = result.goal.target_id
    reasons: list[str] = []
    if result.fault is not None or not result.ticks:
        reasons.append(result.fault or "no ticks recorded")
        return PlaceGrade(
            passed=False,
            case_id=case_id,
            target_id=target_id,
            inside_tote=False,
            supported_in_tote=False,
            zero_robot_contact_at_end=False,
            retained_bottles=0,
            total_expected_bottles=len(expected_in_tote or (target_id,)),
            reasons=tuple(reasons),
        )

    last = result.ticks[-1].privileged
    tote_dims = result.config.site.tote_m
    target_snap = last.bottles[target_id]
    inside_tote = _inside_tote_xy(
        target_snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
    )
    supported_in_tote = last.contacts.bottle_tote_floor_force[target_id] > 0.1
    pad_sum = sum(last.contacts.bottle_pad_forces[target_id][0]) + sum(
        last.contacts.bottle_pad_forces[target_id][1]
    )
    zero_contact = (
        pad_sum <= 1e-6
        and last.contacts.bottle_other_robot_force[target_id] <= 1e-6
        and last.contacts.tote_other_robot_force <= 1e-6
    )

    check_names = expected_in_tote if expected_in_tote is not None else (target_id,)
    retained = 0
    for name in check_names:
        snap = last.bottles[name]
        if (
            _inside_tote_xy(
                snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
            )
            and snap.tilt_deg <= 35.0
        ):
            retained += 1

    if not inside_tote:
        reasons.append("target bottle base not inside tote")
    if not supported_in_tote:
        reasons.append("target bottle not supported on tote floor")
    if not zero_contact:
        reasons.append("robot still contacting bottle or tote after withdrawal")
    if retained < len(check_names):
        reasons.append(f"only {retained}/{len(check_names)} expected bottles retained upright")

    return PlaceGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        target_id=target_id,
        inside_tote=inside_tote,
        supported_in_tote=supported_in_tote,
        zero_robot_contact_at_end=zero_contact,
        retained_bottles=retained,
        total_expected_bottles=len(check_names),
        reasons=tuple(reasons),
    )


def grade_carry(result: EpisodeResult, *, case_id: str = "") -> CarryGrade:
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
            placement_error_m=float("inf"),
            reasons=tuple(reasons),
        )

    last = result.ticks[-1].privileged
    tote_on_dest = last.contacts.tote_dest_force >= 1.0
    tote_pad_sum = sum(last.contacts.tote_pad_forces[0]) + sum(last.contacts.tote_pad_forces[1])
    zero_contact = tote_pad_sum <= 1e-6 and last.contacts.tote_other_robot_force <= 1e-6
    tote_dims = result.config.site.tote_m
    inside_count = sum(
        1
        for snap in last.bottles.values()
        if _inside_tote_xy(
            snap.pos_world[:2], last.tote.pos_world, last.tote.quat_wxyz_world, tote_dims
        )
    )
    goal_xy = np.asarray(result.config.site.goal_xy_m, dtype=np.float64)
    err_m = float(np.linalg.norm(last.tote.pos_world[:2] - goal_xy))

    if not tote_on_dest:
        reasons.append("tote not supported on destination desk")
    if not zero_contact:
        reasons.append("robot still contacting tote at episode end")
    if inside_count < len(last.bottles):
        reasons.append(f"only {inside_count}/{len(last.bottles)} bottles inside tote")

    return CarryGrade(
        passed=len(reasons) == 0,
        case_id=case_id,
        tote_on_dest=tote_on_dest,
        zero_robot_contact_at_end=zero_contact,
        bottles_inside_tote=inside_count,
        placement_error_m=err_m,
        reasons=tuple(reasons),
    )
