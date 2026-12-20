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

"""Parallel single-pass evaluation runner for modular G1 skills.

Designed to work standalone or as a ``dimos.autoresearch.CommandEvaluator`` target:
compiles one MuJoCo plant per worker process and evaluates disjoint randomized splits
with zero test-time rewinding.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import time
from typing import Any

from examples.g1_skills.benchmarks import (
    CarryCase,
    CarryGrade,
    PickGrade,
    PlaceCase,
    PlaceGrade,
    SkillCase,
    SplitName,
    generate_carry_split,
    generate_pick_split,
    generate_place_split,
    grade_carry,
    grade_pick,
    grade_place,
)
from examples.g1_skills.carry_teacher import CarryTeacherConfig, PrivilegedCarryTeacher
from examples.g1_skills.harness import G1SkillHarness, load_reference_config
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher


def _run_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    max_seconds: float,
    teacher_kwargs: dict[str, Any],
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_pick_split(
        base_config,
        split,
        count=count,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
    )
    selected: list[SkillCase] = [all_cases[i] for i in indices]
    teacher_cfg = PickTeacherConfig(**teacher_kwargs)
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=False) as harness:
        for case in selected:
            t0 = time.perf_counter()
            policy = PrivilegedPickTeacher(teacher_cfg)
            result = harness.run_episode(case.config, case.goal, policy, max_seconds=max_seconds)
            grade: PickGrade = grade_pick(result, case_id=case.case_id)
            row = grade.to_dict()
            row.update(
                cluttered=case.cluttered,
                retries=policy.retry_count,
                final_phase=policy.phase,
                completed_by_policy=result.completed_by_policy,
                decisions=result.decision_count,
                wall_s=round(time.perf_counter() - t0, 2),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                delay_steps=case.config.delay_steps,
            )
            rows.append(row)
    return rows


def evaluate_pick(
    reset_json: Path,
    *,
    split: SplitName = "dev",
    count: int = 8,
    workers: int = 1,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    max_seconds: float = 12.0,
    teacher_kwargs: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized Pick episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(teacher_kwargs or {})
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            max_seconds,
            kwargs,
        )
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            futures = [
                pool.submit(
                    _run_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    max_seconds,
                    kwargs,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futures:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    passed = sum(1 for r in rows if r["passed"])
    left_rows = [r for r in rows if r["hand"] == 0]
    right_rows = [r for r in rows if r["hand"] == 1]
    open_rows = [r for r in rows if not r["cluttered"]]
    clut_rows = [r for r in rows if r["cluttered"]]
    retries_used = sum(1 for r in rows if r["retries"] > 0)
    retries_recovered = sum(1 for r in rows if r["retries"] > 0 and r["passed"])

    return {
        "skill": "pick",
        "split": split,
        "count": len(rows),
        "passed": passed,
        "success_rate": round(passed / max(1, len(rows)), 4),
        "left_passed": sum(1 for r in left_rows if r["passed"]),
        "left_total": len(left_rows),
        "right_passed": sum(1 for r in right_rows if r["passed"]),
        "right_total": len(right_rows),
        "open_passed": sum(1 for r in open_rows if r["passed"]),
        "open_total": len(open_rows),
        "cluttered_passed": sum(1 for r in clut_rows if r["passed"]),
        "cluttered_total": len(clut_rows),
        "retries_triggered": retries_used,
        "retries_recovered": retries_recovered,
        "wall_s": round(time.perf_counter() - t_start, 2),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "trials": rows,
    }


def _run_place_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    pick_seconds: float,
    place_seconds: float,
    place_kwargs: dict[str, Any],
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_place_split(
        base_config,
        split,
        count=count,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
    )
    selected: list[PlaceCase] = [all_cases[i] for i in indices]
    place_cfg = PlaceTeacherConfig(**place_kwargs)
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=False) as harness:
        for case in selected:
            t0 = time.perf_counter()
            pick_pol = PrivilegedPickTeacher()
            place_pol = PrivilegedPlaceTeacher(place_cfg)
            stage_results = harness.run_chained_episode(
                case.config,
                [
                    (case.pick_goal, pick_pol, pick_seconds),
                    (case.place_goal, place_pol, place_seconds),
                ],
                post_done_hold_ticks=25,
            )
            pick_grade = grade_pick(stage_results[0], case_id=case.case_id)
            expected_in_tote = (*case.pre_packed_bottles, case.place_goal.target_id)
            if len(stage_results) >= 2:
                place_grade: PlaceGrade = grade_place(
                    stage_results[1],
                    case_id=case.case_id,
                    expected_in_tote=expected_in_tote,
                    slot_local_xy=case.target_slot_local_xy,
                )
            else:
                place_grade = grade_place(
                    stage_results[0],
                    case_id=case.case_id,
                    expected_in_tote=expected_in_tote,
                    slot_local_xy=case.target_slot_local_xy,
                )
            row = place_grade.to_dict()
            row.update(
                pick_passed=pick_grade.passed,
                pick_completed=stage_results[0].completed_by_policy,
                place_reached=len(stage_results) >= 2,
                final_place_phase=place_pol.phase,
                wall_s=round(time.perf_counter() - t0, 2),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                delay_steps=case.config.delay_steps,
            )
            rows.append(row)
    return rows


def evaluate_place(
    reset_json: Path,
    *,
    split: SplitName = "dev",
    count: int = 8,
    workers: int = 1,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    pick_seconds: float = 10.0,
    place_seconds: float = 10.0,
    place_kwargs: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized Pick -> Place episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(place_kwargs or {})
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_place_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            pick_seconds,
            place_seconds,
            kwargs,
        )
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            futures = [
                pool.submit(
                    _run_place_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    pick_seconds,
                    place_seconds,
                    kwargs,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futures:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    passed = sum(1 for r in rows if r["passed"])
    pick_ok = [r for r in rows if r["pick_passed"]]
    place_given_pick = sum(1 for r in pick_ok if r["passed"])
    by_occ: dict[str, str] = {}
    for occ in sorted({int(r["occupancy"]) for r in rows}):
        sub = [r for r in rows if int(r["occupancy"]) == occ]
        by_occ[f"occ{occ}"] = f"{sum(1 for r in sub if r['passed'])}/{len(sub)}"
    left_rows = [r for r in rows if r["hand"] == 0]
    right_rows = [r for r in rows if r["hand"] == 1]

    return {
        "skill": "place",
        "split": split,
        "count": len(rows),
        "end_to_end_passed": passed,
        "end_to_end_rate": round(passed / max(1, len(rows)), 4),
        "pick_passed": len(pick_ok),
        "place_given_pick_passed": place_given_pick,
        "place_given_pick_rate": round(place_given_pick / max(1, len(pick_ok)), 4),
        "left_passed": sum(1 for r in left_rows if r["passed"]),
        "left_total": len(left_rows),
        "right_passed": sum(1 for r in right_rows if r["passed"]),
        "right_total": len(right_rows),
        "by_occupancy": by_occ,
        "wall_s": round(time.perf_counter() - t_start, 2),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "trials": rows,
    }


def _run_carry_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    max_seconds: float,
    carry_kwargs: dict[str, Any],
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_carry_split(
        base_config,
        split,
        count=count,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
    )
    selected: list[CarryCase] = [all_cases[i] for i in indices]
    carry_cfg = CarryTeacherConfig(**carry_kwargs)
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=False) as harness:
        for case in selected:
            t0 = time.perf_counter()
            policy = PrivilegedCarryTeacher(carry_cfg)
            result = harness.run_episode(
                case.config,
                case.goal,
                policy,
                max_seconds=max_seconds,
                post_done_hold_ticks=25,
                load_loose_into_tote_slot=case.sixth_slot_local_xy,
            )
            grade: CarryGrade = grade_carry(result, case_id=case.case_id)
            row = grade.to_dict()
            row.update(
                final_phase=policy.phase,
                completed_by_policy=result.completed_by_policy,
                decisions=result.decision_count,
                wall_s=round(time.perf_counter() - t0, 2),
                tote_mass_scale=round(case.config.tote_mass_scale, 3),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                delay_steps=case.config.delay_steps,
            )
            rows.append(row)
    return rows


def evaluate_carry(
    reset_json: Path,
    *,
    split: SplitName = "dev",
    count: int = 8,
    workers: int = 1,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    max_seconds: float = 56.0,
    carry_kwargs: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized 6-bottle Carry episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(carry_kwargs or {})
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_carry_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            max_seconds,
            kwargs,
        )
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            futures = [
                pool.submit(
                    _run_carry_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    max_seconds,
                    kwargs,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futures:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    passed = sum(1 for r in rows if r["passed"])
    errs_mm = [r["placement_error_m"] * 1000.0 for r in rows if r["tote_on_dest"]]
    mean_err_mm = round(sum(errs_mm) / len(errs_mm), 1) if errs_mm else None

    return {
        "skill": "carry",
        "split": split,
        "count": len(rows),
        "passed": passed,
        "success_rate": round(passed / max(1, len(rows)), 4),
        "tote_on_dest_count": sum(1 for r in rows if r["tote_on_dest"]),
        "all_six_upright_count": sum(1 for r in rows if r["bottles_inside_tote"] == 6),
        "mean_placement_err_mm": mean_err_mm,
        "wall_s": round(time.perf_counter() - t_start, 2),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "trials": rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate modular single-pass G1 skills in Sim2")
    parser.add_argument("--skill", choices=("pick", "place", "carry"), default="pick")
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--split", choices=("dev", "eval"), default="dev")
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--max-seconds", type=float, default=None)
    parser.add_argument("--no-physics-rand", action="store_true")
    parser.add_argument("--no-delay-rand", action="store_true")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    if args.skill == "pick":
        summary = evaluate_pick(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            max_seconds=12.0 if args.max_seconds is None else args.max_seconds,
        )
    elif args.skill == "place":
        summary = evaluate_place(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
        )
    else:
        summary = evaluate_carry(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            max_seconds=56.0 if args.max_seconds is None else args.max_seconds,
        )
    rendered = json.dumps(summary, indent=2)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
