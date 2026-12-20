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
    PickGrade,
    SkillCase,
    SplitName,
    generate_pick_split,
    grade_pick,
)
from examples.g1_skills.harness import G1SkillHarness, load_reference_config
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher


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


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate modular single-pass G1 skills in Sim2")
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--split", choices=("dev", "eval"), default="dev")
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--max-seconds", type=float, default=12.0)
    parser.add_argument("--no-physics-rand", action="store_true")
    parser.add_argument("--no-delay-rand", action="store_true")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    summary = evaluate_pick(
        args.reset_json,
        split=args.split,
        count=args.count,
        workers=args.workers,
        randomize_physics=not args.no_physics_rand,
        randomize_delays=not args.no_delay_rand,
        max_seconds=args.max_seconds,
    )
    rendered = json.dumps(summary, indent=2)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
