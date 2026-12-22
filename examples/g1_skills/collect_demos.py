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

"""Parallel randomized multi-camera demonstration collector driven by privileged teachers.

Generates disjoint training splits (`seed >= 100_000`) with full physics, delay, and
camera-noise randomization, executes single-pass privileged teachers through the exact
10 Hz SkillChunkExecutor seam, grades outcomes strictly on physical contact/pose rules,
and saves only verified passing episodes as per-frame chunked HDF5 files.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Any

import mujoco
import numpy as np

from examples.g1_skills.benchmarks import (
    SplitName,
    generate_carry_split,
    generate_grasp_tote_split,
    generate_pick_split,
    generate_place_split,
    generate_set_down_tote_split,
    grade_carry,
    grade_grasp_tote,
    grade_pick,
    grade_place,
    grade_set_down_tote,
)
from examples.g1_skills.carry_teacher import CarryTeacherConfig, PrivilegedCarryTeacher
from examples.g1_skills.demo_dataset import save_episode_h5
from examples.g1_skills.harness import (
    G1SkillHarness,
    PerturbationFn,
    load_reference_config,
    sample_live_drift,
)
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher
from examples.g1_skills.tote_skills import (
    PrivilegedGraspToteTeacher,
    PrivilegedSetDownToteTeacher,
)
from examples.g1_skills.visuomotor_codec import DEFAULT_IMAGE_SIZE


def _make_pick_nudge_perturbation(
    target_id: str,
    seed: int,
    *,
    nudge_tick: int,
    dx_m: float,
    dy_m: float,
) -> PerturbationFn:
    """Nudge the target bottle horizontally mid-approach to elicit genuine miss recovery."""
    fired = False

    def _perturb(rel_tick: int, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        nonlocal fired
        if fired or rel_tick != nudge_tick:
            return
        fired = True
        bid = model.body(target_id).id
        j = int(model.body_jntadr[bid])
        if j < 0 or model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
            return
        adr = int(model.jnt_qposadr[j])
        # Only nudge if bottle is still resting near table height (not already lifted).
        if float(data.qpos[adr + 2]) > 0.88:
            return
        data.qpos[adr] += dx_m
        data.qpos[adr + 1] += dy_m
        mujoco.mj_forward(model, data)

    _ = seed
    return _perturb


def _collect_worker_batch(
    skill: str,
    reset_json: str,
    output_dir: str,
    split: SplitName,
    count: int,
    start_idx: int,
    indices: list[int],
    *,
    image_size: tuple[int, int],
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    recovery_fraction: float,
    resume: bool,
    max_seconds: float | None,
    pick_checkpoint: str | None = None,
    pick_exec_horizon: int = 4,
    device: str = "cpu",
    wide: bool = False,
    max_carry_retries: int | None = None,
    teacher_checkpoint: str | None = None,
    live_drift: bool = False,
    ready_stance_prefix_fraction: float = 0.0,
) -> list[dict[str, Any]]:
    base_cfg = load_reference_config(Path(reset_json))
    ep_dir = Path(output_dir) / "episodes"
    ep_dir.mkdir(parents=True, exist_ok=True)
    rows: list[dict[str, Any]] = []

    if skill == "pick":
        all_cases = generate_pick_split(
            base_cfg,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    elif skill == "place":
        all_cases = generate_place_split(
            base_cfg,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    elif skill == "carry":
        all_cases = generate_carry_split(
            base_cfg,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    elif skill == "grasp_tote":
        all_cases = generate_grasp_tote_split(
            base_cfg,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    elif skill == "set_down_tote":
        all_cases = generate_set_down_tote_split(
            base_cfg,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    else:
        raise ValueError(f"Unsupported skill: {skill}")

    selected = [all_cases[i] for i in indices]
    pending = []
    for case in selected:
        ep_path = ep_dir / f"{skill}_{case.case_id}.h5"
        if resume and ep_path.exists():
            rows.append(
                {
                    "case_id": case.case_id,
                    "seed": case.config.seed,
                    "saved": True,
                    "skipped_existing": True,
                    "path": str(ep_path),
                }
            )
        else:
            pending.append((case, ep_path))

    if not pending:
        return rows

    pick_act = None
    if skill == "place" and pick_checkpoint is not None:
        from examples.g1_skills.act_policy import VisuomotorSkillPolicy

        pick_act = VisuomotorSkillPolicy.from_checkpoint(
            pick_checkpoint,
            device=device,
            temporal_ensemble_k=0.0,
            exec_horizon=pick_exec_horizon,
        )

    rl_teacher = None
    if teacher_checkpoint is not None:
        from examples.g1_skills.rl_teachers.rl_teacher_policy import NablaRLTeacherPolicy

        rl_teacher = NablaRLTeacherPolicy(Path(teacher_checkpoint), device=device)

    with G1SkillHarness(base_cfg, render_cameras=True) as harness:
        for case, ep_path in pending:
            t0 = time.perf_counter()
            if skill == "pick":
                policy = PrivilegedPickTeacher(PickTeacherConfig())
                rng = np.random.default_rng([int(case.config.seed), 31337])
                perturb: PerturbationFn | None = None
                nudged = False
                if recovery_fraction > 0.0 and float(rng.random()) < recovery_fraction:
                    angle = float(rng.uniform(0.0, 2.0 * math.pi))
                    mag = float(rng.uniform(0.014, 0.024))
                    nudge_tick = int(rng.integers(20, 38))
                    perturb = _make_pick_nudge_perturbation(
                        case.goal.target_id,
                        int(case.config.seed),
                        nudge_tick=nudge_tick,
                        dx_m=mag * math.cos(angle),
                        dy_m=mag * math.sin(angle),
                    )
                    nudged = True
                res = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=18.0 if max_seconds is None else max_seconds,
                    perturbation_fn=perturb,
                    record_decisions=True,
                    record_privileged=True,
                    deferred_render=True,
                )
                grade = grade_pick(res, case_id=case.case_id)
                passed = grade.passed
                decisions = harness.render_decisions(res.decisions, case.config) if passed else ()
                goal_for_save = case.goal
                extra = {
                    "cluttered": case.cluttered,
                    "hand": case.hand,
                    "nudged": nudged,
                    "retries": policy.retry_count,
                    "grade": grade.to_dict(),
                }
            elif skill == "place":
                pick_pol = pick_act if pick_act is not None else PrivilegedPickTeacher(PickTeacherConfig())
                place_pol = (
                    rl_teacher if rl_teacher is not None else PrivilegedPlaceTeacher(PlaceTeacherConfig())
                )
                stage_results = harness.run_chained_episode(
                    case.config,
                    [
                        (case.pick_goal, pick_pol, 10.0),
                        (case.place_goal, place_pol, 10.0 if max_seconds is None else max_seconds),
                    ],
                    post_done_hold_ticks=25,
                    record_decisions=True,
                    record_privileged=True,
                    hide_privileged=(pick_act is not None, False),
                    render_stages=(pick_act is not None, True),
                    deferred_render=(pick_act is None, True),
                )
                pick_grade = grade_pick(stage_results[0], case_id=case.case_id)
                expected_in_tote = (*case.pre_packed_bottles, case.place_goal.target_id)
                if len(stage_results) >= 2 and pick_grade.passed:
                    place_grade = grade_place(
                        stage_results[1],
                        case_id=case.case_id,
                        expected_in_tote=expected_in_tote,
                        slot_local_xy=case.target_slot_local_xy,
                    )
                    passed = place_grade.passed
                    decisions = (
                        harness.render_decisions(stage_results[1].decisions, case.config)
                        if passed
                        else ()
                    )
                else:
                    place_grade = grade_place(
                        stage_results[-1],
                        case_id=case.case_id,
                        expected_in_tote=expected_in_tote,
                        slot_local_xy=case.target_slot_local_xy,
                    )
                    passed = False
                    decisions = ()
                goal_for_save = case.place_goal
                extra = {
                    "hand": case.hand,
                    "occupancy": case.occupancy,
                    "slot_idx": case.target_slot_idx,
                    "pick_passed": pick_grade.passed,
                    "grade": place_grade.to_dict(),
                }
            elif skill == "grasp_tote":
                if rl_teacher is not None:
                    policy = rl_teacher
                else:
                    carry_cfg = (
                        CarryTeacherConfig(max_rim_retries=max_carry_retries)
                        if max_carry_retries is not None
                        else CarryTeacherConfig()
                    )
                    policy = PrivilegedGraspToteTeacher(carry_cfg)
                drift = sample_live_drift(int(case.config.seed)) if live_drift else None
                rng_pref = np.random.default_rng([int(case.config.seed), 42_911])
                use_prefix = (
                    ready_stance_prefix_fraction > 0.0
                    and float(rng_pref.random()) < ready_stance_prefix_fraction
                )
                if use_prefix:
                    from dimos.robot.unitree.g1.skill_control import SkillGoal
                    from examples.g1_skills.pack_and_deliver import ReadyStancePolicy

                    pref_pitch = float(rng_pref.uniform(-0.02, 0.22))
                    pref_pol = ReadyStancePolicy(
                        retract_s=0.25,
                        lower_s=0.65,
                        max_settle_s=0.35,
                        target_pitch=pref_pitch,
                    )
                    pref_goal = SkillGoal(
                        verb="reset", target_id="ready_stance", metadata={"transition": "ready_stance"}
                    )
                    stage_results = harness.run_chained_episode(
                        case.config,
                        [
                            (pref_goal, pref_pol, 2.5),
                            (case.goal, policy, 18.0 if max_seconds is None else max_seconds),
                        ],
                        post_done_hold_ticks=25,
                        record_decisions=True,
                        record_privileged=True,
                        hide_privileged=(True, False),
                        render_stages=(False, True),
                        deferred_render=(False, True),
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                    )
                    res = stage_results[-1]
                else:
                    res = harness.run_episode(
                        case.config,
                        case.goal,
                        policy,
                        max_seconds=18.0 if max_seconds is None else max_seconds,
                        post_done_hold_ticks=25,
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                        record_decisions=True,
                        record_privileged=True,
                        deferred_render=True,
                    )
                grade = grade_grasp_tote(res, case_id=case.case_id)
                rim_retries = int(getattr(policy, "_rim_retries", 0))
                passed = grade.passed and (
                    max_carry_retries is None or rim_retries <= max_carry_retries
                )
                decisions = harness.render_decisions(res.decisions, case.config) if passed else ()
                goal_for_save = case.goal
                extra = {
                    "final_phase": getattr(policy, "phase", "teacher"),
                    "rim_retries": rim_retries,
                    "live_drift": live_drift,
                    "ready_prefix": use_prefix,
                    "grade": grade.to_dict(),
                }
            elif skill == "set_down_tote":
                if rl_teacher is not None:
                    policy = rl_teacher
                else:
                    policy = PrivilegedSetDownToteTeacher(CarryTeacherConfig())
                res = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=9.0 if max_seconds is None else max_seconds,
                    post_done_hold_ticks=25,
                    stage_set_down=case.staging,
                    record_decisions=True,
                    record_privileged=True,
                    deferred_render=True,
                )
                grade = grade_set_down_tote(
                    res, case_id=case.case_id, goal_xy_m=case.goal_xy_m
                )
                passed = grade.passed
                decisions = harness.render_decisions(res.decisions, case.config) if passed else ()
                goal_for_save = case.goal
                extra = {
                    "final_phase": policy.phase,
                    "goal_xy_m": list(case.goal_xy_m),
                    "grade": grade.to_dict(),
                }
            else:
                carry_cfg = (
                    CarryTeacherConfig(max_rim_retries=max_carry_retries)
                    if max_carry_retries is not None
                    else CarryTeacherConfig()
                )
                policy = PrivilegedCarryTeacher(carry_cfg)
                res = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=56.0 if max_seconds is None else max_seconds,
                    post_done_hold_ticks=25,
                    load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    record_decisions=True,
                    record_privileged=True,
                    deferred_render=True,
                )
                grade = grade_carry(res, case_id=case.case_id)
                passed = grade.passed and (
                    max_carry_retries is None or policy._rim_retries <= max_carry_retries
                )
                decisions = harness.render_decisions(res.decisions, case.config) if passed else ()
                goal_for_save = case.goal
                extra = {
                    "final_phase": policy.phase,
                    "rim_retries": int(policy._rim_retries),
                    "grade": grade.to_dict(),
                }

            saved = False
            if passed and decisions:
                save_episode_h5(
                    ep_path,
                    episode_id=f"{skill}_{case.case_id}",
                    skill=skill,
                    goal=goal_for_save,
                    decisions=decisions,
                    seed=int(case.config.seed),
                    source="teacher",
                    image_size=image_size,
                    extra_attrs=extra,
                )
                saved = True

            rows.append(
                {
                    "case_id": case.case_id,
                    "seed": int(case.config.seed),
                    "passed": passed,
                    "saved": saved,
                    "num_steps": len(decisions),
                    "wall_s": round(time.perf_counter() - t0, 2),
                    "path": str(ep_path) if saved else None,
                }
            )
    return rows


def collect_demos(
    skill: str,
    reset_json: Path,
    output_dir: Path,
    *,
    split: SplitName = "train",
    count: int = 100,
    start_idx: int = 0,
    workers: int = 4,
    image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool = True,
    recovery_fraction: float = 0.25,
    resume: bool = True,
    max_seconds: float | None = None,
    pick_checkpoint: Path | None = None,
    pick_exec_horizon: int = 4,
    device: str = "cpu",
    wide: bool = False,
    max_carry_retries: int | None = None,
    teacher_checkpoint: Path | None = None,
    live_drift: bool = False,
    ready_stance_prefix_fraction: float = 0.0,
) -> dict[str, Any]:
    """Collect multi-camera teacher demonstrations across parallel worker processes."""
    t0 = time.perf_counter()
    output_dir.mkdir(parents=True, exist_ok=True)
    workers = max(1, min(workers, count))
    buckets: list[list[int]] = [[] for _ in range(workers)]
    for i in range(count):
        buckets[i % workers].append(i)

    pick_ckpt_str = None if pick_checkpoint is None else str(pick_checkpoint)
    teacher_ckpt_str = None if teacher_checkpoint is None else str(teacher_checkpoint)
    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _collect_worker_batch(
            skill,
            str(reset_json),
            str(output_dir),
            split,
            count,
            start_idx,
            buckets[0],
            image_size=image_size,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            recovery_fraction=recovery_fraction,
            resume=resume,
            max_seconds=max_seconds,
            pick_checkpoint=pick_ckpt_str,
            pick_exec_horizon=pick_exec_horizon,
            device=device,
            wide=wide,
            max_carry_retries=max_carry_retries,
            teacher_checkpoint=teacher_ckpt_str,
            live_drift=live_drift,
            ready_stance_prefix_fraction=ready_stance_prefix_fraction,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futs = [
                pool.submit(
                    _collect_worker_batch,
                    skill,
                    str(reset_json),
                    str(output_dir),
                    split,
                    count,
                    start_idx,
                    bucket,
                    image_size=image_size,
                    randomize_physics=randomize_physics,
                    randomize_delays=randomize_delays,
                    randomize_camera_noise=randomize_camera_noise,
                    recovery_fraction=recovery_fraction,
                    resume=resume,
                    max_seconds=max_seconds,
                    pick_checkpoint=pick_ckpt_str,
                    pick_exec_horizon=pick_exec_horizon,
                    device=device,
                    wide=wide,
                    max_carry_retries=max_carry_retries,
                    teacher_checkpoint=teacher_ckpt_str,
                    live_drift=live_drift,
                    ready_stance_prefix_fraction=ready_stance_prefix_fraction,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futs:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    saved_count = sum(1 for r in rows if r["saved"])
    total_steps = sum(int(r.get("num_steps", 0)) for r in rows if r["saved"])
    summary = {
        "skill": skill,
        "split": split,
        "start_idx": start_idx,
        "attempted": len(rows),
        "saved": saved_count,
        "yield_rate": round(saved_count / max(1, len(rows)), 4),
        "new_steps": total_steps,
        "image_size": list(image_size),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "randomize_camera_noise": randomize_camera_noise,
        "recovery_fraction": recovery_fraction if skill == "pick" else 0.0,
        "wall_s": round(time.perf_counter() - t0, 2),
        "episodes": rows,
    }
    manifest_path = output_dir / "manifest.json"
    manifest_path.write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Collect randomized multi-camera teacher demos for modular G1 skills"
    )
    parser.add_argument(
        "--skill",
        choices=("pick", "place", "carry", "grasp_tote", "set_down_tote"),
        required=True,
    )
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--split", choices=("train", "dev", "eval"), default="train")
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--start-idx", type=int, default=0)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--image-width", type=int, default=DEFAULT_IMAGE_SIZE[0])
    parser.add_argument("--image-height", type=int, default=DEFAULT_IMAGE_SIZE[1])
    parser.add_argument("--recovery-fraction", type=float, default=0.25)
    parser.add_argument("--max-seconds", type=float, default=None)
    parser.add_argument("--no-physics-rand", action="store_true")
    parser.add_argument("--no-delay-rand", action="store_true")
    parser.add_argument("--no-camera-noise", action="store_true")
    parser.add_argument("--no-resume", action="store_true")
    parser.add_argument("--pick-checkpoint", type=Path, default=None)
    parser.add_argument("--pick-exec-horizon", type=int, default=4)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--wide", action="store_true")
    parser.add_argument("--max-carry-retries", type=int, default=None)
    parser.add_argument("--teacher-checkpoint", type=Path, default=None)
    parser.add_argument("--live-drift", action="store_true")
    parser.add_argument("--ready-stance-prefix-fraction", type=float, default=0.0)
    args = parser.parse_args()

    summary = collect_demos(
        args.skill,
        args.reset_json,
        args.output_dir,
        split=args.split,
        count=args.count,
        start_idx=args.start_idx,
        workers=args.workers,
        image_size=(args.image_width, args.image_height),
        randomize_physics=not args.no_physics_rand,
        randomize_delays=not args.no_delay_rand,
        randomize_camera_noise=not args.no_camera_noise,
        recovery_fraction=args.recovery_fraction,
        resume=not args.no_resume,
        max_seconds=args.max_seconds,
        pick_checkpoint=args.pick_checkpoint,
        pick_exec_horizon=args.pick_exec_horizon,
        device=args.device,
        wide=args.wide,
        max_carry_retries=args.max_carry_retries,
        teacher_checkpoint=args.teacher_checkpoint,
        live_drift=args.live_drift,
        ready_stance_prefix_fraction=args.ready_stance_prefix_fraction,
    )
    print(json.dumps({k: v for k, v in summary.items() if k != "episodes"}, indent=2))


if __name__ == "__main__":
    main()
