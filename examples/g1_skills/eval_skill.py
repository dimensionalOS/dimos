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

"""Parallel single-pass evaluation runner for modular G1 skills (privileged or camera-only ACT).

Compiles one MuJoCo plant (and Filament camera renderer when evaluating visuomotor ACT
policies) per worker process and grades disjoint randomized splits strictly on physical
contact and pose outcomes with zero test-time rewinding.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import time
from typing import Any, Literal

from dimos.robot.unitree.g1.skill_control import SkillPolicy
from examples.g1_skills.act_policy import VisuomotorSkillPolicy
from examples.g1_skills.benchmarks import (
    CarryCase,
    CarryGrade,
    GraspToteCase,
    GraspToteGrade,
    PickGrade,
    PlaceCase,
    PlaceGrade,
    SetDownToteCase,
    SkillCase,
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
from examples.g1_skills.harness import G1SkillHarness, load_reference_config, sample_live_drift
from examples.g1_skills.pack_and_deliver import ReadyStancePolicy
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher
from examples.g1_skills.tote_skills import (
    ComposedDeliverTotePolicy,
    PrivilegedGraspToteTeacher,
    PrivilegedSetDownToteTeacher,
    WalkWithToteConfig,
    WalkWithTotePolicy,
)

PolicyKind = Literal["privileged", "act", "composed", "nabla_rl"]


def _load_act_if_needed(
    policy_kind: PolicyKind,
    checkpoint: str | None,
    *,
    device: str,
    temporal_ensemble_k: float,
    exec_horizon: int,
) -> VisuomotorSkillPolicy | None:
    if policy_kind != "act":
        return None
    if checkpoint is None:
        raise ValueError("--checkpoint is required when --policy=act")
    return VisuomotorSkillPolicy.from_checkpoint(
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )


def _run_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    max_seconds: float,
    teacher_kwargs: dict[str, Any],
    *,
    policy_kind: PolicyKind = "privileged",
    checkpoint: str | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_pick_split(
        base_config,
        split,
        count=count,
        start_idx=start_idx,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
        wide=wide,
    )
    selected: list[SkillCase] = [all_cases[i] for i in indices]
    teacher_cfg = PickTeacherConfig(**teacher_kwargs)
    act_policy = _load_act_if_needed(
        policy_kind,
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )
    render_cameras = policy_kind == "act"
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=render_cameras) as harness:
        for case in selected:
            t0 = time.perf_counter()
            if act_policy is not None:
                policy: SkillPolicy = act_policy
                retries = 0
                final_phase = "act"
            else:
                teacher = PrivilegedPickTeacher(teacher_cfg)
                policy = teacher
                retries = 0
                final_phase = ""
            result = harness.run_episode(
                case.config,
                case.goal,
                policy,
                max_seconds=max_seconds,
                hide_privileged=render_cameras,
            )
            if isinstance(policy, PrivilegedPickTeacher):
                retries = policy.retry_count
                final_phase = policy.phase
            grade: PickGrade = grade_pick(result, case_id=case.case_id)
            row = grade.to_dict()
            row.update(
                policy=policy_kind,
                cluttered=case.cluttered,
                retries=retries,
                final_phase=final_phase,
                completed_by_policy=result.completed_by_policy,
                decisions=result.decision_count,
                wall_s=round(time.perf_counter() - t0, 2),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                image_delay_ticks=case.config.image_delay_ticks,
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
    randomize_camera_noise: bool | None = None,
    max_seconds: float = 12.0,
    teacher_kwargs: dict[str, Any] | None = None,
    policy_kind: PolicyKind = "privileged",
    checkpoint: Path | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized Pick episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(teacher_kwargs or {})
    cam_noise = (policy_kind == "act") if randomize_camera_noise is None else randomize_camera_noise
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    ckpt_str = None if checkpoint is None else str(checkpoint)
    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            cam_noise,
            max_seconds,
            kwargs,
            policy_kind=policy_kind,
            checkpoint=ckpt_str,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            wide=wide,
            start_idx=start_idx,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futures = [
                pool.submit(
                    _run_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    cam_noise,
                    max_seconds,
                    kwargs,
                    policy_kind=policy_kind,
                    checkpoint=ckpt_str,
                    device=device,
                    temporal_ensemble_k=temporal_ensemble_k,
                    exec_horizon=exec_horizon,
                    wide=wide,
                    start_idx=start_idx,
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
        "policy": policy_kind,
        "checkpoint": ckpt_str,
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
        "randomize_camera_noise": cam_noise,
        "trials": rows,
    }


def _run_place_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    pick_seconds: float,
    place_seconds: float,
    place_kwargs: dict[str, Any],
    *,
    policy_kind: PolicyKind = "privileged",
    checkpoint: str | None = None,
    pick_checkpoint: str | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    pick_exec_horizon: int | None = None,
    wide: bool = False,
    start_idx: int = 0,
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_place_split(
        base_config,
        split,
        count=count,
        start_idx=start_idx,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
        wide=wide,
    )
    selected: list[PlaceCase] = [all_cases[i] for i in indices]
    place_cfg = PlaceTeacherConfig(**place_kwargs)
    place_act = _load_act_if_needed(
        policy_kind,
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )
    place_rl: SkillPolicy | None = None
    if policy_kind == "nabla_rl":
        if checkpoint is None:
            raise ValueError("--checkpoint is required for --policy nabla_rl")
        from examples.g1_skills.rl_teachers.rl_teacher_policy import NablaRLTeacherPolicy

        place_rl = NablaRLTeacherPolicy(Path(checkpoint), device=device)
    pick_act = (
        VisuomotorSkillPolicy.from_checkpoint(
            pick_checkpoint,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon if pick_exec_horizon is None else pick_exec_horizon,
        )
        if pick_checkpoint is not None
        else None
    )
    render_cameras = (place_act is not None) or (pick_act is not None)
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=render_cameras) as harness:
        for case in selected:
            t0 = time.perf_counter()
            pick_pol: SkillPolicy = (
                pick_act if pick_act is not None else PrivilegedPickTeacher()
            )
            place_pol: SkillPolicy = (
                place_act
                if place_act is not None
                else (place_rl if place_rl is not None else PrivilegedPlaceTeacher(place_cfg))
            )
            stage_results = harness.run_chained_episode(
                case.config,
                [
                    (case.pick_goal, pick_pol, pick_seconds),
                    (case.place_goal, place_pol, place_seconds),
                ],
                post_done_hold_ticks=25,
                hide_privileged=(pick_act is not None, place_act is not None),
                render_stages=(pick_act is not None, place_act is not None),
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
                policy=policy_kind,
                pick_policy="act" if pick_act is not None else "privileged",
                pick_passed=pick_grade.passed,
                pick_completed=stage_results[0].completed_by_policy,
                place_reached=len(stage_results) >= 2,
                final_place_phase=(
                    place_pol.phase if isinstance(place_pol, PrivilegedPlaceTeacher) else "act"
                ),
                wall_s=round(time.perf_counter() - t0, 2),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                image_delay_ticks=case.config.image_delay_ticks,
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
    randomize_camera_noise: bool | None = None,
    pick_seconds: float = 10.0,
    place_seconds: float = 10.0,
    place_kwargs: dict[str, Any] | None = None,
    policy_kind: PolicyKind = "privileged",
    checkpoint: Path | None = None,
    pick_checkpoint: Path | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    pick_exec_horizon: int | None = None,
    wide: bool = False,
    start_idx: int = 0,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized Pick -> Place episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(place_kwargs or {})
    cam_noise = (
        (policy_kind == "act" or pick_checkpoint is not None)
        if randomize_camera_noise is None
        else randomize_camera_noise
    )
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    ckpt_str = None if checkpoint is None else str(checkpoint)
    pick_ckpt_str = None if pick_checkpoint is None else str(pick_checkpoint)
    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_place_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            cam_noise,
            pick_seconds,
            place_seconds,
            kwargs,
            policy_kind=policy_kind,
            checkpoint=ckpt_str,
            pick_checkpoint=pick_ckpt_str,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            pick_exec_horizon=pick_exec_horizon,
            wide=wide,
            start_idx=start_idx,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futures = [
                pool.submit(
                    _run_place_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    cam_noise,
                    pick_seconds,
                    place_seconds,
                    kwargs,
                    policy_kind=policy_kind,
                    checkpoint=ckpt_str,
                    pick_checkpoint=pick_ckpt_str,
                    device=device,
                    temporal_ensemble_k=temporal_ensemble_k,
                    exec_horizon=exec_horizon,
                    pick_exec_horizon=pick_exec_horizon,
                    wide=wide,
                    start_idx=start_idx,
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
        "policy": policy_kind,
        "checkpoint": ckpt_str,
        "pick_checkpoint": pick_ckpt_str,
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
        "randomize_camera_noise": cam_noise,
        "trials": rows,
    }


def _run_carry_worker_batch(
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    max_seconds: float,
    carry_kwargs: dict[str, Any],
    *,
    policy_kind: PolicyKind = "privileged",
    checkpoint: str | None = None,
    grasp_checkpoint: str | None = None,
    set_down_checkpoint: str | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
    live_drift: bool = False,
    ready_stance_prefix: bool = False,
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    all_cases = generate_carry_split(
        base_config,
        split,
        count=count,
        start_idx=start_idx,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
        wide=wide,
    )
    selected: list[CarryCase] = [all_cases[i] for i in indices]
    carry_cfg = CarryTeacherConfig(**carry_kwargs)
    use_composed = policy_kind == "composed" or (
        grasp_checkpoint is not None and set_down_checkpoint is not None
    )
    act_policy = None if use_composed else _load_act_if_needed(
        policy_kind,
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )
    grasp_act = (
        VisuomotorSkillPolicy.from_checkpoint(
            grasp_checkpoint,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
        )
        if grasp_checkpoint is not None
        else None
    )
    set_down_act = (
        VisuomotorSkillPolicy.from_checkpoint(
            set_down_checkpoint,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
        )
        if set_down_checkpoint is not None
        else None
    )
    render_cameras = (policy_kind == "act") or (grasp_act is not None) or (set_down_act is not None)
    hide_priv = (
        (policy_kind == "act" and not use_composed)
        or (use_composed and grasp_act is not None and set_down_act is not None)
    )
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=render_cameras) as harness:
        for case in selected:
            t0 = time.perf_counter()
            if use_composed:
                g_pol: SkillPolicy = (
                    grasp_act if grasp_act is not None else PrivilegedGraspToteTeacher(carry_cfg)
                )
                s_pol: SkillPolicy = (
                    set_down_act
                    if set_down_act is not None
                    else PrivilegedSetDownToteTeacher(carry_cfg)
                )
                policy: SkillPolicy = ComposedDeliverTotePolicy(
                    g_pol, WalkWithTotePolicy(WalkWithToteConfig()), s_pol
                )
            else:
                policy = (
                    act_policy if act_policy is not None else PrivilegedCarryTeacher(carry_cfg)
                )
            drift = sample_live_drift(int(case.config.seed)) if live_drift else None
            if ready_stance_prefix:
                from dimos.robot.unitree.g1.skill_control import SkillGoal

                pref_pol = ReadyStancePolicy()
                pref_goal = SkillGoal(
                    verb="reset", target_id="ready_stance", metadata={"transition": "ready_stance"}
                )
                stage_results = harness.run_chained_episode(
                    case.config,
                    [
                        (pref_goal, pref_pol, 3.0),
                        (case.goal, policy, max_seconds),
                    ],
                    post_done_hold_ticks=25,
                    hide_privileged=(True, hide_priv),
                    render_stages=(False, render_cameras),
                    load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    extra_drift=drift,
                )
                result = stage_results[-1]
            else:
                result = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=max_seconds,
                    post_done_hold_ticks=25,
                    load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    extra_drift=drift,
                    hide_privileged=hide_priv,
                )
            grade: CarryGrade = grade_carry(result, case_id=case.case_id)
            row = grade.to_dict()
            row.update(
                policy=policy_kind,
                final_phase=(
                    policy.active_stage
                    if isinstance(policy, ComposedDeliverTotePolicy)
                    else (
                        policy.phase if isinstance(policy, PrivilegedCarryTeacher) else "act"
                    )
                ),
                grasp_retries=(
                    policy.grasp_retry_count
                    if isinstance(policy, ComposedDeliverTotePolicy)
                    else 0
                ),
                completed_by_policy=result.completed_by_policy,
                decisions=result.decision_count,
                wall_s=round(time.perf_counter() - t0, 2),
                tote_mass_scale=round(case.config.tote_mass_scale, 3),
                bottle_mass_scale=round(case.config.bottle_mass_scale, 3),
                handling_friction_scale=round(case.config.handling_friction_scale, 3),
                pose_delay_ticks=case.config.pose_delay_ticks,
                jaw_delay_ticks=case.config.jaw_delay_ticks,
                image_delay_ticks=case.config.image_delay_ticks,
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
    randomize_camera_noise: bool | None = None,
    max_seconds: float = 56.0,
    carry_kwargs: dict[str, Any] | None = None,
    policy_kind: PolicyKind = "privileged",
    checkpoint: Path | None = None,
    grasp_checkpoint: Path | None = None,
    set_down_checkpoint: Path | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
    live_drift: bool = False,
    ready_stance_prefix: bool = False,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized 6-bottle Carry episodes across ``workers`` processes."""
    t_start = time.perf_counter()
    kwargs = dict(carry_kwargs or {})
    has_visuomotor = (
        policy_kind == "act" or grasp_checkpoint is not None or set_down_checkpoint is not None
    )
    cam_noise = has_visuomotor if randomize_camera_noise is None else randomize_camera_noise
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    ckpt_str = None if checkpoint is None else str(checkpoint)
    grasp_str = None if grasp_checkpoint is None else str(grasp_checkpoint)
    set_down_str = None if set_down_checkpoint is None else str(set_down_checkpoint)
    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_carry_worker_batch(
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            cam_noise,
            max_seconds,
            kwargs,
            policy_kind=policy_kind,
            checkpoint=ckpt_str,
            grasp_checkpoint=grasp_str,
            set_down_checkpoint=set_down_str,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            wide=wide,
            start_idx=start_idx,
            live_drift=live_drift,
            ready_stance_prefix=ready_stance_prefix,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futures = [
                pool.submit(
                    _run_carry_worker_batch,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    cam_noise,
                    max_seconds,
                    kwargs,
                    policy_kind=policy_kind,
                    checkpoint=ckpt_str,
                    grasp_checkpoint=grasp_str,
                    set_down_checkpoint=set_down_str,
                    device=device,
                    temporal_ensemble_k=temporal_ensemble_k,
                    exec_horizon=exec_horizon,
                    wide=wide,
                    start_idx=start_idx,
                    live_drift=live_drift,
                    ready_stance_prefix=ready_stance_prefix,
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
        "policy": policy_kind,
        "checkpoint": ckpt_str,
        "grasp_checkpoint": grasp_str,
        "set_down_checkpoint": set_down_str,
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
        "randomize_camera_noise": cam_noise,
        "trials": rows,
    }


def _run_tote_subskill_worker_batch(
    skill: Literal["grasp_tote", "set_down_tote"],
    reset_json: str,
    split: SplitName,
    count: int,
    indices: list[int],
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    max_seconds: float,
    carry_kwargs: dict[str, Any],
    *,
    policy_kind: PolicyKind = "privileged",
    checkpoint: str | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
    live_drift: bool = False,
    ready_stance_prefix: bool = False,
) -> list[dict[str, Any]]:
    base_config = load_reference_config(Path(reset_json))
    if skill == "grasp_tote":
        all_cases: list[Any] = generate_grasp_tote_split(
            base_config,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    else:
        all_cases = generate_set_down_tote_split(
            base_config,
            split,
            count=count,
            start_idx=start_idx,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=randomize_camera_noise,
            wide=wide,
        )
    selected = [all_cases[i] for i in indices]
    carry_cfg = CarryTeacherConfig(**carry_kwargs)
    act_policy = _load_act_if_needed(
        policy_kind,
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )
    rl_teacher: SkillPolicy | None = None
    if policy_kind == "nabla_rl":
        if checkpoint is None:
            raise ValueError("--checkpoint is required for --policy nabla_rl")
        from examples.g1_skills.rl_teachers.rl_teacher_policy import NablaRLTeacherPolicy

        rl_teacher = NablaRLTeacherPolicy(Path(checkpoint), device=device)
    render_cameras = policy_kind == "act"
    rows: list[dict[str, Any]] = []

    with G1SkillHarness(base_config, render_cameras=render_cameras) as harness:
        for case in selected:
            t0 = time.perf_counter()
            if skill == "grasp_tote":
                assert isinstance(case, GraspToteCase)
                policy: SkillPolicy = (
                    act_policy
                    if act_policy is not None
                    else (
                        rl_teacher
                        if rl_teacher is not None
                        else PrivilegedGraspToteTeacher(carry_cfg)
                    )
                )
                drift = sample_live_drift(int(case.config.seed)) if live_drift else None
                if ready_stance_prefix:
                    from dimos.robot.unitree.g1.skill_control import SkillGoal

                    pref_pol = ReadyStancePolicy()
                    pref_goal = SkillGoal(
                        verb="reset",
                        target_id="ready_stance",
                        metadata={"transition": "ready_stance"},
                    )
                    stage_results = harness.run_chained_episode(
                        case.config,
                        [
                            (pref_goal, pref_pol, 3.0),
                            (case.goal, policy, max_seconds),
                        ],
                        post_done_hold_ticks=25,
                        hide_privileged=(True, render_cameras),
                        render_stages=(False, render_cameras),
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                    )
                    result = stage_results[-1]
                else:
                    result = harness.run_episode(
                        case.config,
                        case.goal,
                        policy,
                        max_seconds=max_seconds,
                        post_done_hold_ticks=25,
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                        hide_privileged=render_cameras,
                    )
                grade_g: GraspToteGrade = grade_grasp_tote(result, case_id=case.case_id)
                row = grade_g.to_dict()
            else:
                assert isinstance(case, SetDownToteCase)
                policy = (
                    act_policy
                    if act_policy is not None
                    else (
                        rl_teacher
                        if rl_teacher is not None
                        else PrivilegedSetDownToteTeacher(carry_cfg)
                    )
                )
                result = harness.run_episode(
                    case.config,
                    case.goal,
                    policy,
                    max_seconds=max_seconds,
                    post_done_hold_ticks=25,
                    stage_set_down=case.staging,
                    hide_privileged=render_cameras,
                )
                grade_s: CarryGrade = grade_set_down_tote(
                    result, case_id=case.case_id, goal_xy_m=case.goal_xy_m
                )
                row = grade_s.to_dict()
            row.update(
                policy=policy_kind,
                final_phase=(
                    policy.phase
                    if hasattr(policy, "phase")
                    else "act"
                ),
                completed_by_policy=result.completed_by_policy,
                decisions=result.decision_count,
                wall_s=round(time.perf_counter() - t0, 2),
            )
            rows.append(row)
    return rows


def evaluate_tote_subskill(
    skill: Literal["grasp_tote", "set_down_tote"],
    reset_json: Path,
    *,
    split: SplitName = "dev",
    count: int = 8,
    workers: int = 1,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool | None = None,
    max_seconds: float | None = None,
    carry_kwargs: dict[str, Any] | None = None,
    policy_kind: PolicyKind = "privileged",
    checkpoint: Path | None = None,
    device: str = "cpu",
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    wide: bool = False,
    start_idx: int = 0,
    live_drift: bool = False,
    ready_stance_prefix: bool = False,
) -> dict[str, Any]:
    """Run ``count`` single-pass randomized ``GraspTote`` or ``SetDownTote`` trials."""
    t_start = time.perf_counter()
    kwargs = dict(carry_kwargs or {})
    cam_noise = (policy_kind == "act") if randomize_camera_noise is None else randomize_camera_noise
    workers = max(1, min(workers, count))
    eff_max_s = (18.0 if skill == "grasp_tote" else 9.0) if max_seconds is None else max_seconds

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for idx in range(count):
        buckets[idx % workers].append(idx)

    ckpt_str = None if checkpoint is None else str(checkpoint)
    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_tote_subskill_worker_batch(
            skill,
            str(reset_json),
            split,
            count,
            buckets[0],
            randomize_physics,
            randomize_delays,
            cam_noise,
            eff_max_s,
            kwargs,
            policy_kind=policy_kind,
            checkpoint=ckpt_str,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            wide=wide,
            start_idx=start_idx,
            live_drift=live_drift,
            ready_stance_prefix=ready_stance_prefix,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futures = [
                pool.submit(
                    _run_tote_subskill_worker_batch,
                    skill,
                    str(reset_json),
                    split,
                    count,
                    bucket,
                    randomize_physics,
                    randomize_delays,
                    cam_noise,
                    eff_max_s,
                    kwargs,
                    policy_kind=policy_kind,
                    checkpoint=ckpt_str,
                    device=device,
                    temporal_ensemble_k=temporal_ensemble_k,
                    exec_horizon=exec_horizon,
                    wide=wide,
                    start_idx=start_idx,
                    live_drift=live_drift,
                    ready_stance_prefix=ready_stance_prefix,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futures:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    passed = sum(1 for r in rows if r["passed"])
    summary: dict[str, Any] = {
        "skill": skill,
        "policy": policy_kind,
        "checkpoint": ckpt_str,
        "split": split,
        "count": len(rows),
        "passed": passed,
        "success_rate": round(passed / max(1, len(rows)), 4),
        "all_six_upright_count": sum(1 for r in rows if r["bottles_inside_tote"] == 6),
        "wall_s": round(time.perf_counter() - t_start, 2),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "randomize_camera_noise": cam_noise,
        "trials": rows,
    }
    if skill == "set_down_tote":
        errs_mm = [r["placement_error_m"] * 1000.0 for r in rows if r["tote_on_dest"]]
        summary["tote_on_dest_count"] = sum(1 for r in rows if r["tote_on_dest"])
        summary["mean_placement_err_mm"] = round(sum(errs_mm) / len(errs_mm), 1) if errs_mm else None
    else:
        summary["tote_lifted_count"] = sum(1 for r in rows if r["tote_lifted"])
        summary["both_clamped_count"] = sum(1 for r in rows if r["both_hands_clamped"])
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate modular single-pass G1 skills in Sim2")
    parser.add_argument(
        "--skill",
        choices=("pick", "place", "carry", "grasp_tote", "set_down_tote"),
        default="pick",
    )
    parser.add_argument(
        "--policy", choices=("privileged", "act", "composed", "nabla_rl"), default="privileged"
    )
    parser.add_argument("--checkpoint", type=Path, default=None)
    parser.add_argument("--pick-checkpoint", type=Path, default=None)
    parser.add_argument("--grasp-checkpoint", type=Path, default=None)
    parser.add_argument("--set-down-checkpoint", type=Path, default=None)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--temporal-ensemble-k", type=float, default=0.01)
    parser.add_argument("--exec-horizon", type=int, default=1)
    parser.add_argument("--pick-exec-horizon", type=int, default=None)
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--split", choices=("train", "dev", "eval"), default="dev")
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--start-idx", type=int, default=0)
    parser.add_argument("--wide", action="store_true")
    parser.add_argument("--live-drift", action="store_true")
    parser.add_argument("--ready-stance-prefix", action="store_true")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--max-seconds", type=float, default=None)
    parser.add_argument("--no-physics-rand", action="store_true")
    parser.add_argument("--no-delay-rand", action="store_true")
    parser.add_argument("--camera-noise", action="store_true")
    parser.add_argument("--no-camera-noise", action="store_true")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    cam_noise: bool | None = None
    if args.camera_noise:
        cam_noise = True
    elif args.no_camera_noise:
        cam_noise = False

    if args.skill == "pick":
        summary = evaluate_pick(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            randomize_camera_noise=cam_noise,
            max_seconds=12.0 if args.max_seconds is None else args.max_seconds,
            policy_kind=args.policy,
            checkpoint=args.checkpoint,
            device=args.device,
            temporal_ensemble_k=args.temporal_ensemble_k,
            exec_horizon=args.exec_horizon,
            wide=args.wide,
            start_idx=args.start_idx,
        )
    elif args.skill == "place":
        summary = evaluate_place(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            randomize_camera_noise=cam_noise,
            policy_kind=args.policy,
            checkpoint=args.checkpoint,
            pick_checkpoint=args.pick_checkpoint,
            device=args.device,
            temporal_ensemble_k=args.temporal_ensemble_k,
            exec_horizon=args.exec_horizon,
            pick_exec_horizon=args.pick_exec_horizon,
            wide=args.wide,
            start_idx=args.start_idx,
        )
    elif args.skill in ("grasp_tote", "set_down_tote"):
        summary = evaluate_tote_subskill(
            args.skill,
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            randomize_camera_noise=cam_noise,
            max_seconds=args.max_seconds,
            policy_kind=args.policy,
            checkpoint=args.checkpoint,
            device=args.device,
            temporal_ensemble_k=args.temporal_ensemble_k,
            exec_horizon=args.exec_horizon,
            wide=args.wide,
            start_idx=args.start_idx,
            live_drift=args.live_drift,
            ready_stance_prefix=args.ready_stance_prefix,
        )
    else:
        summary = evaluate_carry(
            args.reset_json,
            split=args.split,
            count=args.count,
            workers=args.workers,
            randomize_physics=not args.no_physics_rand,
            randomize_delays=not args.no_delay_rand,
            randomize_camera_noise=cam_noise,
            max_seconds=56.0 if args.max_seconds is None else args.max_seconds,
            policy_kind=args.policy,
            checkpoint=args.checkpoint,
            grasp_checkpoint=args.grasp_checkpoint,
            set_down_checkpoint=args.set_down_checkpoint,
            device=args.device,
            temporal_ensemble_k=args.temporal_ensemble_k,
            exec_horizon=args.exec_horizon,
            wide=args.wide,
            start_idx=args.start_idx,
            live_drift=args.live_drift,
            ready_stance_prefix=args.ready_stance_prefix,
        )
    rendered = json.dumps(summary, indent=2)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
