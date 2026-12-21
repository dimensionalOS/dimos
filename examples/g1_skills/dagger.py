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

"""SGS-guided Intervention-DAgger collector for camera-only G1 ACT skills.

Uses ``dimos.autoresearch.SuccessGuidedSampler`` over a disjoint ``split="train"``
seed pool to focus closed-loop rollouts on borderline (~30-70% success) configurations:
  1. Probes the frozen camera-only ``VisuomotorSkillPolicy`` (``privileged=None``) and
     feeds the physical pass/fail outcome into ``SuccessGuidedSampler``.
  2. On failed (or targeted) trials, executes an intervention rollout where the student
     drives until its continuous action deviates from the privileged teacher, at which
     point the teacher rescues the episode while labeling every visited 10 Hz state with
     exact continuous expert actions. Only physically verified passing rescues are saved.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import time
from typing import Any

import numpy as np

from dimos.autoresearch.sampling import SuccessGuidedSampler
from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
    wrist_to_grip,
)
from examples.g1_skills.act_policy import VisuomotorSkillPolicy
from examples.g1_skills.benchmarks import (
    generate_carry_split,
    generate_pick_split,
    generate_place_split,
    grade_carry,
    grade_pick,
    grade_place,
)
from examples.g1_skills.carry_teacher import CarryTeacherConfig, PrivilegedCarryTeacher
from examples.g1_skills.demo_dataset import save_episode_h5
from examples.g1_skills.harness import DecisionRecord, G1SkillHarness, load_reference_config
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher
from examples.g1_skills.visuomotor_codec import DEFAULT_IMAGE_SIZE


class InterventionDAggerPolicy:
    """Executes student actions until deviation threshold, then hands off to teacher.

    Records exact aligned ``(proprio, sensors, teacher_action)`` supervision tuples at
    every 10 Hz decision tick visited during the rollout.
    """

    def __init__(
        self,
        student: VisuomotorSkillPolicy,
        teacher: SkillPolicy,
        *,
        intervene_pos_m: float = 0.040,
        intervene_open: float = 0.40,
        intervene_vel: float = 0.16,
        always_takeover_after_intervene: bool = True,
    ) -> None:
        self.student = student
        self.teacher = teacher
        self.intervene_pos_m = float(intervene_pos_m)
        self.intervene_open = float(intervene_open)
        self.intervene_vel = float(intervene_vel)
        self.always_takeover_after_intervene = bool(always_takeover_after_intervene)
        self.taken_over: bool = False
        self.intervene_step: int | None = None
        self.student_steps: int = 0
        self.teacher_steps: int = 0
        self.labeled_records: list[DecisionRecord] = []

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self.student.reset(goal, proprio)
        self.teacher.reset(goal, proprio)
        self.taken_over = False
        self.intervene_step = None
        self.student_steps = 0
        self.teacher_steps = 0
        self.labeled_records.clear()

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        expert_out = self.teacher.act(proprio, sensors=sensors, privileged=privileged)
        expert_action = expert_out if isinstance(expert_out, SkillAction) else expert_out[0]

        step_i = len(self.labeled_records)
        self.labeled_records.append(
            DecisionRecord(
                decision_idx=step_i,
                tick=step_i * 5,
                sim_time=float(proprio.ts),
                proprio=proprio,
                sensors=sensors if sensors is not None else SkillSensorPacket(),
                action=expert_action,
            )
        )

        if not self.taken_over:
            # Student strictly receives cameras + proprioception only (zero privileged leakage).
            student_action = self.student.act(proprio, sensors=sensors, privileged=None)
            s_grips = wrist_to_grip(student_action.wrists, student_action.wrist_quat)
            e_grips = wrist_to_grip(expert_action.wrists, expert_action.wrist_quat)
            pos_err = float(np.linalg.norm(s_grips - e_grips, axis=-1).max())
            open_err = max(
                abs(student_action.openings[0] - expert_action.openings[0]),
                abs(student_action.openings[1] - expert_action.openings[1]),
            )
            vel_err = float(
                np.linalg.norm(
                    np.asarray(student_action.drive, dtype=np.float64)
                    - np.asarray(expert_action.drive, dtype=np.float64)
                )
            )
            premature_done = student_action.done and not expert_action.done
            if (
                pos_err > self.intervene_pos_m
                or open_err > self.intervene_open
                or vel_err > self.intervene_vel
                or premature_done
            ):
                if self.always_takeover_after_intervene:
                    self.taken_over = True
                if self.intervene_step is None:
                    self.intervene_step = step_i
                self.teacher_steps += 1
                return expert_action
            self.student_steps += 1
            return student_action

        self.teacher_steps += 1
        return expert_action


def _load_sgs(path: Path, pool_size: int) -> tuple[SuccessGuidedSampler, dict[int, list[bool]]]:
    sampler = SuccessGuidedSampler(size=pool_size)
    history: dict[int, list[bool]] = {}
    if path.exists():
        raw = json.loads(path.read_text())
        for k_str, vals in raw.get("outcomes", {}).items():
            idx = int(k_str)
            if 0 <= idx < pool_size:
                history[idx] = [bool(v) for v in vals[-100:]]
                for v in history[idx]:
                    sampler.observe(idx, v)
    return sampler, history


def _save_sgs(path: Path, history: dict[int, list[bool]], round_idx: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "round": round_idx,
        "outcomes": {str(k): v[-100:] for k, v in sorted(history.items())},
    }
    path.write_text(json.dumps(payload, indent=2) + "\n")


def _dagger_worker_batch(
    skill: str,
    reset_json: str,
    checkpoint: str,
    pick_checkpoint: str | None,
    output_dir: str,
    round_idx: int,
    pool_size: int,
    start_idx: int,
    sampled_pool_indices: list[int],
    *,
    device: str,
    temporal_ensemble_k: float,
    exec_horizon: int,
    pick_exec_horizon: int | None,
    intervene_pos_m: float,
    intervene_open: float,
    intervene_vel: float,
    collect_on_pass: bool,
    image_size: tuple[int, int],
    wide: bool = False,
) -> list[dict[str, Any]]:
    base_cfg = load_reference_config(Path(reset_json))
    ep_dir = Path(output_dir) / "episodes"
    ep_dir.mkdir(parents=True, exist_ok=True)

    if skill == "pick":
        pool_cases = generate_pick_split(
            base_cfg,
            "train",
            count=pool_size,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=True,
            wide=wide,
        )
    elif skill == "place":
        pool_cases = generate_place_split(
            base_cfg,
            "train",
            count=pool_size,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=True,
            wide=wide,
        )
    elif skill == "carry":
        pool_cases = generate_carry_split(
            base_cfg,
            "train",
            count=pool_size,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=True,
            wide=wide,
        )
    else:
        raise ValueError(f"Unsupported skill: {skill}")

    student = VisuomotorSkillPolicy.from_checkpoint(
        checkpoint,
        device=device,
        temporal_ensemble_k=temporal_ensemble_k,
        exec_horizon=exec_horizon,
    )
    pick_student = (
        VisuomotorSkillPolicy.from_checkpoint(
            pick_checkpoint,
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon if pick_exec_horizon is None else pick_exec_horizon,
        )
        if pick_checkpoint is not None
        else None
    )

    rows: list[dict[str, Any]] = []
    with G1SkillHarness(base_cfg, render_cameras=True) as harness:
        for seq_k, pool_idx in enumerate(sampled_pool_indices):
            case = pool_cases[pool_idx]
            t0 = time.perf_counter()

            # 1. Pure camera-only student probe (strictly privileged=None).
            if skill == "pick":
                probe_res = harness.run_episode(
                    case.config, case.goal, student, max_seconds=12.0, hide_privileged=True
                )
                probe_passed = grade_pick(probe_res, case_id=case.case_id).passed
            elif skill == "place":
                stage0_pol: SkillPolicy = (
                    pick_student if pick_student is not None else PrivilegedPickTeacher()
                )
                probe_stages = harness.run_chained_episode(
                    case.config,
                    [(case.pick_goal, stage0_pol, 10.0), (case.place_goal, student, 10.0)],
                    post_done_hold_ticks=25,
                    hide_privileged=(pick_student is not None, True),
                    render_stages=(pick_student is not None, True),
                )
                pick_ok = grade_pick(probe_stages[0], case_id=case.case_id).passed
                exp_tote = (*case.pre_packed_bottles, case.place_goal.target_id)
                probe_passed = (
                    pick_ok
                    and len(probe_stages) >= 2
                    and grade_place(
                        probe_stages[1],
                        case_id=case.case_id,
                        expected_in_tote=exp_tote,
                        slot_local_xy=case.target_slot_local_xy,
                    ).passed
                )
            else:
                probe_res = harness.run_episode(
                    case.config,
                    case.goal,
                    student,
                    max_seconds=56.0,
                    post_done_hold_ticks=25,
                    load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    hide_privileged=True,
                )
                probe_passed = grade_carry(probe_res, case_id=case.case_id).passed

            saved = False
            rescue_passed = False
            intervene_step: int | None = None
            student_steps = 0
            teacher_steps = 0
            ep_path: Path | None = None

            # 2. Intervention-DAgger rollout on failed trials (or all trials if requested).
            if (not probe_passed) or collect_on_pass:
                if skill == "pick":
                    teacher: SkillPolicy = PrivilegedPickTeacher(PickTeacherConfig())
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                    )
                    res = harness.run_episode(case.config, case.goal, dagger_pol, max_seconds=12.0)
                    rescue_passed = grade_pick(res, case_id=case.case_id).passed
                    goal_for_save = case.goal
                elif skill == "place":
                    stage0_pol = (
                        pick_student if pick_student is not None else PrivilegedPickTeacher()
                    )
                    teacher = PrivilegedPlaceTeacher(PlaceTeacherConfig())
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                    )
                    stages_res = harness.run_chained_episode(
                        case.config,
                        [(case.pick_goal, stage0_pol, 10.0), (case.place_goal, dagger_pol, 10.0)],
                        post_done_hold_ticks=25,
                        hide_privileged=(pick_student is not None, False),
                        render_stages=(pick_student is not None, True),
                    )
                    pick_ok = grade_pick(stages_res[0], case_id=case.case_id).passed
                    exp_tote = (*case.pre_packed_bottles, case.place_goal.target_id)
                    rescue_passed = (
                        pick_ok
                        and len(stages_res) >= 2
                        and grade_place(
                            stages_res[1],
                            case_id=case.case_id,
                            expected_in_tote=exp_tote,
                            slot_local_xy=case.target_slot_local_xy,
                        ).passed
                    )
                    goal_for_save = case.place_goal
                else:
                    teacher = PrivilegedCarryTeacher(CarryTeacherConfig())
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                    )
                    res = harness.run_episode(
                        case.config,
                        case.goal,
                        dagger_pol,
                        max_seconds=56.0,
                        post_done_hold_ticks=25,
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                    )
                    rescue_passed = grade_carry(res, case_id=case.case_id).passed
                    goal_for_save = case.goal

                intervene_step = dagger_pol.intervene_step
                student_steps = dagger_pol.student_steps
                teacher_steps = dagger_pol.teacher_steps
                if rescue_passed and dagger_pol.labeled_records:
                    ep_id = f"dagger_r{round_idx:02d}_{skill}_{case.case_id}_{seq_k:03d}"
                    ep_path = ep_dir / f"{ep_id}.h5"
                    save_episode_h5(
                        ep_path,
                        episode_id=ep_id,
                        skill=skill,
                        goal=goal_for_save,
                        decisions=dagger_pol.labeled_records,
                        seed=int(case.config.seed),
                        source=f"dagger_r{round_idx:02d}",
                        image_size=image_size,
                        extra_attrs={
                            "round": round_idx,
                            "pool_idx": pool_idx,
                            "probe_passed": probe_passed,
                            "intervene_step": intervene_step,
                            "student_steps": student_steps,
                            "teacher_steps": teacher_steps,
                        },
                    )
                    saved = True

            rows.append(
                {
                    "pool_idx": pool_idx,
                    "case_id": case.case_id,
                    "seed": int(case.config.seed),
                    "probe_passed": probe_passed,
                    "rescue_passed": rescue_passed,
                    "saved": saved,
                    "intervene_step": intervene_step,
                    "student_steps": student_steps,
                    "teacher_steps": teacher_steps,
                    "wall_s": round(time.perf_counter() - t0, 2),
                    "path": str(ep_path) if ep_path is not None else None,
                }
            )
    return rows


def run_dagger_round(
    skill: str,
    reset_json: Path,
    checkpoint: Path,
    output_dir: Path,
    *,
    round_idx: int = 1,
    pool_size: int = 256,
    start_idx: int = 0,
    batch_size: int = 64,
    workers: int = 4,
    device: str = "cpu",
    pick_checkpoint: Path | None = None,
    temporal_ensemble_k: float = 0.01,
    exec_horizon: int = 1,
    pick_exec_horizon: int | None = None,
    intervene_pos_m: float = 0.040,
    intervene_open: float = 0.40,
    intervene_vel: float = 0.16,
    collect_on_pass: bool = False,
    seed: int = 0,
    wide: bool = False,
) -> dict[str, Any]:
    """Run one SGS-guided DAgger round, updating sampler state and saving rescue shards."""
    t0 = time.perf_counter()
    output_dir.mkdir(parents=True, exist_ok=True)
    sgs_path = output_dir / "sgs_state.json"
    sampler, history = _load_sgs(sgs_path, pool_size)

    rng = np.random.default_rng([seed, round_idx, 12465])
    sampled = sampler.sample(rng, batch_size).tolist()

    workers = max(1, min(workers, len(sampled)))
    buckets: list[list[int]] = [[] for _ in range(workers)]
    for i, idx in enumerate(sampled):
        buckets[i % workers].append(int(idx))

    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _dagger_worker_batch(
            skill,
            str(reset_json),
            str(checkpoint),
            None if pick_checkpoint is None else str(pick_checkpoint),
            str(output_dir),
            round_idx,
            pool_size,
            start_idx,
            buckets[0],
            device=device,
            temporal_ensemble_k=temporal_ensemble_k,
            exec_horizon=exec_horizon,
            pick_exec_horizon=pick_exec_horizon,
            intervene_pos_m=intervene_pos_m,
            intervene_open=intervene_open,
            intervene_vel=intervene_vel,
            collect_on_pass=collect_on_pass,
            image_size=DEFAULT_IMAGE_SIZE,
            wide=wide,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futs = [
                pool.submit(
                    _dagger_worker_batch,
                    skill,
                    str(reset_json),
                    str(checkpoint),
                    None if pick_checkpoint is None else str(pick_checkpoint),
                    str(output_dir),
                    round_idx,
                    pool_size,
                    start_idx,
                    bucket,
                    device=device,
                    temporal_ensemble_k=temporal_ensemble_k,
                    exec_horizon=exec_horizon,
                    pick_exec_horizon=pick_exec_horizon,
                    intervene_pos_m=intervene_pos_m,
                    intervene_open=intervene_open,
                    intervene_vel=intervene_vel,
                    collect_on_pass=collect_on_pass,
                    image_size=DEFAULT_IMAGE_SIZE,
                    wide=wide,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futs:
                rows.extend(fut.result())

    for row in rows:
        idx = int(row["pool_idx"])
        passed = bool(row["probe_passed"])
        sampler.observe(idx, passed)
        history.setdefault(idx, []).append(passed)
    _save_sgs(sgs_path, history, round_idx)

    probe_passed = sum(1 for r in rows if r["probe_passed"])
    saved = sum(1 for r in rows if r["saved"])
    summary = {
        "skill": skill,
        "round": round_idx,
        "checkpoint": str(checkpoint),
        "sampled": len(rows),
        "probe_passed": probe_passed,
        "probe_success_rate": round(probe_passed / max(1, len(rows)), 4),
        "rescues_saved": saved,
        "wall_s": round(time.perf_counter() - t0, 2),
        "trials": rows,
    }
    (output_dir / f"dagger_round_{round_idx:02d}.json").write_text(
        json.dumps(summary, indent=2) + "\n"
    )
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run SGS-guided Intervention-DAgger round")
    parser.add_argument("--skill", choices=("pick", "place", "carry"), required=True)
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--pick-checkpoint", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--round", type=int, default=1)
    parser.add_argument("--pool-size", type=int, default=256)
    parser.add_argument("--start-idx", type=int, default=0)
    parser.add_argument("--batch-size", type=int, default=64)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--temporal-ensemble-k", type=float, default=0.01)
    parser.add_argument("--exec-horizon", type=int, default=1)
    parser.add_argument("--pick-exec-horizon", type=int, default=None)
    parser.add_argument("--intervene-pos-m", type=float, default=0.040)
    parser.add_argument("--intervene-open", type=float, default=0.40)
    parser.add_argument("--intervene-vel", type=float, default=0.16)
    parser.add_argument("--collect-on-pass", action="store_true")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--wide", action="store_true")
    args = parser.parse_args()

    summary = run_dagger_round(
        args.skill,
        args.reset_json,
        args.checkpoint,
        args.output_dir,
        round_idx=args.round,
        pool_size=args.pool_size,
        start_idx=args.start_idx,
        batch_size=args.batch_size,
        workers=args.workers,
        device=args.device,
        pick_checkpoint=args.pick_checkpoint,
        temporal_ensemble_k=args.temporal_ensemble_k,
        exec_horizon=args.exec_horizon,
        pick_exec_horizon=args.pick_exec_horizon,
        intervene_pos_m=args.intervene_pos_m,
        intervene_open=args.intervene_open,
        intervene_vel=args.intervene_vel,
        collect_on_pass=args.collect_on_pass,
        seed=args.seed,
        wide=args.wide,
    )
    print(json.dumps({k: v for k, v in summary.items() if k != "trials"}, indent=2))


if __name__ == "__main__":
    main()
