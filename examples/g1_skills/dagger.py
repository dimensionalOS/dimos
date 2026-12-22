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
    DecisionRecord,
    G1SkillHarness,
    load_reference_config,
    sample_live_drift,
)
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher
from examples.g1_skills.tote_skills import (
    PrivilegedGraspToteTeacher,
    PrivilegedSetDownToteTeacher,
)


class FailureGuidedSampler:
    """Deterministic-seed failure-targeting sampler without within-round replacement.

    Unlike ``p*(1-p)`` (which downweights 1-shot deterministic failures ``[False]`` 7x
    below unvisited seeds), this sampler explicitly prioritizes observed failing seeds
    above unvisited seeds and unvisited seeds above passing seeds, and draws unique
    pool indices without replacement within each round.
    """

    def __init__(
        self,
        size: int,
        *,
        unvisited_weight: float = 0.65,
        pass_weight: float = 0.12,
        fail_base_weight: float = 0.25,
        fail_slope: float = 1.50,
        recent_window: int = 4,
    ) -> None:
        self._outcomes: list[list[bool]] = [[] for _ in range(size)]
        self.unvisited_weight = float(unvisited_weight)
        self.pass_weight = float(pass_weight)
        self.fail_base_weight = float(fail_base_weight)
        self.fail_slope = float(fail_slope)
        self.recent_window = max(1, int(recent_window))

    def observe(self, index: int, success: bool) -> None:
        self._outcomes[index].append(bool(success))

    def probabilities(self) -> np.ndarray[Any, Any]:
        weights = np.empty(len(self._outcomes), dtype=np.float64)
        for i, hist in enumerate(self._outcomes):
            if not hist:
                weights[i] = self.unvisited_weight
            else:
                recent = hist[-self.recent_window :]
                fail_rate = 1.0 - (sum(recent) / float(len(recent)))
                if fail_rate > 0.0:
                    weights[i] = self.fail_base_weight + self.fail_slope * fail_rate
                else:
                    weights[i] = self.pass_weight
        weights /= weights.sum()
        return weights

    def sample(self, rng: np.random.Generator, count: int) -> np.ndarray[Any, Any]:
        p = self.probabilities()
        n = len(p)
        replace = count > n
        return np.asarray(rng.choice(n, size=count, replace=replace, p=p), dtype=np.int64)


class InterventionDAggerPolicy:
    """Debounced intermittent-recovery DAgger policy with student handback.

    Lets the camera-only student drive through benign open-loop chunk variance, triggers
    teacher takeover only on sustained divergence (or premature ``done``), hands control
    back to the student once back inside the corridor (clearing the stale chunk buffer),
    and labels every visited 10 Hz state with exact continuous expert actions plus an
    ``intervention_mask`` marking student-drift lead-in and teacher-recovery windows.
    """

    def __init__(
        self,
        student: VisuomotorSkillPolicy,
        teacher: SkillPolicy,
        *,
        intervene_pos_m: float = 0.080,
        intervene_open: float = 0.50,
        intervene_vel: float = 0.28,
        intervene_streak: int = 3,
        min_takeover_steps: int = 12,
        handback_ratio: float = 0.50,
        always_takeover_after_intervene: bool = False,
    ) -> None:
        self.student = student
        self.teacher = teacher
        self.intervene_pos_m = float(intervene_pos_m)
        self.intervene_open = float(intervene_open)
        self.intervene_vel = float(intervene_vel)
        self.intervene_streak = max(1, int(intervene_streak))
        self.min_takeover_steps = max(1, int(min_takeover_steps))
        self.handback_ratio = float(handback_ratio)
        self.always_takeover_after_intervene = bool(always_takeover_after_intervene)
        self.taken_over: bool = False
        self.intervene_step: int | None = None
        self.intervention_steps: list[int] = []
        self.intervention_count: int = 0
        self.student_steps: int = 0
        self.teacher_steps: int = 0
        self._div_streak: int = 0
        self._takeover_age: int = 0
        self._step_is_teacher: list[bool] = []
        self.labeled_records: list[DecisionRecord] = []

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self.student.reset(goal, proprio)
        self.teacher.reset(goal, proprio)
        self.taken_over = False
        self.intervene_step = None
        self.intervention_steps.clear()
        self.intervention_count = 0
        self.student_steps = 0
        self.teacher_steps = 0
        self._div_streak = 0
        self._takeover_age = 0
        self._step_is_teacher.clear()
        self.labeled_records.clear()

    def build_intervention_mask(self, lead_in_steps: int = 10) -> np.ndarray[Any, Any]:
        """Return boolean mask marking student-drift lead-in and teacher-recovery steps."""
        n = len(self._step_is_teacher)
        mask = np.zeros(n, dtype=np.bool_)
        for t, is_t in enumerate(self._step_is_teacher):
            if is_t:
                mask[max(0, t - lead_in_steps) : t + 1] = True
        return mask

    @staticmethod
    def _action_errors(
        student_action: SkillAction, expert_action: SkillAction
    ) -> tuple[float, float, float, bool]:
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
        premature_done = bool(student_action.done and not expert_action.done)
        return pos_err, open_err, vel_err, premature_done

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
                privileged=privileged,
            )
        )

        if not self.taken_over:
            # Student strictly receives cameras + proprioception only (zero privileged leakage).
            student_action = self.student.act(proprio, sensors=sensors, privileged=None)
            pos_err, open_err, vel_err, premature_done = self._action_errors(
                student_action, expert_action
            )
            diverged = (
                pos_err > self.intervene_pos_m
                or open_err > self.intervene_open
                or vel_err > self.intervene_vel
            )
            self._div_streak = self._div_streak + 1 if diverged else 0
            if premature_done or self._div_streak >= self.intervene_streak:
                self.taken_over = True
                self._takeover_age = 0
                self._div_streak = 0
                self.intervention_count += 1
                self.intervention_steps.append(step_i)
                if self.intervene_step is None:
                    self.intervene_step = step_i
                self._step_is_teacher.append(True)
                self.teacher_steps += 1
                return expert_action
            self._step_is_teacher.append(False)
            self.student_steps += 1
            return student_action

        self._takeover_age += 1
        if (
            not self.always_takeover_after_intervene
            and self._takeover_age >= self.min_takeover_steps
        ):
            # Force fresh inference from the rescued state to test handback readiness.
            if hasattr(self.student, "_action_buffer"):
                self.student._action_buffer.clear()
            student_action = self.student.act(proprio, sensors=sensors, privileged=None)
            pos_err, open_err, vel_err, premature_done = self._action_errors(
                student_action, expert_action
            )
            back_in_corridor = (
                not premature_done
                and pos_err <= self.handback_ratio * self.intervene_pos_m
                and open_err <= self.handback_ratio * self.intervene_open
                and vel_err <= self.handback_ratio * self.intervene_vel
            )
            if back_in_corridor:
                self.taken_over = False
                self._takeover_age = 0
                self._div_streak = 0
                self._step_is_teacher.append(False)
                self.student_steps += 1
                return student_action
            if hasattr(self.student, "_action_buffer"):
                self.student._action_buffer.clear()
        elif hasattr(self.student, "_record_proprio"):
            # Keep student's proprioception history ring continuous during teacher takeover.
            self.student._record_proprio(proprio)

        self._step_is_teacher.append(True)
        self.teacher_steps += 1
        return expert_action


def _load_sgs(path: Path, pool_size: int) -> tuple[FailureGuidedSampler, dict[int, list[bool]]]:
    sampler = FailureGuidedSampler(size=pool_size)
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
    intervene_streak: int,
    min_takeover_steps: int,
    handback_ratio: float,
    always_takeover_after_intervene: bool,
    collect_on_pass: bool,
    image_size: tuple[int, int] | None,
    wide: bool = False,
    live_drift: bool = False,
    ready_stance_prefix_fraction: float = 0.0,
    max_carry_retries: int | None = None,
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
    elif skill == "grasp_tote":
        pool_cases = generate_grasp_tote_split(
            base_cfg,
            "train",
            count=pool_size,
            start_idx=start_idx,
            randomize_physics=True,
            randomize_delays=True,
            randomize_camera_noise=True,
            wide=wide,
        )
    elif skill == "set_down_tote":
        pool_cases = generate_set_down_tote_split(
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
    eff_image_size = (
        tuple(student.config.image_size) if image_size is None else tuple(image_size)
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
            elif skill == "grasp_tote":
                drift = sample_live_drift(int(case.config.seed)) if live_drift else None
                rng_pref = np.random.default_rng([int(case.config.seed), 42_911])
                use_prefix = (
                    ready_stance_prefix_fraction > 0.0
                    and float(rng_pref.random()) < ready_stance_prefix_fraction
                )
                pref_pitch = float(rng_pref.uniform(-0.02, 0.22)) if use_prefix else 0.16
                if use_prefix:
                    from examples.g1_skills.pack_and_deliver import ReadyStancePolicy

                    pref_pol = ReadyStancePolicy(
                        retract_s=0.25, lower_s=0.65, max_settle_s=0.35, target_pitch=pref_pitch
                    )
                    pref_goal = SkillGoal(
                        verb="reset", target_id="ready_stance", metadata={"transition": "ready_stance"}
                    )
                    probe_stages = harness.run_chained_episode(
                        case.config,
                        [(pref_goal, pref_pol, 2.5), (case.goal, student, 16.0)],
                        post_done_hold_ticks=25,
                        hide_privileged=(True, True),
                        render_stages=(False, True),
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                    )
                    probe_res = probe_stages[-1]
                else:
                    probe_res = harness.run_episode(
                        case.config,
                        case.goal,
                        student,
                        max_seconds=16.0,
                        post_done_hold_ticks=25,
                        load_loose_into_tote_slot=case.sixth_slot_local_xy,
                        extra_drift=drift,
                        hide_privileged=True,
                    )
                probe_passed = grade_grasp_tote(probe_res, case_id=case.case_id).passed
            elif skill == "set_down_tote":
                probe_res = harness.run_episode(
                    case.config,
                    case.goal,
                    student,
                    max_seconds=9.0,
                    post_done_hold_ticks=25,
                    stage_set_down=case.staging,
                    hide_privileged=True,
                )
                probe_passed = grade_set_down_tote(
                    probe_res, case_id=case.case_id, goal_xy_m=case.goal_xy_m
                ).passed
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
            intervention_count = 0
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
                        intervene_streak=intervene_streak,
                        min_takeover_steps=min_takeover_steps,
                        handback_ratio=handback_ratio,
                        always_takeover_after_intervene=always_takeover_after_intervene,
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
                        intervene_streak=intervene_streak,
                        min_takeover_steps=min_takeover_steps,
                        handback_ratio=handback_ratio,
                        always_takeover_after_intervene=always_takeover_after_intervene,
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
                elif skill == "grasp_tote":
                    carry_cfg = (
                        CarryTeacherConfig(max_rim_retries=max_carry_retries)
                        if max_carry_retries is not None
                        else CarryTeacherConfig(max_rim_retries=2)
                    )
                    teacher = PrivilegedGraspToteTeacher(carry_cfg)
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                        intervene_streak=intervene_streak,
                        min_takeover_steps=min_takeover_steps,
                        handback_ratio=handback_ratio,
                        always_takeover_after_intervene=always_takeover_after_intervene,
                    )
                    if use_prefix:
                        from examples.g1_skills.pack_and_deliver import ReadyStancePolicy

                        pref_pol = ReadyStancePolicy(
                            retract_s=0.25,
                            lower_s=0.65,
                            max_settle_s=0.35,
                            target_pitch=pref_pitch,
                        )
                        pref_goal = SkillGoal(
                            verb="reset",
                            target_id="ready_stance",
                            metadata={"transition": "ready_stance"},
                        )
                        stages_res = harness.run_chained_episode(
                            case.config,
                            [(pref_goal, pref_pol, 2.5), (case.goal, dagger_pol, 18.0)],
                            post_done_hold_ticks=25,
                            hide_privileged=(True, False),
                            render_stages=(False, True),
                            load_loose_into_tote_slot=case.sixth_slot_local_xy,
                            extra_drift=drift,
                        )
                        res = stages_res[-1]
                    else:
                        res = harness.run_episode(
                            case.config,
                            case.goal,
                            dagger_pol,
                            max_seconds=18.0,
                            post_done_hold_ticks=25,
                            load_loose_into_tote_slot=case.sixth_slot_local_xy,
                            extra_drift=drift,
                        )
                    rescue_passed = grade_grasp_tote(res, case_id=case.case_id).passed
                    goal_for_save = case.goal
                elif skill == "set_down_tote":
                    teacher = PrivilegedSetDownToteTeacher(CarryTeacherConfig())
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                        intervene_streak=intervene_streak,
                        min_takeover_steps=min_takeover_steps,
                        handback_ratio=handback_ratio,
                        always_takeover_after_intervene=always_takeover_after_intervene,
                    )
                    res = harness.run_episode(
                        case.config,
                        case.goal,
                        dagger_pol,
                        max_seconds=9.0,
                        post_done_hold_ticks=25,
                        stage_set_down=case.staging,
                    )
                    rescue_passed = grade_set_down_tote(
                        res, case_id=case.case_id, goal_xy_m=case.goal_xy_m
                    ).passed
                    goal_for_save = case.goal
                else:
                    teacher = PrivilegedCarryTeacher(CarryTeacherConfig())
                    dagger_pol = InterventionDAggerPolicy(
                        student,
                        teacher,
                        intervene_pos_m=intervene_pos_m,
                        intervene_open=intervene_open,
                        intervene_vel=intervene_vel,
                        intervene_streak=intervene_streak,
                        min_takeover_steps=min_takeover_steps,
                        handback_ratio=handback_ratio,
                        always_takeover_after_intervene=always_takeover_after_intervene,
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
                intervention_count = dagger_pol.intervention_count
                student_steps = dagger_pol.student_steps
                teacher_steps = dagger_pol.teacher_steps
                if rescue_passed and dagger_pol.labeled_records:
                    ep_id = f"dagger_r{round_idx:02d}_{skill}_{case.case_id}_{seq_k:03d}"
                    ep_path = ep_dir / f"{ep_id}.h5"
                    mask = dagger_pol.build_intervention_mask(lead_in_steps=10)
                    save_episode_h5(
                        ep_path,
                        episode_id=ep_id,
                        skill=skill,
                        goal=goal_for_save,
                        decisions=dagger_pol.labeled_records,
                        seed=int(case.config.seed),
                        source=f"dagger_r{round_idx:02d}",
                        image_size=eff_image_size,
                        intervention_mask=mask,
                        extra_attrs={
                            "round": round_idx,
                            "pool_idx": pool_idx,
                            "probe_passed": probe_passed,
                            "intervene_step": intervene_step,
                            "intervention_count": intervention_count,
                            "intervention_steps": dagger_pol.intervention_steps,
                            "student_steps": student_steps,
                            "teacher_steps": teacher_steps,
                            "masked_steps": int(mask.sum()),
                        },
                    )
                    saved = True

            total_steps = student_steps + teacher_steps
            rows.append(
                {
                    "pool_idx": pool_idx,
                    "case_id": case.case_id,
                    "seed": int(case.config.seed),
                    "probe_passed": probe_passed,
                    "rescue_passed": rescue_passed,
                    "saved": saved,
                    "intervene_step": intervene_step,
                    "intervention_count": intervention_count,
                    "student_steps": student_steps,
                    "teacher_steps": teacher_steps,
                    "student_fraction": (
                        round(student_steps / total_steps, 3) if total_steps > 0 else 0.0
                    ),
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
    intervene_pos_m: float = 0.080,
    intervene_open: float = 0.50,
    intervene_vel: float = 0.28,
    intervene_streak: int = 3,
    min_takeover_steps: int = 12,
    handback_ratio: float = 0.50,
    always_takeover_after_intervene: bool = False,
    collect_on_pass: bool = False,
    seed: int = 0,
    wide: bool = False,
    live_drift: bool = False,
    ready_stance_prefix_fraction: float = 0.0,
    max_carry_retries: int | None = None,
) -> dict[str, Any]:
    """Run one failure-guided DAgger round, updating sampler state and saving rescue shards."""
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
            intervene_streak=intervene_streak,
            min_takeover_steps=min_takeover_steps,
            handback_ratio=handback_ratio,
            always_takeover_after_intervene=always_takeover_after_intervene,
            collect_on_pass=collect_on_pass,
            image_size=None,
            wide=wide,
            live_drift=live_drift,
            ready_stance_prefix_fraction=ready_stance_prefix_fraction,
            max_carry_retries=max_carry_retries,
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
                    intervene_streak=intervene_streak,
                    min_takeover_steps=min_takeover_steps,
                    handback_ratio=handback_ratio,
                    always_takeover_after_intervene=always_takeover_after_intervene,
                    collect_on_pass=collect_on_pass,
                    image_size=None,
                    wide=wide,
                    live_drift=live_drift,
                    ready_stance_prefix_fraction=ready_stance_prefix_fraction,
                    max_carry_retries=max_carry_retries,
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
    saved_rows = [r for r in rows if r["saved"]]
    saved = len(saved_rows)
    mean_student_frac = (
        round(sum(float(r.get("student_fraction", 0.0)) for r in saved_rows) / saved, 3)
        if saved > 0
        else 0.0
    )
    int_steps = sorted(
        int(r["intervene_step"]) for r in saved_rows if r.get("intervene_step") is not None
    )
    median_int_step = int_steps[len(int_steps) // 2] if int_steps else None
    summary = {
        "skill": skill,
        "round": round_idx,
        "checkpoint": str(checkpoint),
        "sampled": len(rows),
        "unique_pool_indices": len({int(r["pool_idx"]) for r in rows}),
        "probe_passed": probe_passed,
        "probe_success_rate": round(probe_passed / max(1, len(rows)), 4),
        "rescues_saved": saved,
        "mean_saved_student_fraction": mean_student_frac,
        "median_saved_intervene_step": median_int_step,
        "wall_s": round(time.perf_counter() - t0, 2),
        "trials": rows,
    }
    (output_dir / f"dagger_round_{round_idx:02d}.json").write_text(
        json.dumps(summary, indent=2) + "\n"
    )
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run SGS-guided Intervention-DAgger round")
    parser.add_argument(
        "--skill",
        choices=("pick", "place", "carry", "grasp_tote", "set_down_tote"),
        required=True,
    )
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
    parser.add_argument("--intervene-pos-m", type=float, default=0.080)
    parser.add_argument("--intervene-open", type=float, default=0.50)
    parser.add_argument("--intervene-vel", type=float, default=0.28)
    parser.add_argument("--intervene-streak", type=int, default=3)
    parser.add_argument("--min-takeover-steps", type=int, default=12)
    parser.add_argument("--handback-ratio", type=float, default=0.50)
    parser.add_argument("--permanent-takeover", action="store_true")
    parser.add_argument("--collect-on-pass", action="store_true")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--wide", action="store_true")
    parser.add_argument("--live-drift", action="store_true")
    parser.add_argument("--ready-stance-prefix-fraction", type=float, default=0.0)
    parser.add_argument("--max-carry-retries", type=int, default=None)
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
        intervene_streak=args.intervene_streak,
        min_takeover_steps=args.min_takeover_steps,
        handback_ratio=args.handback_ratio,
        always_takeover_after_intervene=args.permanent_takeover,
        collect_on_pass=args.collect_on_pass,
        seed=args.seed,
        wide=args.wide,
        live_drift=args.live_drift,
        ready_stance_prefix_fraction=args.ready_stance_prefix_fraction,
        max_carry_retries=args.max_carry_retries,
    )
    print(json.dumps({k: v for k, v in summary.items() if k != "trials"}, indent=2))


if __name__ == "__main__":
    main()
