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

"""Composed end-to-end 6-bottle Pack & Deliver (Pick -> Place x6 -> Carry) sequencer & evaluator.

Executes strictly through the normal 10 Hz continuous ``SkillAction -> SkillChunkExecutor ->
BodyTarget -> SonicDex1Task`` seam with zero test-time rewinding and zero privileged leakage
into camera-only policies or sequencing logic. Also provides a ``G1SkillModule`` policy factory
and ``ActionOffer`` builder for running the same frozen ACT checkpoints on the live
``unitree_g1_sonic_wbc`` blueprint.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import json
import multiprocessing
from pathlib import Path
import time
from typing import Any, Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
    SkillVerb,
)
from dimos.spec.actions import ActionOffer
from examples.g1_skills.act_policy import VisuomotorSkillPolicy
from examples.g1_skills.benchmarks import (
    PackAndDeliverCase,
    PackAndDeliverGrade,
    PackLayout,
    SplitName,
    generate_pack_and_deliver_split,
    grade_pack_and_deliver,
)
from examples.g1_skills.carry_teacher import CarryTeacherConfig, PrivilegedCarryTeacher
from examples.g1_skills.harness import (
    EpisodeResult,
    G1SkillHarness,
    StageSpec,
    load_reference_config,
)
from examples.g1_skills.pick_teacher import PickTeacherConfig, PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PlaceTeacherConfig, PrivilegedPlaceTeacher
from examples.g1_skills.tote_skills import (
    ComposedDeliverTotePolicy,
    WalkWithToteConfig,
    WalkWithTotePolicy,
)

PolicyMode = Literal["privileged", "act"]


def _default_ready_grips() -> np.ndarray[Any, Any]:
    """Exact pelvis-frame Dex1 grip midpoints of SONIC's settled standing ``default_q``."""
    return np.array(
        [[0.1500, 0.1950, -0.1900], [0.1500, -0.1950, -0.1900]],
        dtype=np.float64,
    )


def _default_ready_quats() -> np.ndarray[Any, Any]:
    """Exact pelvis-frame WXYZ wrist orientations of SONIC's settled standing ``default_q``."""
    raw = np.array(
        [[0.8065, 0.2187, 0.5373, -0.1147], [0.8065, -0.2187, 0.5373, 0.1147]],
        dtype=np.float64,
    )
    return raw / np.linalg.norm(raw, axis=-1, keepdims=True)


def _neutral_wrist_quats() -> np.ndarray[Any, Any]:
    q = Rotation.from_euler("zy", [0.0, 0.05]).as_quat(scalar_first=True)
    return np.asarray(np.vstack([q, q]), dtype=np.float64)


class ReadyStancePolicy:
    """Strictly deployable proprio-only transition returning both arms to SONIC's ``default_q`` stance.

    Phase 1 retracts any elevated/forward hand backward and outward while preserving height
    so arms never sweep across loose bottles or the tote. Phase 2 smoothly lowers both arms
    at <= 0.4 m/s to SONIC's natural hanging ready posture (matching ``t=0`` of every single
    skill's training distribution and keeping elbows strictly below the shoulder IK branch)
    and waits closed-loop until measured grips settle before declaring ``done``.
    """

    def __init__(
        self,
        *,
        retract_s: float = 0.45,
        lower_s: float = 1.00,
        max_settle_s: float = 0.80,
        dt_decision_s: float = 0.10,
        target_pitch: float = 0.24,
        ready_grips: np.ndarray[Any, Any] | None = None,
        ready_quats: np.ndarray[Any, Any] | None = None,
    ) -> None:
        self.retract_s = float(retract_s)
        self.lower_s = float(lower_s)
        self.max_settle_s = float(max_settle_s)
        self.dt_decision_s = float(dt_decision_s)
        self.target_pitch = float(target_pitch)
        self.ready_grips = (
            np.asarray(ready_grips, dtype=np.float64)
            if ready_grips is not None
            else _default_ready_grips()
        )
        self.ready_quats = (
            np.asarray(ready_quats, dtype=np.float64)
            if ready_quats is not None
            else _default_ready_quats()
        )
        self._start_grips = self.ready_grips.copy()
        self._lift_grips = self.ready_grips.copy()
        self._retract_grips = self.ready_grips.copy()
        self._lift_s = 0.0
        self._start_pitch = 0.0
        self._start_yaw = 0.0
        self._elapsed = 0.0
        self._settled_steps = 0

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        _ = goal
        self._start_grips = np.asarray(proprio.grips, dtype=np.float64).copy()
        self._lift_grips = self._start_grips.copy()
        self._retract_grips = self.ready_grips.copy()
        needs_vertical_clear = False
        # Lift straight up first if hands are forward & low (e.g. inside tote rims) so retract never drags the tote.
        for side in (0, 1):
            if float(self._start_grips[side, 0]) > 0.30 and float(self._start_grips[side, 2]) < 0.16:
                self._lift_grips[side, 2] = 0.22
                needs_vertical_clear = True
            self._retract_grips[side, 2] = max(
                float(self._lift_grips[side, 2]),
                float(self.ready_grips[side, 2]),
            )
            if float(self._start_grips[side, 0]) > 0.25:
                self._retract_grips[side, 2] = max(self._retract_grips[side, 2], 0.16)
        self._lift_s = 0.35 if needs_vertical_clear else 0.0
        self._start_pitch = float(proprio.torso_pitch)
        enc = np.asarray(proprio.encoder_q, dtype=np.float64).reshape(-1)
        self._start_yaw = float(enc[12]) if enc.size >= 13 else 0.0
        self._elapsed = 0.0
        self._settled_steps = 0

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        _ = (sensors, privileged)
        self._elapsed += self.dt_decision_s
        ramp_s = self._lift_s + self.retract_s + self.lower_s
        max_s = ramp_s + self.max_settle_s
        mid_pitch = 0.5 * (self._start_pitch + self.target_pitch)

        if self._lift_s > 0.0 and self._elapsed <= self._lift_s:
            frac = min(1.0, self._elapsed / max(self._lift_s, 1e-6))
            grips = self._start_grips + frac * (self._lift_grips - self._start_grips)
            quats = _neutral_wrist_quats()
            pitch = self._start_pitch
            yaw = self._start_yaw
        elif self._elapsed <= self._lift_s + self.retract_s:
            frac = min(1.0, (self._elapsed - self._lift_s) / max(self.retract_s, 1e-6))
            grips = self._lift_grips + frac * (self._retract_grips - self._lift_grips)
            quats = _neutral_wrist_quats()
            pitch = self._start_pitch + frac * (mid_pitch - self._start_pitch)
            yaw = self._start_yaw * (1.0 - frac)
        else:
            frac = min(
                1.0, (self._elapsed - self._lift_s - self.retract_s) / max(self.lower_s, 1e-6)
            )
            grips = self._retract_grips + frac * (self.ready_grips - self._retract_grips)
            quats = self.ready_quats
            pitch = mid_pitch + frac * (self.target_pitch - mid_pitch)
            yaw = 0.0

        measured = np.asarray(proprio.grips, dtype=np.float64)
        at_ready = (
            float(measured[:, 2].max()) <= -0.05
            and float(measured[:, 0].max()) <= 0.28
            and abs(float(proprio.torso_pitch)) <= 0.28
        )
        if self._elapsed + 1e-6 >= ramp_s and at_ready:
            self._settled_steps += 1
        else:
            self._settled_steps = 0

        done = (self._settled_steps >= 2) or (self._elapsed + 1e-6 >= max_s)
        return SkillAction.from_grips(
            grips=grips,
            wrist_quat=quats,
            openings=(1.0, 1.0),
            pitch=float(pitch),
            yaw=float(yaw),
            done=done,
        )


def detect_bottle_in_hand(
    proprio: SkillProprioception,
    hand: int,
    *,
    min_shaft_rad: float = 2.45,
    max_shaft_rad: float = 4.75,
    min_lift_grip_z_pelvis_m: float = 0.04,
) -> bool:
    """Purely onboard Dex1 proprioceptive grasp confirmation (zero privileged state).

    On Unitree Dex1, closing empty travels below ~2.2 rad while pinching a 60-77 mm bottle
    stalls the finger shaft inside [2.45, 4.75] rad (Amber ~3.86 rad, Wine/Chestnut ~3.4 rad).
    """
    shaft = float(proprio.finger_shaft_rad[hand])
    grip_z = float(proprio.grips[hand][2])
    if grip_z < min_lift_grip_z_pelvis_m:
        return False
    if np.isnan(shaft):
        return float(proprio.openings[hand]) <= 0.65
    return min_shaft_rad <= shaft <= max_shaft_rad


@dataclass(frozen=True)
class ACTSkillBundle:
    """Frozen camera-only checkpoints and per-skill receding-horizon execution settings.

    Supports either monolithic ``carry_checkpoint`` (v1) or decomposed
    ``grasp_tote_checkpoint`` + ``WalkWithTotePolicy`` + ``set_down_tote_checkpoint`` (v2).
    """

    pick_checkpoint: Path
    place_checkpoint: Path
    carry_checkpoint: Path | None = None
    grasp_tote_checkpoint: Path | None = None
    set_down_tote_checkpoint: Path | None = None
    device: str = "cpu"
    pick_exec_horizon: int = 4
    place_exec_horizon: int = 1
    carry_exec_horizon: int = 6
    grasp_tote_exec_horizon: int = 4
    set_down_tote_exec_horizon: int = 4
    temporal_ensemble_k: float = 0.0


def make_act_policy_factory(bundle: ACTSkillBundle) -> Callable[[SkillVerb], SkillPolicy]:
    """Load frozen checkpoints once and return a ``G1SkillModule``-compatible policy factory."""
    policies: dict[SkillVerb, SkillPolicy] = {
        "pick": VisuomotorSkillPolicy.from_checkpoint(
            bundle.pick_checkpoint,
            device=bundle.device,
            temporal_ensemble_k=bundle.temporal_ensemble_k,
            exec_horizon=bundle.pick_exec_horizon,
        ),
        "place": VisuomotorSkillPolicy.from_checkpoint(
            bundle.place_checkpoint,
            device=bundle.device,
            temporal_ensemble_k=bundle.temporal_ensemble_k,
            exec_horizon=bundle.place_exec_horizon,
        ),
    }
    if bundle.grasp_tote_checkpoint is not None and bundle.set_down_tote_checkpoint is not None:
        grasp_pol = VisuomotorSkillPolicy.from_checkpoint(
            bundle.grasp_tote_checkpoint,
            device=bundle.device,
            temporal_ensemble_k=bundle.temporal_ensemble_k,
            exec_horizon=bundle.grasp_tote_exec_horizon,
        )
        set_down_pol = VisuomotorSkillPolicy.from_checkpoint(
            bundle.set_down_tote_checkpoint,
            device=bundle.device,
            temporal_ensemble_k=bundle.temporal_ensemble_k,
            exec_horizon=bundle.set_down_tote_exec_horizon,
        )
        policies["carry"] = ComposedDeliverTotePolicy(
            grasp_pol, WalkWithTotePolicy(WalkWithToteConfig()), set_down_pol
        )
    elif bundle.carry_checkpoint is not None:
        policies["carry"] = VisuomotorSkillPolicy.from_checkpoint(
            bundle.carry_checkpoint,
            device=bundle.device,
            temporal_ensemble_k=bundle.temporal_ensemble_k,
            exec_horizon=bundle.carry_exec_horizon,
        )
    else:
        raise ValueError(
            "ACTSkillBundle requires either carry_checkpoint or both "
            "grasp_tote_checkpoint and set_down_tote_checkpoint"
        )

    def _factory(verb: SkillVerb) -> SkillPolicy:
        if verb == "reset":
            return ReadyStancePolicy()
        if verb not in policies:
            raise ValueError(f"Unsupported skill verb: {verb}")
        return policies[verb]

    return _factory


def _resolve_manifest_device(raw_device: str) -> str:
    import torch

    if raw_device == "auto":
        # Prefer CUDA when available; avoid macOS MPS inside forkserver workers where
        # Metal's MTLCompilerService XPC connection fails across fork().
        if torch.cuda.is_available():
            return "cuda"
        return "cpu"
    if raw_device == "mps" and not torch.backends.mps.is_available():
        return "cpu"
    if raw_device.startswith("cuda") and not torch.cuda.is_available():
        return "cpu"
    return raw_device


def _warmup_act_policy(policy: VisuomotorSkillPolicy, verb: SkillVerb) -> None:
    """Compile backend kernels (e.g. PyTorch MPS Metal shaders) before the first live tick."""
    w, h = policy.config.image_size
    dummy_proprio = SkillProprioception(
        ts=0.0,
        encoder_q=np.zeros(29, dtype=np.float64),
        wrists=np.zeros((2, 3), dtype=np.float64),
        wrist_quat=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]], dtype=np.float64),
        grips=np.zeros((2, 3), dtype=np.float64),
        openings=(1.0, 1.0),
        finger_shaft_rad=(5.4, 5.4),
        finger_effort=(0.0, 0.0),
        torso_pitch=0.0,
        pelvis_quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
        pelvis_pos=np.zeros(3, dtype=np.float64),
    )
    dummy_sensors = SkillSensorPacket(
        head_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        head_depth=np.ones((h, w), dtype=np.float32),
        head_ts=0.0,
        left_wrist_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        left_wrist_ts=0.0,
        right_wrist_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        right_wrist_ts=0.0,
    )
    dummy_goal = SkillGoal(
        verb=verb,
        target_id="warmup",
        hand=0 if verb in ("pick", "place") else None,
        metadata={"slot_idx": 0},
    )
    policy.reset(dummy_goal, dummy_proprio)
    policy.act(dummy_proprio, sensors=dummy_sensors)
    if policy.device.type == "mps":
        import torch

        torch.mps.synchronize()


def policy_factory_from_manifest(manifest: dict[str, Any]) -> Callable[[SkillVerb], SkillPolicy]:
    """Build a frozen ACT + ReadyStance policy factory from a ``G1SkillModule`` JSON manifest."""
    import torch

    num_threads = int(manifest.get("num_threads", 1))
    device = _resolve_manifest_device(str(manifest.get("device", "auto")))
    ckpts = dict(manifest.get("checkpoints", {}))
    use_spawned_worker = bool(manifest.get("spawn_inference_worker", device == "mps"))
    grasp_ckpt = ckpts.get("grasp_tote")
    set_down_ckpt = ckpts.get("set_down_tote")
    carry_ckpt = ckpts.get("carry")
    if use_spawned_worker:
        from examples.g1_skills.mps_worker import SpawnedACTPolicyClient

        client = SpawnedACTPolicyClient(
            pick_checkpoint=Path(str(ckpts["pick"])),
            place_checkpoint=Path(str(ckpts["place"])),
            carry_checkpoint=None if carry_ckpt is None else Path(str(carry_ckpt)),
            grasp_tote_checkpoint=None if grasp_ckpt is None else Path(str(grasp_ckpt)),
            set_down_tote_checkpoint=None if set_down_ckpt is None else Path(str(set_down_ckpt)),
            device=device,
            num_threads=num_threads,
            pick_exec_horizon=int(manifest.get("pick_exec_horizon", 4)),
            place_exec_horizon=int(manifest.get("place_exec_horizon", 2)),
            carry_exec_horizon=int(manifest.get("carry_exec_horizon", 6)),
            grasp_tote_exec_horizon=int(manifest.get("grasp_tote_exec_horizon", 4)),
            set_down_tote_exec_horizon=int(manifest.get("set_down_tote_exec_horizon", 4)),
            temporal_ensemble_k=float(manifest.get("temporal_ensemble_k", 0.0)),
            warmup=bool(manifest.get("warmup", True)),
        )
        return client.make_factory(ReadyStancePolicy)

    if num_threads >= 1:
        torch.set_num_threads(num_threads)
    bundle = ACTSkillBundle(
        pick_checkpoint=Path(str(ckpts["pick"])),
        place_checkpoint=Path(str(ckpts["place"])),
        carry_checkpoint=None if carry_ckpt is None else Path(str(carry_ckpt)),
        grasp_tote_checkpoint=None if grasp_ckpt is None else Path(str(grasp_ckpt)),
        set_down_tote_checkpoint=None if set_down_ckpt is None else Path(str(set_down_ckpt)),
        device=device,
        pick_exec_horizon=int(manifest.get("pick_exec_horizon", 4)),
        place_exec_horizon=int(manifest.get("place_exec_horizon", 2)),
        carry_exec_horizon=int(manifest.get("carry_exec_horizon", 6)),
        grasp_tote_exec_horizon=int(manifest.get("grasp_tote_exec_horizon", 4)),
        set_down_tote_exec_horizon=int(manifest.get("set_down_tote_exec_horizon", 4)),
        temporal_ensemble_k=float(manifest.get("temporal_ensemble_k", 0.0)),
    )
    factory = make_act_policy_factory(bundle)
    if bool(manifest.get("warmup", True)):
        for verb in ("pick", "place", "carry"):
            pol = factory(verb)
            if isinstance(pol, VisuomotorSkillPolicy):
                _warmup_act_policy(pol, verb)
            elif isinstance(pol, ComposedDeliverTotePolicy):
                if isinstance(pol.grasp_policy, VisuomotorSkillPolicy):
                    _warmup_act_policy(pol.grasp_policy, "carry")
                if isinstance(pol.set_down_policy, VisuomotorSkillPolicy):
                    _warmup_act_policy(pol.set_down_policy, "carry")
    return factory


def build_pack_and_deliver_offers(
    case: PackAndDeliverCase,
) -> tuple[tuple[ActionOffer, ...], dict[tuple[str, str], dict[str, Any]]]:
    """Build standard DimOS ``ActionOffer`` entries and ``G1SkillModule`` goal metadata."""
    offers: list[ActionOffer] = []
    overrides: dict[tuple[str, str], dict[str, Any]] = {}
    for step in case.plan:
        short = step.bottle_id.rsplit("/", 1)[-1]
        pick_target = f"bottle_{short}"
        place_target = f"tote_slot_{step.slot_idx}_{short}"
        offers.append(
            ActionOffer(
                verb="pick",
                target=pick_target,
                label=f"Pick {short} ({'left' if step.hand == 0 else 'right'})",
                object_name=short,
                requires=("idle",),
                produces=f"holding_{short}",
            )
        )
        overrides[("pick", pick_target)] = {
            "hand": step.hand,
            "metadata": {"case_id": case.case_id, "bottle_id": step.bottle_id},
        }
        offers.append(
            ActionOffer(
                verb="place",
                target=place_target,
                label=f"Place {short} in slot {step.slot_idx}",
                object_name=f"Tote slot {step.slot_idx}",
                requires=("idle",),
                produces=f"packed_slot_{step.slot_idx}",
            )
        )
        overrides[("place", place_target)] = {
            "hand": step.hand,
            "metadata": {
                "case_id": case.case_id,
                "slot_idx": step.slot_idx,
                "slot_local_xy": step.slot_local_xy,
                "bottle_id": step.bottle_id,
            },
        }

    offers.append(
        ActionOffer(
            verb="carry",
            target="blue_tote",
            label="Carry packed tote to Desk 11",
            object_name="Blue tote",
            requires=("idle",),
            produces="delivered",
        )
    )
    overrides[("carry", "blue_tote")] = {
        "hand": None,
        "metadata": dict(case.carry_goal.metadata),
    }
    return tuple(offers), overrides


class PackAndDeliverSequencer:
    """Closed-loop 6-bottle Pack & Deliver task manager using strictly deployable observations.

    Schedules ``Pick -> Place -> ReadyStance`` across all 6 bottles in back-row-first order,
    performs onboard Dex1 finger-shaft grasp verification with bounded pick retries on
    empty-air misses, transitions to a clean neutral stance, and executes ``Carry``.
    """

    def __init__(
        self,
        case: PackAndDeliverCase,
        policy_factory: Callable[[SkillVerb], SkillPolicy],
        *,
        hide_privileged: bool,
        render_cameras: bool,
        max_pick_retries: int = 1,
        pick_seconds: float = 11.0,
        place_seconds: float = 10.5,
        carry_seconds: float = 56.0,
        canonical_bottle_family: str | None = None,
        skip_ready_between_bottles: bool = False,
    ) -> None:
        self.case = case
        self.policy_factory = policy_factory
        self.hide_privileged = bool(hide_privileged)
        self.render_cameras = bool(render_cameras)
        self.max_pick_retries = max(0, int(max_pick_retries))
        self.pick_seconds = float(pick_seconds)
        self.place_seconds = float(place_seconds)
        self.carry_seconds = float(carry_seconds)
        self.canonical_bottle_family = canonical_bottle_family
        self.skip_ready_between_bottles = bool(skip_ready_between_bottles)

        self._step_cursor: int = 0
        self._phase: Literal[
            "pick", "retry_ready", "place", "post_place_ready", "carry", "done"
        ] = "pick"
        self._pick_retries_for_step: int = 0
        self._ready_policy = ReadyStancePolicy()
        self.events: list[dict[str, Any]] = []

    def _effective_target_id(self, bottle_id: str) -> str:
        # In privileged mode the teacher needs the exact MuJoCo body name.
        if not self.hide_privileged or not self.canonical_bottle_family:
            return bottle_id
        return f"/world/Handling/{self.canonical_bottle_family}"

    def _make_pick_stage(self) -> StageSpec:
        step = self.case.plan[self._step_cursor]
        goal = SkillGoal(
            verb="pick",
            target_id=self._effective_target_id(step.bottle_id),
            hand=step.hand,
            metadata={
                "case_id": self.case.case_id,
                "step_idx": step.step_idx,
                "retry": self._pick_retries_for_step,
                "physical_bottle_id": step.bottle_id,
            },
        )
        return StageSpec(
            goal=goal,
            policy=self.policy_factory("pick"),
            max_seconds=self.pick_seconds,
            hide_privileged=self.hide_privileged,
            render_cameras=self.render_cameras,
            label=f"pick_{step.step_idx}_r{self._pick_retries_for_step}",
        )

    def _make_place_stage(self) -> StageSpec:
        step = self.case.plan[self._step_cursor]
        goal = SkillGoal(
            verb="place",
            target_id=self._effective_target_id(step.bottle_id),
            hand=step.hand,
            metadata={
                "case_id": self.case.case_id,
                "step_idx": step.step_idx,
                "occupancy": self._step_cursor,
                "slot_idx": step.slot_idx,
                "slot_local_xy": step.slot_local_xy,
                "physical_bottle_id": step.bottle_id,
            },
        )
        return StageSpec(
            goal=goal,
            policy=self.policy_factory("place"),
            max_seconds=self.place_seconds,
            hide_privileged=self.hide_privileged,
            render_cameras=self.render_cameras,
            label=f"place_{step.step_idx}_s{step.slot_idx}",
        )

    def _make_ready_stage(self, label: str) -> StageSpec:
        return StageSpec(
            goal=SkillGoal(
                verb="place",
                target_id="ready_stance",
                hand=None,
                metadata={"case_id": self.case.case_id, "transition": label},
            ),
            policy=self._ready_policy,
            max_seconds=2.6,
            hide_privileged=True,
            render_cameras=False,
            label=label,
        )

    def _make_carry_stage(self) -> StageSpec:
        return StageSpec(
            goal=self.case.carry_goal,
            policy=self.policy_factory("carry"),
            max_seconds=self.carry_seconds,
            hide_privileged=self.hide_privileged,
            render_cameras=self.render_cameras,
            label="carry_deliver",
        )

    def next_stage(
        self,
        next_idx: int,
        last_result: EpisodeResult | None,
        delayed_proprio: SkillProprioception,
    ) -> StageSpec | None:
        if next_idx == 0 or last_result is None:
            self._phase = "pick"
            self._step_cursor = 0
            self._pick_retries_for_step = 0
            return self._make_pick_stage()

        if last_result.fault is not None:
            self._phase = "done"
            return None

        if self._phase == "pick":
            step = self.case.plan[self._step_cursor]
            held = detect_bottle_in_hand(delayed_proprio, step.hand)
            self.events.append(
                {
                    "stage": last_result.metadata.get("label", "pick"),
                    "step_idx": step.step_idx,
                    "hand": step.hand,
                    "completed": last_result.completed_by_policy,
                    "shaft_rad": round(float(delayed_proprio.finger_shaft_rad[step.hand]), 3),
                    "grip_z": round(float(delayed_proprio.grips[step.hand][2]), 3),
                    "onboard_held": held,
                }
            )
            if not held:
                if self._pick_retries_for_step < self.max_pick_retries:
                    self._pick_retries_for_step += 1
                    self._phase = "retry_ready"
                    return self._make_ready_stage(f"retry_ready_{step.step_idx}")
                # Out of retries for this bottle: reset stance and advance to remaining bottles.
                self._step_cursor += 1
                self._pick_retries_for_step = 0
                self._phase = "post_place_ready"
                return self._make_ready_stage(f"skip_ready_{step.step_idx}")
            self._phase = "place"
            return self._make_place_stage()

        if self._phase == "retry_ready":
            self._phase = "pick"
            return self._make_pick_stage()

        if self._phase == "place":
            step = self.case.plan[self._step_cursor]
            self.events.append(
                {
                    "stage": last_result.metadata.get("label", "place"),
                    "step_idx": step.step_idx,
                    "slot_idx": step.slot_idx,
                    "completed": last_result.completed_by_policy,
                    "sim_s": round(float(last_result.elapsed_sim_s), 2),
                }
            )
            self._step_cursor += 1
            self._pick_retries_for_step = 0
            if self._step_cursor >= len(self.case.plan):
                self._phase = "post_place_ready"
                return self._make_ready_stage("pre_carry_ready")
            if self.skip_ready_between_bottles:
                self._phase = "pick"
                return self._make_pick_stage()
            self._phase = "post_place_ready"
            return self._make_ready_stage(f"post_place_ready_{step.step_idx}")

        if self._phase == "post_place_ready":
            if self._step_cursor >= len(self.case.plan):
                self._phase = "carry"
                return self._make_carry_stage()
            self._phase = "pick"
            return self._make_pick_stage()

        if self._phase == "carry":
            self.events.append(
                {
                    "stage": "carry_deliver",
                    "completed": last_result.completed_by_policy,
                    "sim_s": round(float(last_result.elapsed_sim_s), 2),
                }
            )
            self._phase = "done"
            return None

        return None


def _privileged_policy_factory(verb: SkillVerb) -> SkillPolicy:
    if verb == "pick":
        return PrivilegedPickTeacher(PickTeacherConfig())
    if verb == "place":
        return PrivilegedPlaceTeacher(PlaceTeacherConfig())
    if verb == "carry":
        return PrivilegedCarryTeacher(CarryTeacherConfig())
    raise ValueError(f"Unsupported skill verb: {verb}")


def _run_pack_worker_batch(
    reset_json: str,
    split: SplitName,
    layout: PackLayout,
    count: int,
    indices: list[int],
    *,
    policy_mode: PolicyMode,
    bundle_dict: dict[str, Any] | None,
    randomize_physics: bool,
    randomize_delays: bool,
    randomize_camera_noise: bool,
    max_pick_retries: int,
    canonical_bottle_family: str | None,
) -> list[dict[str, Any]]:
    base_cfg = load_reference_config(Path(reset_json))
    all_cases = generate_pack_and_deliver_split(
        base_cfg,
        split,
        count=count,
        layout=layout,
        randomize_physics=randomize_physics,
        randomize_delays=randomize_delays,
        randomize_camera_noise=randomize_camera_noise,
    )
    selected = [all_cases[i] for i in indices]

    if policy_mode == "act":
        assert bundle_dict is not None
        bundle = ACTSkillBundle(
            pick_checkpoint=Path(bundle_dict["pick_checkpoint"]),
            place_checkpoint=Path(bundle_dict["place_checkpoint"]),
            carry_checkpoint=(
                Path(bundle_dict["carry_checkpoint"])
                if bundle_dict.get("carry_checkpoint") is not None
                else None
            ),
            grasp_tote_checkpoint=(
                Path(bundle_dict["grasp_tote_checkpoint"])
                if bundle_dict.get("grasp_tote_checkpoint") is not None
                else None
            ),
            set_down_tote_checkpoint=(
                Path(bundle_dict["set_down_tote_checkpoint"])
                if bundle_dict.get("set_down_tote_checkpoint") is not None
                else None
            ),
            device=str(bundle_dict["device"]),
            pick_exec_horizon=int(bundle_dict["pick_exec_horizon"]),
            place_exec_horizon=int(bundle_dict["place_exec_horizon"]),
            carry_exec_horizon=int(bundle_dict["carry_exec_horizon"]),
            grasp_tote_exec_horizon=int(bundle_dict.get("grasp_tote_exec_horizon", 4)),
            set_down_tote_exec_horizon=int(bundle_dict.get("set_down_tote_exec_horizon", 4)),
            temporal_ensemble_k=float(bundle_dict["temporal_ensemble_k"]),
        )
        factory = make_act_policy_factory(bundle)
        hide_priv = True
        render_cams = True
    else:
        factory = _privileged_policy_factory
        hide_priv = False
        render_cams = False

    rows: list[dict[str, Any]] = []
    with G1SkillHarness(base_cfg, render_cameras=render_cams) as harness:
        for case in selected:
            t0 = time.perf_counter()
            sequencer = PackAndDeliverSequencer(
                case,
                factory,
                hide_privileged=hide_priv,
                render_cameras=render_cams,
                max_pick_retries=max_pick_retries,
                canonical_bottle_family=canonical_bottle_family,
            )
            stage_results = harness.run_sequenced_episode(
                case.config,
                sequencer.next_stage,
                max_total_seconds=220.0,
                post_done_hold_ticks=25,
            )
            grade: PackAndDeliverGrade = grade_pack_and_deliver(
                stage_results,
                case_id=case.case_id,
                layout=case.layout,
            )
            row = grade.to_dict()
            row.update(
                policy=policy_mode,
                wall_s=round(time.perf_counter() - t0, 2),
                events=sequencer.events,
            )
            rows.append(row)
    return rows


def evaluate_pack_and_deliver(
    reset_json: Path,
    *,
    split: SplitName = "dev",
    layout: PackLayout = "office",
    count: int = 8,
    workers: int = 1,
    policy_mode: PolicyMode = "privileged",
    bundle: ACTSkillBundle | None = None,
    randomize_physics: bool = True,
    randomize_delays: bool = True,
    randomize_camera_noise: bool | None = None,
    max_pick_retries: int = 1,
    canonical_bottle_family: str | None = None,
) -> dict[str, Any]:
    """Run ``count`` single-pass composed 6-bottle Pack & Deliver episodes."""
    t_start = time.perf_counter()
    if policy_mode == "act" and bundle is None:
        raise ValueError("policy_mode='act' requires an ACTSkillBundle of frozen checkpoints")
    cam_noise = (policy_mode == "act") if randomize_camera_noise is None else randomize_camera_noise
    workers = max(1, min(workers, count))

    buckets: list[list[int]] = [[] for _ in range(workers)]
    for i in range(count):
        buckets[i % workers].append(i)

    bundle_dict = (
        {
            "pick_checkpoint": str(bundle.pick_checkpoint),
            "place_checkpoint": str(bundle.place_checkpoint),
            "carry_checkpoint": (
                None if bundle.carry_checkpoint is None else str(bundle.carry_checkpoint)
            ),
            "grasp_tote_checkpoint": (
                None if bundle.grasp_tote_checkpoint is None else str(bundle.grasp_tote_checkpoint)
            ),
            "set_down_tote_checkpoint": (
                None
                if bundle.set_down_tote_checkpoint is None
                else str(bundle.set_down_tote_checkpoint)
            ),
            "device": bundle.device,
            "pick_exec_horizon": bundle.pick_exec_horizon,
            "place_exec_horizon": bundle.place_exec_horizon,
            "carry_exec_horizon": bundle.carry_exec_horizon,
            "grasp_tote_exec_horizon": bundle.grasp_tote_exec_horizon,
            "set_down_tote_exec_horizon": bundle.set_down_tote_exec_horizon,
            "temporal_ensemble_k": bundle.temporal_ensemble_k,
        }
        if bundle is not None
        else None
    )

    rows: list[dict[str, Any]] = []
    if workers == 1:
        rows = _run_pack_worker_batch(
            str(reset_json),
            split,
            layout,
            count,
            buckets[0],
            policy_mode=policy_mode,
            bundle_dict=bundle_dict,
            randomize_physics=randomize_physics,
            randomize_delays=randomize_delays,
            randomize_camera_noise=cam_noise,
            max_pick_retries=max_pick_retries,
            canonical_bottle_family=canonical_bottle_family,
        )
    else:
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=multiprocessing.get_context("spawn")
        ) as pool:
            futs = [
                pool.submit(
                    _run_pack_worker_batch,
                    str(reset_json),
                    split,
                    layout,
                    count,
                    bucket,
                    policy_mode=policy_mode,
                    bundle_dict=bundle_dict,
                    randomize_physics=randomize_physics,
                    randomize_delays=randomize_delays,
                    randomize_camera_noise=cam_noise,
                    max_pick_retries=max_pick_retries,
                    canonical_bottle_family=canonical_bottle_family,
                )
                for bucket in buckets
                if bucket
            ]
            for fut in futs:
                rows.extend(fut.result())

    rows.sort(key=lambda r: str(r["case_id"]))
    passed = sum(1 for r in rows if r["passed"])
    mean_packed = round(
        sum(int(r["bottles_packed_before_carry"]) for r in rows) / max(1, len(rows)), 2
    )
    mean_delivered = round(
        sum(int(r["bottles_delivered_upright"]) for r in rows) / max(1, len(rows)), 2
    )
    tote_dest = sum(1 for r in rows if r["tote_on_dest"])
    errs = [float(r["placement_error_m"]) for r in rows if r["tote_on_dest"]]
    mean_err_mm = round(float(np.mean(errs)) * 1000.0, 1) if errs else None

    return {
        "skill": "pack_and_deliver",
        "policy": policy_mode,
        "layout": layout,
        "split": split,
        "count": len(rows),
        "passed": passed,
        "success_rate": round(passed / max(1, len(rows)), 4),
        "mean_bottles_packed_before_carry": mean_packed,
        "mean_bottles_delivered_upright": mean_delivered,
        "tote_on_dest_count": tote_dest,
        "mean_placement_err_mm": mean_err_mm,
        "wall_s": round(time.perf_counter() - t_start, 2),
        "randomize_physics": randomize_physics,
        "randomize_delays": randomize_delays,
        "randomize_camera_noise": cam_noise,
        "canonical_bottle_family": canonical_bottle_family,
        "trials": rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Evaluate composed end-to-end 6-bottle Pack & Deliver in Sim2"
    )
    parser.add_argument("--policy", choices=("privileged", "act"), default="privileged")
    parser.add_argument(
        "--layout", choices=("office", "front_arc", "two_loose", "one_loose"), default="office"
    )
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--split", choices=("train", "dev", "eval"), default="dev")
    parser.add_argument("--count", type=int, default=4)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--pick-checkpoint", type=Path, default=None)
    parser.add_argument("--place-checkpoint", type=Path, default=None)
    parser.add_argument("--carry-checkpoint", type=Path, default=None)
    parser.add_argument("--grasp-tote-checkpoint", type=Path, default=None)
    parser.add_argument("--set-down-tote-checkpoint", type=Path, default=None)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--pick-exec-horizon", type=int, default=4)
    parser.add_argument("--place-exec-horizon", type=int, default=1)
    parser.add_argument("--carry-exec-horizon", type=int, default=6)
    parser.add_argument("--grasp-tote-exec-horizon", type=int, default=4)
    parser.add_argument("--set-down-tote-exec-horizon", type=int, default=4)
    parser.add_argument("--temporal-ensemble-k", type=float, default=0.0)
    parser.add_argument("--max-pick-retries", type=int, default=1)
    parser.add_argument("--canonical-bottle-family", type=str, default=None)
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

    bundle: ACTSkillBundle | None = None
    if args.policy == "act":
        has_carry = args.carry_checkpoint is not None
        has_decomposed = (
            args.grasp_tote_checkpoint is not None and args.set_down_tote_checkpoint is not None
        )
        if not (args.pick_checkpoint and args.place_checkpoint and (has_carry or has_decomposed)):
            raise SystemExit(
                "--policy act requires --pick-checkpoint, --place-checkpoint, and either "
                "--carry-checkpoint or both --grasp-tote-checkpoint and --set-down-tote-checkpoint"
            )
        bundle = ACTSkillBundle(
            pick_checkpoint=args.pick_checkpoint,
            place_checkpoint=args.place_checkpoint,
            carry_checkpoint=args.carry_checkpoint,
            grasp_tote_checkpoint=args.grasp_tote_checkpoint,
            set_down_tote_checkpoint=args.set_down_tote_checkpoint,
            device=args.device,
            pick_exec_horizon=args.pick_exec_horizon,
            place_exec_horizon=args.place_exec_horizon,
            carry_exec_horizon=args.carry_exec_horizon,
            grasp_tote_exec_horizon=args.grasp_tote_exec_horizon,
            set_down_tote_exec_horizon=args.set_down_tote_exec_horizon,
            temporal_ensemble_k=args.temporal_ensemble_k,
        )

    summary = evaluate_pack_and_deliver(
        args.reset_json,
        split=args.split,
        layout=args.layout,
        count=args.count,
        workers=args.workers,
        policy_mode=args.policy,
        bundle=bundle,
        randomize_physics=not args.no_physics_rand,
        randomize_delays=not args.no_delay_rand,
        randomize_camera_noise=cam_noise,
        max_pick_retries=args.max_pick_retries,
        canonical_bottle_family=args.canonical_bottle_family,
    )
    rendered = json.dumps(summary, indent=2)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "trials"}, indent=2))


if __name__ == "__main__":
    main()
