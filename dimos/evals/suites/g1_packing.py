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

"""One loose pump, five packed, two measured worktops and one instrumented transfer.

Use an explicit local plan. Dev and reserve identify physical variants of
one reviewed station. Only closed dev trials can inform a motion proposal.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
import hashlib
from pathlib import Path
import tempfile
from typing import Any

import numpy as np
from pydantic import TypeAdapter, ValidationError

from dimos.autoresearch.artifact import digest
from dimos.autoresearch.session import TrialRecord
from dimos.evals.autoresearch import Development, Practice, Proposal
from dimos.evals.environments.g1_packing import PackingConfig, PackingEnvironment, grade_packing
from dimos.evals.types import EvalCase
from dimos.robot.unitree.g1.packing import PackingCandidate
from dimos.robot.unitree.g1.packing_artifact import open_packing_candidate, pack_packing_candidate
from dimos.robot.unitree.g1.tote_walk import OpposingTables


def case(name: str, config: PackingConfig) -> EvalCase:
    """Also usable directly with EvalRunner for calibration and interruption challenges."""
    return EvalCase(
        id=f"g1_packing_{name}",
        inputs="Load the loose pump, verify six upright bottles, carry the tote across the aisle, "
        "set it down on the receiving bench and withdraw.",
        environment=PackingEnvironment(**config.model_dump()),
        grade=grade_packing,
        tags=frozenset({"g1", "packing", name}),
        timeout_s=250,
    )


def load_cases(data: bytes) -> list[EvalCase]:
    profiles = TypeAdapter(dict[str, list[PackingConfig]]).validate_json(data)
    if set(profiles) != {"dev", "heldout"} or not all(profiles.values()):
        raise ValueError("Provide separate development and heldout packing profiles")
    first = profiles["dev"][0]
    # A different marked approach changes the initial localization prior.
    # Work surfaces, goal, capture, object geometry and grader stay fixed.
    station = first.site.model_dump(exclude={"mark_xy_m"})
    seen = set()
    cases = []
    for split in ("dev", "heldout"):
        for i, config in enumerate(profiles[split]):
            if (
                config.site.model_dump(exclude={"mark_xy_m"}) != station
                or config.bodies != first.bodies
                or config.profile != first.profile
                or config.require_drive_margin != first.require_drive_margin
                or config.register_heights != first.register_heights
                or config.placement_tolerance_m != first.placement_tolerance_m
                or config.heading != "floor_mark"
                or config.interrupt
            ):
                raise ValueError("Use one reviewed station, unregistered IMU and no interruptions")
            # Copying the files, toggling a recorder, or merely drawing another noise
            # seed from the same setup must not create an independent reserve case.
            variation = config.model_dump_json(
                exclude={
                    "scene": True,
                    "survey": True,
                    "output_root": True,
                    "record_scans": True,
                    "record_cameras": True,
                    "agent_artifacts": True,
                    "seed": True,
                    "proprioception": {"seed"},
                }
            )
            key = hashlib.sha256(variation.encode()).hexdigest()
            if key in seen:
                raise ValueError("Repeated physical case in the packing plan")
            seen.add(key)
            profile = config.model_copy(
                update={
                    name: PackingConfig.model_fields[name].default
                    for name in ("output_root", "agent_artifacts")
                }
            )
            test = case(f"{split}_{i}_{key[:16]}", profile)
            cases.append(replace(test, tags=test.tags | {split}))
    return cases


def baseline() -> PackingCandidate:
    """The centered pinch and measured turn used for initial development on opposing tables."""
    return PackingCandidate(
        name="Centered grip",
        hypothesis="Measure the first centered pinch with the frozen turn and visual landing.",
        walk=OpposingTables(
            steps=16,
            straight_steps=2,
            swing_height=0.14,
            departure_swing_height=0.145,
            sway=0.071,
            sway_lead=0.065,
            turn_first=0.415,
            step_seconds=0.48,
            hand_sway_fraction=0,
            double_support=0.14,
            smoothing_seconds=0.068,
        ),
        landing_bias_m=(-0.004, -0.001),
    )


@dataclass(frozen=True)
class ApproachFailure:
    """The first interrupted manipulation. There is no carry sample yet."""

    phase: str


@dataclass(frozen=True)
class PackingDiagnostics:
    """Evidence available to an offline proposal only, never to the feedback controller."""

    passed: bool
    base_up_n: float
    pad_min_n: float
    placed: bool
    miss_m: tuple[float, float]
    # Only drive-gated plans may use these signals to change the controller.
    outside_preview: int = 0
    limited_solves: int = 0
    outside_pad_n: float = 0.0
    slip_m_s: float = 0.0
    clear_steps: int = 0
    missed_steps: int = 0
    # A stable set-down can supply a landing residual even when the
    # independent position check rejects it. A drop cannot.
    stable_release: bool = False
    shifted_on_withdrawal: bool = False

    @classmethod
    def read(cls, trial: TrialRecord) -> PackingDiagnostics | ApproachFailure | None:
        if trial.split != "dev":
            raise ValueError("A proposal must not consume reserved trials")
        files = trial.evidence["artifacts"]
        if not isinstance(files, dict):
            raise ValueError("Missing grading files")

        def read_file(name: str) -> dict[str, Any]:
            item = files[name]
            if not isinstance(item, dict) or not isinstance(item.get("path"), str):
                raise ValueError(f"Missing {name} evidence")
            path = Path(str(item["path"]))
            if digest(path) != item["sha256"]:
                raise ValueError(f"Modified {name} evidence")
            return TypeAdapter(dict[str, Any]).validate_json(path.read_bytes())

        result = read_file("metrics")
        manifest = read_file("manifest")
        profile = PackingConfig.model_validate(manifest["config"])
        if manifest["candidate_sha256"] != trial.evidence["artifact_sha256"]:
            raise ValueError("Measurements came from a different candidate")
        if (
            not result.get("bottle_retained_to_insertion")
            or result["seated_s"] < 0.5
            or result["tote_pickup_m"] < 0.08
            or result["fixture_peak_n"] > 0.5
            or result["unexpected_support_n"] > 0.5
        ):
            if trial.score != 0:
                raise ValueError("A passing trial must have usable carry measurements")
            actions = result.get("execution", {}).get("results", ())
            if actions:
                phase = actions[-1]["phase"]
                if phase == "align" and actions[0]["phase"] == "done":
                    phase = "tote_align"
                if phase in _APPROACH_PROBES:
                    return ApproachFailure(phase)
            return None
        drive = result["body_drive"] if profile.require_drive_margin else None
        x, y = result["placement_xy_m"]
        gx, gy = profile.site.goal_xy_m
        exit_motion = result.get("withdrawal")
        return cls(
            bool(trial.score),
            result["hand_base_up_n"],
            result["pad_min_n"],
            bool(result["delivered"]),
            (x - gx, y - gy),
            drive["preview_violations"] if drive else 0,
            drive["limited_solves"] if drive else 0,
            result["extra_robot_load_n"],
            result["gait"]["slip_m_s"],
            min(result["gait"]["steps"]),
            max(
                0,
                int(np.ceil(0.8 * sum(result["gait"]["landings"]))) - sum(result["gait"]["steps"]),
            ),
            shifted_on_withdrawal=(
                exit_motion is not None
                and exit_motion["supported_at_start"]
                and exit_motion["start_error_m"] <= profile.placement_tolerance_m
                and exit_motion["end_error_m"] > profile.placement_tolerance_m
            ),
            stable_release=(
                result["final_window_s"] >= 5 - 1e-7
                and result["height_error_m"] <= 0.005
                and result["bottle_count"] == 6
                and result["drift_m"] <= 0.005
                and result["speed_m_s"] <= 0.02
                and result["final_robot_contact_n"] <= 0.5
            ),
        )


def revise(
    policy: PackingCandidate,
    rows: list[PackingDiagnostics],
    number: int,
) -> PackingCandidate | None:
    """Revise grip, then address body demand or systematic landing bias.

    Search directions come from development probes. Never change the tracker,
    sensing, solver, grade, calibration or task setup in response to a failure.
    """
    if not rows or all(row.passed for row in rows):
        return None
    peak = max(row.base_up_n for row in rows)
    weakest = min(row.pad_min_n for row in rows)
    edits: dict[str, Any]
    if (peak > 0.5 or weakest < 1) and policy.pinch_along_m > -0.012:
        # Move the line of support away from the torso on the source bench.
        # Rotate the tapers away from the housing without changing grip effort.
        shift = 0.006 if policy.pinch_along_m >= 0 else 0.003
        edits = dict(
            pinch_along_m=policy.pinch_along_m - shift,
            pinch_yaw_deg=max(-25, policy.pinch_yaw_deg - 3),
            pinch_roll_deg=min(28, policy.pinch_roll_deg + 2),
            # After the half turn the tote sits off centre between the wrists.
            # The first coupled probe shifted its Y endpoint by ~10 mm on
            # development loads. Use that prior once, then estimate residuals.
            landing_bias_m=(
                policy.landing_bias_m[0],
                min(0.016, policy.landing_bias_m[1] + (0.010 if shift == 0.006 else 0.0)),
            ),
        )
        why = (
            f"Upward housing force reached {peak:.3f} N and the weakest pad reached {weakest:.3f} N. "
            f"Move both pinches {shift * 1000:.0f} mm out and roll the pads onto the rim. "
            f"Target a lateral bias of {1000 * edits['landing_bias_m'][1]:.1f} mm after turning."
        )
    elif policy.support == "tracker" and any(r.outside_preview or r.limited_solves for r in rows):
        # A separate, opt-in drive criterion can still fail after a clean grip.
        # This is a fixed prior fitted on development carries. The slower,
        # tighter turn brings the load in and changes lateral tracking.
        # Compensate that coupling once, then use measured endpoint residuals.
        edits = dict(
            support="gravity",
            walk=OpposingTables(
                steps=18,
                straight_steps=3,
                lateral_m=-0.042,
                turn_first=0.604,
                step_seconds=0.524,
                smoothing_seconds=0.093,
                departure_swing_height=0.144,
                swing_height=0.133,
                double_support=0.228,
                sway=0.058,
                sway_lead=0.083,
                stance_width_m=0.172,
                hand_sway_fraction=0.178,
                lift_m=-0.014,
                arrival_rise_m=0.008,
                carry_inset_m=0.035,
                lean_back_rad=0.105,
            ),
            pinch_pitch_deg=min(49, policy.pinch_pitch_deg + 2),
            landing_bias_m=(
                policy.landing_bias_m[0],
                max(-0.016, policy.landing_bias_m[1] - 0.012),
            ),
        )
        why = (
            f"Up to {max(r.outside_preview for r in rows)} commands outside the static preview "
            f"and {max(r.limited_solves for r in rows)} force-limited body solves. "
            "Estimate support from joint feedback. Carry closer with longer double support "
            "and compensate the lateral drift of the compact posture."
        )
    else:
        errors = [row.miss_m for row in rows if row.placed or row.stable_release]
        if len(errors) < 2:
            return None
        delta = np.clip(np.median(errors, axis=0), -0.010, 0.010)
        bias = np.clip(policy.landing_bias_m - delta, -0.016, 0.016)
        if np.linalg.norm(bias - policy.landing_bias_m) < 0.001:
            return None
        edits = dict(landing_bias_m=tuple(bias))
        why = (
            f"Remove the systematic part of the miss from {len(errors)} supported placements. "
            f"Correct by {-1000 * delta[0]:.1f}, {-1000 * delta[1]:.1f} mm in the survey frame."
        )
    return PackingCandidate.model_validate(
        {**policy.model_dump(), **edits, "hypothesis": why, "name": f"Grip and placement {number}"}
    )


# Sensitivity probes in physical units. Vary one input at a time and
# compare the entire paired batch, including previously failed starts.
_APPROACH_PROBES = {
    "align": ("approach_integral_gain", 0.4),
    "over": ("bottle_pitch_deg", 2.0),
    "lower": ("bottle_pitch_deg", 2.0),
    "close": ("bottle_offset_m", 0.004),
    "lift": ("bottle_offset_m", 0.004),
    "move": ("bottle_lift_m", 0.015),
    "set": ("insertion_bias_m", 0.006),
    "release": ("insertion_bias_m", 0.006),
    "clear": ("insertion_bias_m", 0.006),
    "retract": ("insertion_bias_m", 0.006),
    "tote_align": ("drive_brake_s", 0.20),
    "tote_over": ("approach_clearance_m", 0.01),
    "tote_lower": ("pinch_pitch_deg", 2.0),
    "tote_close": ("rim_opening", 0.04),
    "tote_lift": ("pinch_height_m", 0.003),
    "hold": ("lift_m", 0.01),
}

_Measurement = PackingDiagnostics | ApproachFailure | None
_Probe = tuple[PackingCandidate, Sequence[_Measurement]]


def _incumbent(history: Sequence[_Probe]) -> _Probe:
    """Preserve each full success. A rejected start is never a zero-force grasp."""

    def passed(row: _Measurement) -> bool:
        return isinstance(row, PackingDiagnostics) and row.passed

    def rank(rows: Sequence[_Measurement]) -> tuple[float, ...]:
        measured = [r for r in rows if isinstance(r, PackingDiagnostics)]
        # For a batch with no complete carries, keep progress through each
        # operation. Compare the earliest interrupted start first. An unknown
        # stop supplies less information than any measured approach.
        stages = tuple(_APPROACH_PROBES)
        stops = sorted(
            -stages.index(row.phase) if isinstance(row, ApproachFailure) else 1
            for row in rows
            if not isinstance(row, PackingDiagnostics)
        )
        return (
            -sum(r.passed for r in measured),
            -sum(r.placed for r in measured),
            -len(measured),
            *reversed(stops),
            -sum(r.stable_release for r in measured),
            # Among incomplete starts prefer the one reaching set-down.
            # Score the worst miss in the batch, including dropped loads.
            max((max(0.0, float(np.linalg.norm(r.miss_m)) - 0.025) for r in measured), default=0.0),
            max(
                (
                    max(0.0, r.base_up_n - 0.5, r.outside_pad_n - 0.5, 1.0 - r.pad_min_n)
                    for r in measured
                ),
                default=0.0,
            ),
            max((max(0.0, r.slip_m_s - 0.025) for r in measured), default=0.0),
            sum(max(r.missed_steps, 2 - r.clear_steps) for r in measured),
            sum(r.outside_preview for r in measured),
            sum(r.limited_solves for r in measured),
            max((float(np.linalg.norm(r.miss_m)) for r in measured), default=0.0),
        )

    best, rows = history[0]
    for challenger, other in history[1:]:
        if len(other) != len(rows):
            raise ValueError("Development layouts differ between probes")
        if all(not passed(r) or passed(c) for r, c in zip(rows, other, strict=True)) and rank(
            other
        ) < rank(rows):
            best, rows = challenger, other
    return best, rows


def _settings(program: PackingCandidate) -> str:
    return program.model_dump_json(exclude={"name", "hypothesis"})


def _next_probe(history: Sequence[_Probe]) -> PackingCandidate | None:
    parent, rows = _incumbent(history)
    observed = [row for row in rows if isinstance(row, PackingDiagnostics)]
    seen = {_settings(p) for p, _ in history}
    phases = {row.phase for row in rows if isinstance(row, ApproachFailure)}
    number = len(history) + 1
    # Prefer the earliest unsolved operation. Perturb in both directions
    # relative to the incumbent, not the last (possibly worse) candidate.
    for phase, (key, step) in _APPROACH_PROBES.items():
        if phase not in phases:
            continue
        for direction in (-1, 1):
            value = getattr(parent, key)
            if key == "insertion_bias_m":
                value = (value[0], value[1] + direction * step)
            else:
                value += direction * step
            edits = {
                key: value,
                "name": f"Approach {number}",
                "hypothesis": f"Stopped at {phase}. Test {key} = {value} on all {len(rows)} starts.",
            }
            try:
                trial = PackingCandidate.model_validate({**parent.model_dump(), **edits})
            except ValidationError:
                continue
            if _settings(trial) not in seen:
                return trial
    # A supported, centered tote can move when the fingers leave the rim.
    # Preserve the route and set-down while testing jaw clearance in isolation.
    if any(r.shifted_on_withdrawal and not r.passed for r in observed):
        for delta in (0.04, -0.04, 0.08, -0.08):
            aperture = parent.release_opening + delta
            if 0 <= aperture <= 1:
                proposal = parent.model_copy(
                    update={
                        "name": f"Withdrawal {number}",
                        "release_opening": aperture,
                        "hypothesis": (
                            f"The tote moved off target during withdrawal. Test release opening {aperture:.3f} "
                            f"on all {len(rows)} starts without changing the walking or landing motion."
                        ),
                    }
                )
                if _settings(proposal) not in seen:
                    return proposal
    updated = revise(parent, observed, number)
    if updated is not None and len(observed) < len(rows):
        updated = updated.model_copy(
            update={
                "hypothesis": (
                    f"Usable carries on {len(observed)} of {len(rows)} starts. "
                    f"Retest all starts, including early stops. {updated.hypothesis}"
                )
            }
        )
    if updated is not None and _settings(updated) not in seen:
        return updated
    if not observed or all(r.passed for r in observed):
        return None

    # A rejected revision cannot be proposed again. Explore symmetric
    # changes around the retained program, using only physical measurements
    # from this development batch. Never tune a separate program per case.
    directions: list[tuple[str, float, str]] = []
    worst = max(float(np.linalg.norm(row.miss_m)) for row in observed)
    if worst > 0.025:
        # Adjust the loaded gait independently of the already acquired
        # empty-handed approach. The velocity gain affects both.
        if parent.drive_feedforward:
            directions.append(("drive_feedforward", 0.1, "Loaded route velocity"))
        directions.extend(
            [
                ("drive_gain", 0.2, f"Worst endpoint error {1000 * worst:.1f} mm"),
                ("drive_preview_s", 0.10, f"Worst endpoint error {1000 * worst:.1f} mm"),
            ]
        )
    if any(max(r.outside_pad_n, r.base_up_n) > 0.5 or r.pad_min_n < 1 for r in observed):
        directions.extend(
            [
                ("pinch_along_m", 0.005, "Move inner fingers between the bottle rows"),
                ("pinch_height_m", 0.003, "Contact outside pads or loss of pad force"),
                ("pinch_roll_deg", 2.0, "Contact outside pads or loss of pad force"),
            ]
        )
    if any(r.clear_steps < 2 or r.missed_steps or r.slip_m_s > 0.025 for r in observed):
        directions.extend(
            [
                ("drive_smoothing_s", 0.05, "Stance slip or incomplete steps"),
                ("step_seconds", 0.04, "Stance slip or incomplete steps"),
            ]
        )
    for key, step, reason in directions:
        for sign in (-1, 1):
            gait = key == "step_seconds"
            value = getattr(parent.walk if gait else parent, key) + sign * step
            if value <= 0 and key != "pinch_along_m":
                continue
            inputs = parent.model_dump()
            target = inputs["walk"] if gait else inputs
            target[key] = value
            inputs["name"] = f"Carry {number}"
            inputs["hypothesis"] = (
                f"{reason}. Test {key} = {value:.4g} on the same {len(rows)} starts."
            )
            try:
                proposal = PackingCandidate.model_validate(inputs)
            except ValidationError:
                continue
            if _settings(proposal) not in seen:
                return proposal
    return None


def propose(
    history: tuple[Development, ...],
    revision: str,
    lockfile: Path,
    *,
    anchor_runtime: Path | None = None,
) -> Proposal | None:
    candidate = baseline()
    if anchor_runtime is not None:
        candidate = candidate.model_copy(update={"variant": "anchor_1_release_v0"})
    seen = set()
    measurements = []
    batch: list[tuple[Any, Any]] | None = None
    for item in history:
        identity = [(t.evidence["plan_sha256"], t.evidence["grader_sha256"]) for t in item.trials]
        if batch is not None and batch != identity:
            raise ValueError("Development plan or grader changed between probes")
        batch = identity
        with open_packing_candidate(item.artifact, anchor_runtime=anchor_runtime) as (previous, _):
            seen.add(_settings(previous))
        rows = []
        for index, trial in enumerate(item.trials):
            if trial.index != index:
                raise ValueError("Development layouts reordered between probes")
            rows.append(PackingDiagnostics.read(trial))
        if not rows:
            return None
        measurements.append((previous, rows))
    if measurements:
        updated = _next_probe(measurements)
        if updated is None or _settings(updated) in seen:
            return None
        candidate = updated
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp) / "candidate.zip"
        pack_packing_candidate(
            candidate,
            path,
            source_revision=revision,
            lockfile=lockfile,
            anchor_runtime=anchor_runtime,
        )
        return Proposal(candidate.hypothesis, path.read_bytes())


PRACTICE = Practice(agent="dimos.evals.agents.g1_packing", propose=propose)
# A workspace is supplied via the standard private plan, never shipped with DimOS.
SUITE: tuple[EvalCase, ...] = ()
