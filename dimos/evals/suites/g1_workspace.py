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


"""Sensor-driven transfers in surveyed workspaces.

The regular suite measures performance on known and perturbed plants. Running
the module also identifies the first recording, tests its exported plant
with a new sensor seed and transfers to a reconstructed assembly bench.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from contextlib import ExitStack
from dataclasses import dataclass, replace
import hashlib
import json
from pathlib import Path
import tempfile
from typing import Any, cast

import mujoco
import numpy as np
from pydantic import TypeAdapter, ValidationError

from dimos.autoresearch.session import TrialRecord
from dimos.control.calibration.contact import LoadDynamics
from dimos.evals.agents.g1_kitchen import KitchenSubject
from dimos.evals.autoresearch import Development, Practice, Proposal
from dimos.evals.cli import run_provenance
from dimos.evals.environments.g1_kitchen import (
    POLICY,
    KitchenConfig,
    KitchenEnvironment,
    SetupError,
    grade_kitchen,
)
from dimos.evals.environments.lib.g1_plant import FeedbackNoise
from dimos.evals.environments.lib.g1_transfer import (
    BoardCapture,
    TransferEvidence,
    WorkspaceEvidence,
    identify_transfer,
    identify_workspace,
)
from dimos.evals.environments.lib.scene_rgbd import CameraInstallation, SceneRGBD
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, EvalResult, Outcome
from dimos.manipulation.grasping.tote import TableFixture
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.fiducial.rgbd import MarkerSurvey
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.tote_actions import SURVEYED_TOTE
from dimos.robot.unitree.g1.tote_artifact import load_tote_candidate, pack_tote_candidate
from dimos.robot.unitree.g1.tote_program import ToteCandidate
from dimos.robot.unitree.g1.tote_walk import ToteWalk
from dimos.sim2.geometry.mujoco import build_scene
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.simulation.scenes.kitchen_living.room import KitchenLivingConfig
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

DATA = Path(__file__).with_name("g1_workspace_data")
MEASUREMENTS = TransferEvidence.model_validate_json((DATA / "measurements.json").read_bytes())
SECOND_MEASUREMENTS = WorkspaceEvidence.model_validate_json(
    (DATA / "second_survey.json").read_bytes()
)
FIRST = TableFixture.model_validate_json(REHEARSAL.read_bytes())
SECOND = TableFixture.model_validate_json((DATA / "second_site.json").read_bytes())
FIRST_ERROR = SetupError(
    source_height_m=0.008,
    destination_height_m=-0.009,
    destination_xy_m=(0.004, -0.003),
    load_xy_m=(0.006, -0.005),
    load_yaw_rad=-0.013,
)
SECOND_ERROR = SetupError(
    source_height_m=-0.006,
    destination_height_m=0.007,
    destination_xy_m=(-0.004, 0.003),
    load_xy_m=(-0.004, 0.008),
    load_yaw_rad=0.009,
)
CAMERA = OpticalNoise(
    seed=961, jitter_px=0.11, depth_sigma_m=0.0014, depth_bias_m=0.005, missing_fraction=0.065
)
BODY = FeedbackNoise(
    seed=2532,
    position_rad=0.00022,
    velocity_rad_s=0.004,
    orientation_rad=0.00035,
    gyro_rad_s=0.002,
    gyro_bias_rad_s=(0.0008, -0.0002, 0.0006),
    effort_nm=0.12,
)


def case(name: str, config: KitchenConfig) -> EvalCase:
    if (
        config.scenario not in ("delivery", "repick")
        or config.calibration is None
        or config.dynamics is None
        or not config.optics
    ):
        raise ValueError("Provide a complete calibrated delivery profile")
    return EvalCase(
        id=f"g1_workspace_{name}",
        inputs="Pick the observed tote, carry it to the surveyed destination, release and withdraw."
        + (" Find it and pick it up again." if config.scenario == "repick" else ""),
        environment=KitchenEnvironment(**config.model_dump()),
        grade=grade_kitchen,
        tags=frozenset({"g1", "workspace", POLICY, name}),
        timeout_s=450,
    )


def experiment(
    measurements: TransferEvidence = MEASUREMENTS,
    second_site: WorkspaceEvidence = SECOND_MEASUREMENTS,
) -> list[EvalCase]:
    """The measured calibration never gets the injected mass, grip material or delay."""
    bench = identify_workspace(measurements)
    second = identify_workspace(second_site)
    if issues := bench.issues() + second.issues():
        raise ValueError(", ".join(issues))
    first = KitchenConfig(
        scenario="delivery",
        layout=FIRST,
        calibration=bench.rig,
        dynamics=LoadDynamics(mass_kg=0.92, sliding_coefficient=0.90),
        delay_steps=2,
        hand_delay_steps=2,
        optics=CAMERA,
        feedback_noise=BODY,
        record_actuators=True,
        setup_error=FIRST_ERROR,
    )
    # Independent survey, different worktops and different semantic roles.
    shifted = first.model_copy(
        update={
            "layout": SECOND,
            "calibration": second.rig,
            "setup_error": SECOND_ERROR,
            "record_actuators": False,
        }
    )
    stress = first.model_copy(
        update={
            "delay_steps": 1,
            "dynamics": LoadDynamics(mass_kg=0.90, sliding_coefficient=0.87),
            "optics": OpticalNoise(
                seed=423,
                jitter_px=0.13,
                depth_sigma_m=0.0017,
                depth_bias_m=0.0055,
                missing_fraction=0.09,
            ),
            "feedback_noise": BODY.model_copy(update={"seed": 3264}),
            "record_actuators": False,
            "setup_error": None,
        }
    )
    combined = stress.model_copy(update={"layout": SECOND, "calibration": second.rig})
    return [
        case("calibration", first),
        case("second_site", shifted),
        case("stress", stress),
        case("second_site_stress", combined),
    ]


def survey_board(bench: WorkspaceEvidence) -> BoardCapture:
    """Keep only the surveyed marker positions and independent bench readings."""
    marks = MarkerSurvey(
        tag_size_m=0.135,
        fit={i: p.world_m for i, p in enumerate(bench.calibration_points)},
        check={i: p.world_m for i, p in enumerate(bench.check_points, start=5)},
    )
    return BoardCapture(
        markers=marks, rig=bench.rig, bench=bench.bench, bench_check=bench.bench_check
    )


def record_survey(
    output: Path,
    site: Path,
    board: BoardCapture,
    seed: int,
    *,
    view: CameraInstallation = CameraInstallation(),
    plant: Path | None = None,
) -> WorkspaceEvidence:
    """Reacquire the six fixed landmarks from pixels in the empty workcell.

    The importable suite uses saved camera measurements. A full experiment
    creates the same three recorded streams as hardware and measures them
    again. Only the surveyed world coordinates and bench readings are inputs.
    """
    if TableFixture.model_validate_json(site.read_bytes()).survey_sha256 != board.rig.survey_sha256:
        raise ValueError("Board belongs to another workspace")
    output.mkdir()
    room = KitchenLivingConfig(main_spawn="tote_approach", table_fixture=plant or site)
    marks = board.markers
    (output / "board.json").write_text(board.model_dump_json(indent=2) + "\n")
    pxr = load_pxr()
    layer = layer_from(pxr, room.usd.usd, "survey", room.usd.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    stage.GetPrimAtPath("/apartment/tote_sand").SetActive(False)
    for key, point in (marks.fit | marks.check).items():
        PrintedTag(marker_id=key, offset_m=point, size_m=marks.tag_size_m).attach(
            stage.GetDefaultPrim()
        )
    scene = UsdModel.from_layer(layer.ExportToString(), source_path=room.usd.source_path)
    model = build_scene(scene, kinematic=True).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    path = output / "recording.db"
    with ExitStack() as stack, SqliteStore(path=path) as store:
        camera = SceneRGBD(
            stack, model, CAMERA.model_copy(update={"seed": seed}), view.intrinsics, view.mount
        )
        info = store.stream("workspace_camera_info", CameraInfo)
        info.append(camera.info, ts=1.0)
        rgb = store.stream("workspace_color", Image, codec="lz4+lcm")
        depth = store.stream("workspace_depth", Image, codec="lz4+lcm")
        for i in range(24):
            ts = 1 + i / 30
            color, z = camera.capture(data, ts)
            rgb.append(color, ts=ts)
            depth.append(z, ts=ts)
    with SqliteStore(path=path, read_only=True) as db:
        evidence = board.measure(db)
    (output / "measurements.json").write_text(evidence.model_dump_json(indent=2) + "\n")
    (output / "rig.json").write_text(identify_workspace(evidence).model_dump_json(indent=2) + "\n")
    return evidence


def assembly_trial(output: Path, fitted: KitchenConfig) -> KitchenConfig:
    """Keep the original simulator plant separate from the photogrammetric review.

    The weighed tray, motor delays and jaws are unchanged. Only the six world
    points, camera, survey and noise are specific to this installation.
    """
    site = DATA / "assembly.json"
    plant = DATA / "assembly_plant.json"
    view = CameraInstallation.model_validate_json((DATA / "assembly_camera.json").read_bytes())
    layout = TableFixture.model_validate_json(site.read_bytes())
    board = BoardCapture(
        markers=MarkerSurvey.model_validate_json((DATA / "assembly_board.json").read_bytes()),
        rig=MEASUREMENTS.rig.model_copy(update={"survey_sha256": layout.survey_sha256}),
        bench=MEASUREMENTS.bench,
        bench_check=MEASUREMENTS.bench_check,
    )
    measured = record_survey(output, site, board, 589, view=view, plant=plant)
    fit = identify_workspace(measured)
    if issues := fit.issues():
        raise ValueError(", ".join(issues))
    config = KitchenConfig(
        scenario="delivery",
        layout=layout,
        plant_layout=TableFixture.model_validate_json(plant.read_bytes()),
        calibration=fit.rig,
        camera_installation=view,
        camera_hz=30,
        camera_delay_ticks=1,
        setup_error=SetupError(
            source_height_m=0, destination_height_m=0, load_xy_m=(-0.002, 0.005), load_yaw_rad=0.01
        ),
        dynamics=fitted.dynamics,
        delay_steps=fitted.delay_steps,
        hand_delay_steps=fitted.hand_delay,
        optics=CAMERA.model_copy(update={"seed": 830056}),
        feedback_noise=BODY.model_copy(update={"seed": 58493}),
    )
    (output / "delivery.json").write_text(
        config.model_dump_json(indent=2, exclude={"output_root"}) + "\n"
    )
    return config


def validation_profiles(sites: Sequence[KitchenConfig], seed: int) -> list[KitchenConfig]:
    """Draw independent sensor seeds, then balance three delays across each workplace.

    These perturbations describe the small empty test load and benches only.
    Keep the survey, physical installation and separate hand timing unchanged.
    """
    rng = np.random.default_rng(seed)

    def offset(limit_m: float) -> tuple[float, float]:
        x, y = rng.uniform(-limit_m, limit_m, size=2)
        return float(x), float(y)

    profiles = []
    for batch in range(4):
        for index, site in enumerate(sites):
            if site.optics is None or site.feedback_noise is None:
                raise ValueError("Validation needs both camera and body sensor profiles")
            optics = site.optics.model_copy(update={"seed": int(rng.integers(10_000_000))})
            body = site.feedback_noise.model_copy(update={"seed": int(rng.integers(10_000_000))})
            dynamics, delay, setup = site.dynamics, site.delay_steps, site.setup_error
            if batch:
                dynamics = LoadDynamics(
                    mass_kg=round(float(rng.uniform(0.897, 0.942)), 4),
                    sliding_coefficient=round(float(rng.uniform(0.870, 0.916)), 4),
                )
                setup = SetupError(
                    source_height_m=float(rng.uniform(-0.009, 0.009)),
                    destination_height_m=float(rng.uniform(-0.009, 0.009)),
                    destination_xy_m=offset(0.005),
                    load_xy_m=offset(0.008),
                    load_yaw_rad=float(rng.uniform(-0.02, 0.02)),
                )
                optics = optics.model_copy(
                    update={
                        "missing_fraction": float(rng.uniform(0.0625, 0.115)),
                        "jitter_px": float(rng.uniform(0.075, 0.16)),
                    }
                )
                delay = (index + batch - 1) % 3 + 1
            profiles.append(
                KitchenConfig.model_validate(
                    {
                        **site.model_dump(),
                        "record_actuators": False,
                        "hand_delay_steps": site.hand_delay,
                        "feedback_noise": body,
                        "dynamics": dynamics,
                        "delay_steps": delay,
                        "setup_error": setup,
                        "optics": optics,
                    }
                )
            )
    return profiles


def load_cases(data: bytes) -> list[EvalCase]:
    """Read a frozen set of calibrated profiles. Only the suite sees the plant."""
    profiles = TypeAdapter(dict[str, list[KitchenConfig]]).validate_json(data)
    if set(profiles) != {"dev", "heldout"} or not all(profiles.values()):
        raise ValueError("Declare development and heldout profiles")
    seen = set()
    cases = []
    for split, entries in profiles.items():
        for index, profile in enumerate(entries):
            if profile.setup_error is None and not profile.plant_layout:
                raise ValueError(
                    "Separate survey from plant with a measured layout or explicit setup error"
                )
            # Relocating a recording is not a fresh case. Also ignore the
            # optional motor log switch when checking the split.
            identity = profile.model_dump_json(exclude={"output_root", "record_actuators"})
            key = hashlib.sha256(identity.encode()).hexdigest()
            if key in seen:
                raise ValueError("Repeated physical case in trial plan")
            seen.add(key)
            profile = profile.model_copy(
                update={"output_root": KitchenConfig.model_fields["output_root"].default}
            )
            test = case(f"{split}_{index}_{key[:12]}", profile)
            cases.append(replace(test, tags=test.tags | {split}))
    return cases


def search_cases() -> list[EvalCase]:
    """Keep all previously published cases on the development side.

    Reserve one new perturbation per site. These are paired engineering
    checks, not a statistical claim or a previously unseen workplace.
    """
    development = experiment()
    sites = []
    for test in development[:2]:
        assert isinstance(test.environment, KitchenEnvironment)
        sites.append(test.environment.config)
    reserve = validation_profiles(sites, seed=151220263)[len(sites) : 2 * len(sites)]
    cases = [replace(test, tags=test.tags | {"dev"}) for test in development]
    for i, profile in enumerate(reserve):
        test = case(f"reserve_{i}", profile)
        cases.append(replace(test, tags=test.tags | {"heldout"}))
    return cases


@dataclass(frozen=True)
class TransferFeedback:
    """One closed trial. These diagnostics never enter a controller observation."""

    passed: bool
    weak_contact: bool
    impact: bool
    supported: bool
    miss: tuple[float, float]

    @classmethod
    def read(cls, trial: TrialRecord) -> TransferFeedback | None:
        files = trial.evidence["artifacts"]
        assert isinstance(files, dict)

        def read_file(key: str) -> dict[str, Any]:
            item = files[key]
            assert isinstance(item, dict) and isinstance(item["path"], str)
            return cast("dict[str, Any]", json.loads(Path(item["path"]).read_bytes()))

        metrics = read_file("metrics")
        profile = KitchenConfig.model_validate(read_file("manifest")["config"])
        layout = profile.scene
        if (
            not layout
            or not layout.delivery
            or profile.scenario != "delivery"
            or metrics.get("perception", {}).get("issues")
            or metrics.get("min_pelvis_m", 0) < 0.68
            or metrics.get("unsupported_s", 1) > 0
            or metrics.get("peak_fixture_force_n", 1) > 0.5
            or not metrics.get("carry_contacts", {}).get("solver_samples")
        ):
            return None
        obj = metrics["objects"][profile.tote_id]
        x, y = obj["object_position"][:2]
        gx, gy = layout.delivery.landing_xy_m
        return cls(
            bool(trial.score),
            bool(metrics["carry_contacts"]["below_one_n"]),
            metrics["peak_foot_force_n"] > 850,
            obj["support_force"] > 0.5,
            (x - gx, y - gy),
        )


def revise_walk(
    history: Sequence[tuple[ToteWalk, Sequence[TransferFeedback]]],
) -> tuple[ToteWalk, str] | None:
    """Bounded pattern search. Protect completed tasks and fix the earliest weak phase."""

    def rank(item: tuple[ToteWalk, Sequence[TransferFeedback]]) -> tuple[int, int, float]:
        rows = item[1]
        return (
            sum(not r.passed for r in rows),
            sum(r.weak_contact or r.impact for r in rows),
            max(float(np.linalg.norm(r.miss)) for r in rows),
        )

    # Retain successes earned during the study as well as baseline passes.
    # A smaller miss elsewhere cannot justify losing a solved layout.
    incumbent = history[0]
    for trial in history[1:]:
        preserves = all(
            not old.passed or new.passed for old, new in zip(incumbent[1], trial[1], strict=True)
        )
        if preserves and rank(trial) < rank(incumbent):
            incumbent = trial
    walk, rows = incumbent
    failed = [r for r in rows if not r.passed]
    if not failed:
        return None
    changes: list[tuple[str, dict[str, Any]]] = []
    if any(r.weak_contact or r.impact for r in failed):
        # Poll one pair of neighbours per axis. Once both timing probes
        # leave a contact failure, test load coupling before widening the
        # timing range. A smaller final miss alone does not resolve a slip.
        timing = (
            "step_seconds",
            0.02,
            "Shift the timing of loaded steps to reduce foot impacts and pad unloading.",
        )
        coupling = (
            "hand_sway_fraction",
            0.05,
            "Change how much lateral torso sway reaches the load during each step.",
        )
        axes = [timing]
        if any(r.weak_contact for r in failed):
            axes.append(coupling)

        # Count distinct values tried across the whole history, including
        # rejected programs. Moving the incumbent must not reset the poll.
        def pairs_tested(axis: tuple[str, float, str]) -> int:
            distinct = {getattr(w, axis[0]) for w, _ in history}
            return (len(distinct) - 1) // 2

        axes.sort(key=pairs_tested)
        for scale in (1, 2):
            for field, increment, reason in axes:
                for sign in (1, -1):
                    value = getattr(walk, field) + sign * scale * increment
                    changes.append((reason, {field: round(value, 3)}))
    settled = [r for r in failed if r.supported]
    if settled:
        # Only contact while lowering identifies descent drift. A missed hover
        # is poor evidence for changing the landing model.
        bias = np.mean([r.miss for r in settled], axis=0)
        drift = np.asarray(walk.descent_drift_per_m or (0.0, 0.0))
        for gain in (0.5, 0.25):
            offset = drift + gain * bias / walk.hover_clearance
            offset = offset / max(1.0, float(np.linalg.norm(offset)) / 0.98)
            changes.append(
                (
                    "Cancel measured horizontal drift at support, scaled by the descent height.",
                    dict(descent_drift_per_m=tuple(offset)),
                )
            )
    for step in (0.01, -0.01, 0.02, -0.02):
        changes.append(
            (
                "Shift the final stance to leave both wrists room to correct the hover.",
                dict(landing_reach_m=round(walk.landing_reach_m + step, 3)),
            )
        )
    for why, patch in changes:
        try:
            new = ToteWalk.model_validate({**walk.model_dump(), **patch})
        except ValidationError:
            continue
        if all(new != prior for prior, _ in history):
            return new, f"{why} {patch}"
    return None


def propose(history: tuple[Development, ...], revision: str, lockfile: Path) -> Proposal | None:
    source = ToteCandidate.model_validate_json(SURVEYED_TOTE.read_bytes())
    hypothesis = "Measure the installed surveyed transfer before changing it."
    if history:
        feedback: list[tuple[ToteWalk, list[TransferFeedback]]] = []
        for program in history:
            walk = load_tote_candidate(program.artifact).walk
            if not walk:
                return None
            rows = []
            for trial in program.trials:
                row = TransferFeedback.read(trial)
                if row is None:
                    return None
                rows.append(row)
            feedback.append((walk, rows))
        revision_data = revise_walk(feedback)
        if revision_data is None:
            return None
        walk, hypothesis = revision_data
        source = source.model_copy(update={"walk": walk, "hypothesis": hypothesis})
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp) / "program.json"
        path.write_text(source.model_dump_json())
        bundle = path.with_suffix(".zip")
        pack_tote_candidate(path, bundle, source_revision=revision, lockfile=lockfile)
        return Proposal(hypothesis, bundle.read_bytes())


PRACTICE = Practice(
    agent="dimos.evals.agents.g1_kitchen",
    propose=propose,
    artifact_field="tote_action_bundle",
    overrides=("locomotion=sonic",),
)


SUITE = search_cases()


def run(
    output: Path,
    delivery: Path | None = None,
    *,
    validation_seed: int | None = None,
    tote_action_bundle: Path | None = None,
) -> list[EvalResult]:
    """Keep calibration and evaluation recordings distinct, including on failure."""
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    runner = EvalRunner(out_dir=output, strict=True)
    subject = KitchenSubject(
        locomotion="sonic",
        tote_action_bundle=tote_action_bundle.resolve() if tote_action_bundle else None,
    )
    provenance = run_provenance(
        {"kind": "suite_module", "value": "dimos.evals.suites.g1_workspace"},
        KitchenSubject.__module__,
        subject.config.model_dump(
            mode="json", include={"locomotion", "tote_action_bundle"}, exclude_none=True
        ),
    )
    artifacts: dict[str, dict[str, str]] = {}

    def staged(test: EvalCase) -> EvalCase:
        def grade(outcome: Outcome) -> float:
            artifacts[test.id] = {key: str(path) for key, path in outcome.artifacts.items()}
            (output / "index.json").write_text(json.dumps(artifacts, indent=2) + "\n")
            return grade_kitchen(outcome)

        assert isinstance(test.environment, KitchenEnvironment)
        values = test.environment.config.model_dump()
        values["output_root"] = output / "artifacts"
        return replace(test, environment=KitchenEnvironment(**values), grade=grade)

    if delivery is not None:
        profile = KitchenConfig.model_validate_json(delivery.read_bytes())
        return runner.run([staged(case("replay", profile))], subject, provenance=provenance)
    first = record_survey(output / "survey", REHEARSAL, survey_board(MEASUREMENTS), 219)
    second = record_survey(
        output / "second_survey", DATA / "second_site.json", survey_board(SECOND_MEASUREMENTS), 231
    )
    measured = TransferEvidence.model_validate({**MEASUREMENTS.model_dump(), **first.model_dump()})
    (output / "measurements.json").write_text(measured.model_dump_json(indent=2) + "\n")
    initial, shifted, *checks = experiment(measured, second)
    results = runner.run([staged(initial)], subject, provenance=provenance)
    if results[0].error or initial.id not in artifacts:
        raise RuntimeError(f"Calibration recording unavailable: {results[0].error}")
    with SqliteStore(path=Path(artifacts[initial.id]["recording"]), read_only=True) as db:
        fit = identify_transfer(db, measured)
    replay = fit.delivery(FIRST, CAMERA.model_copy(update={"seed": 127})).model_copy(
        update={"feedback_noise": BODY, "setup_error": FIRST_ERROR}
    )
    fit.export(output / "identified", replay)
    frozen = KitchenConfig.model_validate_json((output / "identified/delivery.json").read_bytes())
    checks = [case("identified", frozen), shifted, *checks]
    assembly = assembly_trial(output / "assembly", frozen)
    checks.append(case("assembly", assembly))
    if validation_seed is not None:
        # Freeze the entire batch before evaluating any of its members.
        assert isinstance(initial.environment, KitchenEnvironment)
        assert isinstance(shifted.environment, KitchenEnvironment)
        sites = [initial.environment.config, shifted.environment.config, assembly]
        destination = output / f"validation-{validation_seed}"
        destination.mkdir()
        for i, profile in enumerate(validation_profiles(sites, validation_seed), 1):
            path = destination / f"{i:02}.json"
            path.write_text(profile.model_dump_json(indent=2, exclude={"output_root"}) + "\n")
            checks.append(
                case(f"validation_{i:02}", KitchenConfig.model_validate_json(path.read_bytes()))
            )
    return results + runner.run([staged(check) for check in checks], subject, provenance=provenance)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--tote-action-bundle",
        type=Path,
        help="Select one packaged tote candidate (.zip) for all cases through the G1 coordinator.",
    )
    options = parser.add_mutually_exclusive_group()
    options.add_argument(
        "--validation-seed",
        type=int,
        help="Freeze and run twelve extra validation trials across the three reconstructed sites.",
    )
    options.add_argument(
        "--delivery",
        type=Path,
        help="Replay one exported delivery.json instead of fitting the synthetic suite",
    )
    args = parser.parse_args()
    scores = run(
        args.output,
        args.delivery,
        validation_seed=args.validation_seed,
        tote_action_bundle=args.tote_action_bundle,
    )
    for result in scores:
        print(result.case_id, "pass" if result.passed else "fail", result.error)
    raise SystemExit(0 if all(r.passed for r in scores) else 1)
