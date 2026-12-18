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


"""Physical three-dimensional packing trials on a reviewed Sim2 scene, isolated from hardware."""

from collections.abc import Iterator, Sequence
from dataclasses import dataclass, replace
from importlib.metadata import version
from itertools import combinations, pairwise
import json
import math
from pathlib import Path
import tempfile
from typing import Any, Literal

import mujoco
import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.autoresearch.artifact import digest
from dimos.constants import STATE_DIR
from dimos.control.calibration.dynamics import DynamicsCalibration
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.lib.g1_plant import (
    DEX1_PADS,
    FeedbackNoise,
    SurveyedPlant,
    surveyed_plant,
    velocity_command_bounds,
)
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot
from dimos.evals.environments.lib.packing_score import (
    PackingAudit,
    PackingBodies,
    finger_actuators,
    replay,
    verify_drives,
)
from dimos.evals.types import Outcome, RunningEnvironment, recording
from dimos.memory.store.sqlite import SqliteStore
from dimos.perception.localize.pump_bottles import XY, PumpInventory
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES, KEYPOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingSite
from dimos.sim2.scene import SimSceneConfig
from dimos.simulation.scenes.surveyed_room import reviewed_usd


class MountError(BaseModel):
    """Fixed error in the reported extrinsics, expressed in the parent link frame."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    translation_m: tuple[float, float, float] = (0, 0, 0)
    rotation_vector_rad: tuple[float, float, float] = (0, 0, 0)

    @model_validator(mode="after")
    def check_range(self) -> Self:
        if (
            np.linalg.norm(self.translation_m) > 0.030
            or np.linalg.norm(self.rotation_vector_rad) > 0.05
        ):
            raise ValueError("Mount perturbation exceeds calibration test range")
        return self

    def apply(self, actual: np.ndarray[Any, Any]) -> np.ndarray[Any, Any]:
        reported = actual.copy()
        reported[:3, 3] += self.translation_m
        reported[:3, :3] = (
            Rotation.from_rotvec(self.rotation_vector_rad).as_matrix() @ actual[:3, :3]
        )
        return reported


class PackingConfig(EnvironmentConfig):
    """Fixed evaluator-side reset, uncertainties and explicit integration profile."""

    output_root: Path = STATE_DIR / "evals" / "packing"
    agent_artifacts: tuple[str, ...] = ("manifest", "metrics", "model", "initial", "recording")
    plant: Literal["standard", "model15"] = "standard"
    calibration: dict[str, DynamicsCalibration] = Field(
        default_factory=dict, exclude_if=lambda v: not v
    )
    site: PackingSite
    bodies: PackingBodies
    scene: Path
    survey: Path
    seed: int = Field(ge=0)
    # Offsets are along the surveyed axes. Only these seven free bodies and
    # the robot base are staged, exactly once before the settling interval.
    tote_xy_m: XY
    loose_xy_m: XY
    # Override selected tote slots with absolute worktop positions. Keep
    # body order and the matching packed_yaw_rad entry for each bottle.
    additional_loose_xy_m: dict[str, XY] = Field(default_factory=dict)
    packed_offsets_m: tuple[XY, ...] = Field(min_length=5, max_length=5)
    packed_yaw_rad: tuple[float, ...] = Field(default=(0.0,) * 5, min_length=5, max_length=5)
    robot_error_m: XY = (0, 0)
    tote_yaw_error_rad: float = Field(default=0, ge=-0.08, le=0.08)
    bottle_yaw_rad: float = Field(default=0, ge=-0.12, le=0.12)
    start_yaw_error_rad: float = Field(default=0, ge=-0.05, le=0.05)
    bottle_mass_scale: float = Field(default=1, ge=0.65, le=1.5)
    tote_mass_scale: float = Field(default=1, ge=0.65, le=1.5)
    # Reduced available force at the slide is independent of surface friction.
    left_finger_force_scale: float = Field(default=1, gt=0, le=1)
    right_finger_force_scale: float = Field(default=1, gt=0, le=1)
    pad_friction_scale: float = Field(default=1, ge=0.6, le=1.4)
    # Change interface friction without replacing material pairs or
    # homogenizing the individual authored coefficients of a surveyed tote.
    handling_friction_scale: float = Field(default=1, gt=0)
    profile: Literal["station", "as_imported"] = "station"
    # Always report the separate drive checks. Opt into the stricter score per plan.
    require_drive_margin: bool = False
    # Placement precision can tighten the standard 25 mm physical delivery.
    # This is fixed by the plan, never by the program being evaluated.
    placement_tolerance_m: float = Field(default=0.025, gt=0, le=0.025)
    delay_steps: int = Field(default=0, ge=0, le=5)
    # Separate delivery clocks. Values are 20 ms control periods after acquisition.
    pose_delay_ticks: int = Field(default=0, ge=0, le=10)
    image_delay_ticks: int = Field(default=0, ge=0, le=30)
    jaw_delay_ticks: int = Field(default=0, ge=0, le=10)
    heading: Literal["floor_mark", "registered"] = "floor_mark"
    proprioception: FeedbackNoise | None = None
    # Re-measure both working surfaces from the first two registered lidar windows.
    register_heights: bool = False
    # Survey supplied to the controller minus the actual as-built surface.
    source_height_error_m: float = Field(default=0, ge=-0.02, le=0.02)
    destination_height_error_m: float = Field(default=0, ge=-0.02, le=0.02)
    head_mount_error: MountError | None = None
    lidar_mount_error: MountError | None = None
    depth_sigma_m: float = Field(default=0, ge=0, le=0.006)
    lost_depth: float = Field(default=0, ge=0, le=0.30)
    depth_bias_m: float = Field(default=0, ge=-0.01, le=0.01)
    record_scans: bool = False
    record_cameras: bool = False
    # For interruption trials only. None of these disturbances can receive credit.
    interrupt: Literal["cancel", "cancel_carry", "depth", "lidar", "jaw", "stop"] | None = None

    @property
    def observed_site(self) -> PackingSite:
        """Controller's surveyed heights. Physics, reset and contact grading use the actual site."""
        if not (self.source_height_error_m or self.destination_height_error_m):
            return self.site
        start, end = self.site.source, self.site.destination
        return PackingSite.model_validate(
            {
                **self.site.model_dump(),
                "source": replace(start, height=start.height + self.source_height_error_m),
                "destination": replace(end, height=end.height + self.destination_height_error_m),
            }
        )

    def qualification_issues(self, measurements: dict[str, Any]) -> list[str]:
        """Keep a settled delivery distinct from a pass under this plan's requirements."""
        issues = list[str](measurements["issues"])
        if measurements.get("delivered") and not (
            measurements["placement_error_m"] <= self.placement_tolerance_m
        ):
            issues.append("Placement outside the requested tolerance")
        if self.require_drive_margin and not measurements.get("body_drive", {}).get("passed"):
            issues.append("Body drive margin not confirmed")
        return issues

    @model_validator(mode="after")
    def check_reset(self) -> Self:
        _ = self.observed_site  # Validate the biased survey before starting the trial.
        length, width, height = self.site.tote_m
        if self.additional_loose_xy_m.keys() - set(self.bodies.packed):
            raise ValueError("Additional loose bottles must name packed bodies")
        loose = (self.loose_xy_m, *self.additional_loose_xy_m.values())
        if (
            not self.site.source.fits(
                (*self.tote_xy_m, self.site.source.height),
                self.site.tote_m,
                np.pi / 2 + self.tote_yaw_error_rad,
            )
            or any(
                not self.site.source.contains((*xy, self.site.source.height), margin=0.042)
                or math.dist(xy, self.tote_xy_m) < length / 2 + 0.035
                for xy in loose
            )
            or any(math.dist(a, b) < 0.052 for a, b in combinations(loose, 2))
            or np.linalg.norm(self.robot_error_m) > 0.05
            or not np.isfinite([self.tote_xy_m, *loose, self.robot_error_m]).all()
        ):
            raise ValueError("Check worktop, free bottle separation and start mark")
        centers = np.array(self.packed_offsets_m)
        distances = np.linalg.norm(centers[:, None] - centers[None, :], axis=2)
        if (
            not np.isfinite(centers).all()
            or np.any(np.abs(centers) >= np.array([width, length]) / 2 - 0.031)
            or (distances + np.eye(len(centers))).min() < 0.052
        ):
            raise ValueError("Place five distinct upright bottles inside the tote at reset")
        return self


def _scale_pad_friction(model: mujoco.MjModel, bodies: PackingBodies, scale: float) -> None:
    """Scale solved pad/load friction for a station with a common contact material.

    With equal priority MuJoCo takes the larger sliding coefficient. Lowering
    a finger alone can silently leave every pickup and carry contact unchanged.
    Use the pad material only when doing so preserves dimensions, compliance,
    torsion and rolling friction. Reject custom pair overrides explicitly.
    """
    if scale == 1:
        return
    colliders = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
    pads = colliders & np.isin(model.geom_bodyid, [model.body(n).id for n in DEX1_PADS])
    loads = colliders & np.isin(model.geom_bodyid, [model.body(n).id for n in bodies.loads])
    if (
        len(np.unique(model.geom_bodyid[pads])) != len(DEX1_PADS)
        or len(np.unique(model.geom_bodyid[loads])) != len(bodies.loads)
        or pads[model.pair_geom1].any()
        or pads[model.pair_geom2].any()
    ):
        raise ValueError("Check finger and load colliders and explicit pad contact pairs")
    first = np.flatnonzero(pads)[0]
    # Changing a contact priority can also change the solver settings. This
    # perturbation is only defined on the uniform station profile.
    if (
        model.geom_condim[first] < 3
        or model.geom_friction[first, 0] <= 0
        or not np.all(model.geom_friction[pads | loads, 0] == model.geom_friction[first, 0])
        or any(
            not np.all(values[colliders] == values[first])
            for values in (
                model.geom_condim,
                model.geom_friction[:, 1:],
                model.geom_solref,
                model.geom_solimp,
            )
        )
    ):
        raise ValueError("Pad friction scaling requires a shared contact profile")
    model.geom_priority[pads] = int(model.geom_priority[colliders].max()) + 1
    model.geom_friction[pads, 0] *= scale


def _bottle_poses(
    config: PackingConfig, floor_above_tote_base: float
) -> Iterator[tuple[str, XY, float, float]]:
    """Initial free poses in survey coordinates. Every bottle settles under gravity."""
    # Start 1 mm above the bench. For the tote this includes its own
    # 0.6 mm clearance and 0.4 mm between bottle bases and inner floor.
    bench = config.site.source.height + 0.001
    yield config.bodies.loose, config.loose_xy_m, bench, config.bottle_yaw_rad
    for name, offset, yaw in zip(
        config.bodies.packed, config.packed_offsets_m, config.packed_yaw_rad, strict=True
    ):
        if name in config.additional_loose_xy_m:
            yield name, config.additional_loose_xy_m[name], bench, yaw
        else:
            xy = config.tote_xy_m[0] + offset[0], config.tote_xy_m[1] + offset[1]
            yield name, xy, bench + floor_above_tote_base, yaw


def _stage(plant: SurveyedPlant, config: PackingConfig) -> None:
    backend = plant.backend
    backend.reset()
    model, data = backend.model, backend.data
    if config.profile == "station":
        # Explicitly match the DimOS manipulation station's implicit profile.
        # The as-imported control preserves the original scene's integrator.
        model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC  # type: ignore[attr-defined]
        model.opt.impratio = 5
        model.opt.iterations = 80
    if abs(model.opt.timestep - 0.002) > 1e-10:
        raise ValueError("This benchmark requires 500 Hz physics and 50 Hz control")

    def place(body: str, xy: XY, z: float, yaw: float) -> None:
        index = model.body(body).id
        j = int(model.body_jntadr[index])
        if j < 0 or model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"{body} is not an independent free body")
        address = model.jnt_qposadr[j]
        quaternion = Rotation.from_euler("z", yaw).as_quat(scalar_first=True)
        data.qpos[address : address + 7] = [*xy, z, *quaternion]

    # The two original joint couplings make the opposed Dex1 fingers travel
    # together. No equality can attach a prop, support a wrist or bind a root.
    couplings = {
        (
            model.joint(f"main/{side}_hand/finger_2_joint").id,
            model.joint(f"main/{side}_hand/finger_1_joint").id,
        )
        for side in ("left", "right")
    }
    if (
        model.neq != 2
        or model.nmocap
        or any(kind != mujoco.mjtEq.mjEQ_JOINT for kind in model.eq_type)  # type: ignore[attr-defined]
        or set(zip(model.eq_obj1id, model.eq_obj2id, strict=True)) != couplings
    ):
        raise ValueError("Only the native paired Dex1 finger couplings are allowed")
    names = config.bodies
    if (config.tote_mass_scale, config.bottle_mass_scale) != (1, 1):
        for name in names.loads:
            i = model.body(name).id
            factor = config.tote_mass_scale if name == names.tote else config.bottle_mass_scale
            model.body_mass[i] *= factor
            model.body_inertia[i] *= factor
        mujoco.mj_setConst(model, data)  # type: ignore[attr-defined]
    for side, factor in (
        ("left", config.left_finger_force_scale),
        ("right", config.right_finger_force_scale),
    ):
        model.actuator_forcerange[finger_actuators(model, side)] *= factor
    _scale_pad_friction(model, names, config.pad_friction_scale)
    if config.handling_friction_scale != 1:
        surfaces = [model.body(n).id for n in (*DEX1_PADS, *names.loads)]
        model.geom_friction[np.isin(model.geom_bodyid, surfaces), 0] *= (
            config.handling_friction_scale
        )
    top = config.site.source.height
    place(
        "main/pelvis",
        tuple(np.add(config.site.mark_xy_m, config.robot_error_m)),
        0.793,
        np.pi + config.start_yaw_error_rad,
    )
    place(names.tote, config.tote_xy_m, top + 0.0006, np.pi / 2 + config.tote_yaw_error_rad)
    base = model.geom(names.bottom)
    for pose in _bottle_poses(config, float(base.pos[2] + base.size[2])):
        place(*pose)
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)


@dataclass(frozen=True, kw_only=True)
class PackingRun(RunningEnvironment):
    plant: SurveyedPlant
    store: SqliteStore
    settings: PackingConfig
    audit: PackingAudit

    def initialize(
        self, standing: np.ndarray[Any, Any], candidate_sha256: str, *, anchor: bool = False
    ) -> None:
        """Finish reset before the first measurement. Record the full integrator state once."""
        model, data = self.plant.backend.model, self.plant.backend.data
        joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
        data.qpos[model.jnt_qposadr[joints]] = standing
        mujoco.mj_forward(model, data)
        flag = mujoco.mjtState.mjSTATE_INTEGRATION  # type: ignore[attr-defined]
        initial = np.empty(mujoco.mj_stateSize(model, flag))  # type: ignore[attr-defined]
        mujoco.mj_getState(model, data, initial, flag)  # type: ignore[attr-defined]
        np.save(self.artifacts["initial"], initial, allow_pickle=False)
        manifest = {
            "schema": 1,
            "control_hz": CONTROL_RATE,
            "physics_hz": 1 / model.opt.timestep,
            "keypoints": KEYPOINT_NAMES,
            "reference_frame": "workspace",
            "root_alignment": "registered LiDAR, IMU and waist encoder capture",
            "reference_units": "metres, WXYZ, lookahead in control ticks",
            "grade_source_sha256": digest(Path(__file__).with_name("lib") / "packing_score.py"),
            "config": self.settings.model_dump(mode="json"),
            "velocity_bounds": velocity_command_bounds(self.plant.control).tolist(),
            "candidate_sha256": candidate_sha256,
            "calibration_sha256": {k: v.revision for k, v in self.settings.calibration.items()},
            "controller": "anchor_1_release_v0" if anchor else "sonic_v1_1",
            "initial_sha256": digest(self.artifacts["initial"]),
            "versions": {
                k: version(k) for k in ("dimos", "mujoco", "onnxruntime", "numpy", "scipy")
            },
            "scope": "Stepped Sim2. Survey-aligned lidar, IMU, encoders, head RGB-D and two Dex1 shafts. No hardware, workers, network or real-time scheduling.",
        }
        self.artifacts["manifest"].write_text(
            json.dumps(manifest, indent=2, allow_nan=False) + "\n"
        )

    def finish(self, failure: str | None, evidence: dict[str, Any]) -> dict[str, Any]:
        """Retain unsuccessful executions as well as physically complete trials."""
        manifest_path = self.artifacts["manifest"]
        manifest = json.loads(manifest_path.read_bytes())
        manifest["plant_sha256"] = save_model_snapshot(
            self.plant.backend.model, self.artifacts["model"], self.settings.output_root / "models"
        )
        manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
        metrics = self.audit.metrics(self.settings.site, np.array(manifest["velocity_bounds"]))
        metrics.update(failure=failure, execution=evidence)
        metrics["qualification_issues"] = self.settings.qualification_issues(metrics)
        self.artifacts["metrics"].write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
        return metrics


class PackingEnvironment(Environment):
    config: PackingConfig

    def preflight(self, agent: EvalSubject) -> None:
        if agent.config.modules or agent.requires_mcp:
            raise ValueError("Packing runs only in isolated simulated physics")
        if digest(self.config.survey) != self.config.site.survey_sha256:
            raise ValueError("Premap differs from the reviewed survey")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> PackingRun:
        if modules or requires_mcp:
            raise ValueError("Packing cannot launch live modules or MCP")
        cfg = self.config
        room = reviewed_usd(cfg.scene, cfg.site.scene_sha256)
        plant = surveyed_plant(
            self._resources,
            SimSceneConfig(usd=room),
            plant=cfg.plant,
            calibration=cfg.calibration,
        )
        _stage(plant, cfg)
        cfg.output_root.mkdir(exist_ok=True, parents=True)
        directory = Path(tempfile.mkdtemp(prefix="packing-", dir=cfg.output_root))
        files = {
            name: directory / item
            for name, item in {
                "initial": "initial.npy",
                "manifest": "manifest.json",
                "model": "plant.mjb",
                "recording": "recording.db",
                "metrics": "metrics.json",
            }.items()
        }
        store = SqliteStore(path=files["recording"])
        self._resources.callback(store.stop)
        return PackingRun(
            mcp_url="",
            streams=(),
            artifacts=files,
            plant=plant,
            store=store,
            settings=cfg,
            audit=PackingAudit(plant.backend.model, cfg.bodies),
        )


def _check_reference(
    trace: dict[str, Any], phase: str, stamp: float, *, failed: bool = False, anchor: bool = False
) -> None:
    """Check time, tracking mode and dimensions independently of the command stream."""
    capture = trace.get("root_ts")
    if trace.get("phase") != phase or capture is None or not 0 <= stamp - capture < 0.15:
        raise ValueError("Missing or stale registered root at the policy tick")
    if phase == "cancelled":
        prior = trace.get("cancelled_from")
        if not failed or not isinstance(prior, str) or not prior or prior == phase:
            raise ValueError("Cancellation requires a failed episode and its previous phase")
    elif "cancelled_from" in trace:
        raise ValueError("Unexpected cancellation on an active reference")
    mode = trace.get("mode")
    if mode is None and phase == "settle":
        return
    if mode not in ("three_point", "five_point") or (phase == "carry" and mode != "five_point"):
        raise ValueError("Missing or incompatible sparse tracking mode")
    if anchor:
        window = np.asarray(trace.get("anchor_window_m"))
        rotations = np.asarray(trace.get("anchor_window_wxyz"))
        if (
            window.shape != (5, 5, 3)
            or rotations.shape != (5, 5, 4)
            or not np.isfinite(window).all()
            or not np.allclose(np.linalg.norm(rotations, axis=-1), 1.0, atol=1e-3)
        ):
            raise ValueError("Invalid Anchor five-frame window")
    else:
        wire = np.asarray(trace.get("sonic_wire17"))
        if wire.shape != (17,) or not np.isfinite(wire).all():
            raise ValueError("Missing SONIC input: sonic_wire17")
    drive = np.asarray(trace.get("planner_command"))
    if drive.shape != (3,) or not np.isfinite(drive).all():
        raise ValueError("Missing planner_command")
    offsets = trace.get("offsets", ())
    if not offsets or offsets[0] != 0 or any(b <= a for a, b in pairwise(offsets)):
        raise ValueError("Invalid tracking horizon")
    for field, shape in (("target", (len(offsets), 6)), ("measured", (6,))):
        positions = np.asarray(trace.get(field + "_m"))
        orientations = np.asarray(trace.get(field + "_wxyz"))
        if (
            positions.shape != (*shape, 3)
            or orientations.shape != (*shape, 4)
            or not np.isfinite(positions).all()
            or not np.allclose(np.linalg.norm(orientations, axis=-1), 1.0, atol=1e-3)
        ):
            raise ValueError("Invalid tracking reference or feedback pose")


def replay_packing(outcome: Outcome) -> dict[str, Any]:
    """Rerun the recorded drives on the pinned model, with the controller and sensors absent."""
    files = outcome.artifacts
    manifest = json.loads(files["manifest"].read_bytes())
    if (
        digest(files["model"]) != manifest["plant_sha256"]
        or digest(files["initial"]) != manifest["initial_sha256"]
        or version("mujoco") != manifest["versions"]["mujoco"]
        or digest(Path(__file__).with_name("lib") / "packing_score.py")
        != manifest["grade_source_sha256"]
    ):
        raise ValueError(
            "Plant, initial state, grader or MuJoCo version differs from the recorded episode"
        )
    cfg = PackingConfig.model_validate(manifest["config"])
    anchor = manifest["controller"] == "anchor_1_release_v0"
    report = json.loads(files["metrics"].read_bytes())
    with recording(outcome) as store:
        frames = [row.data for row in store.streams["poses"]]
        commands = [row.data for row in store.streams["motor_command"]]
        feedback = [row.data for row in store.streams["joint_state"]]
        # If a command was rejected there may be a terminal observation without a drive.
        if report["failure"] and len(feedback) == len(commands) + 1:
            feedback.pop()
        attribution = [row.data for row in store.streams["policy_command_record"]]
        requests = [row.data for row in store.streams["gripper_commands"]]
        for ref, frame, command in zip(store.streams["reference"], frames, commands, strict=True):
            if abs(ref.ts - command.timestamp) > 1e-6:
                raise ValueError("Reference timestamps differ from command timestamps")
            _check_reference(
                ref.data, frame["phase"], ref.ts, failed=bool(report["failure"]), anchor=anchor
            )
    if requests != [row["fingers"] for row in frames]:
        raise ValueError("Gripper requests differ from the recorded drives")
    model = mujoco.MjModel.from_binary_path(str(files["model"]))
    verify_drives(model, frames, commands, attribution, anchor=anchor)
    result = replay(
        model,
        cfg.bodies,
        np.load(files["initial"], allow_pickle=False),
        frames,
        commands,
        cfg.site,
        np.array(manifest["velocity_bounds"]),
        feedback=feedback,
        delay_steps=cfg.delay_steps,
    )
    result["qualification_issues"] = cfg.qualification_issues(result)
    for key, value in result.items():
        if key != "replay_max_error" and value != report[key]:
            raise ValueError(f"Original and replayed measurements disagree for {key}")
    return result


def _confirmed(status: dict[str, Any], site: PackingSite) -> bool:
    """Require the two distinct, ordered action receipts of one saved routine."""
    expected = [
        {"verb": "load", "target": site.roles.item},
        {"verb": "deliver", "target": site.roles.destination},
    ]
    results = status.get("results", [])
    return (
        status.get("state") == "succeeded"
        and bool(status.get("id"))
        and bool(status.get("routine_id"))
        and status.get("step") == status.get("total") == 2
        and status.get("steps") == expected
        and len(results) == 2
        and all(
            receipt.get("action") == action
            and receipt.get("state") == "succeeded"
            and receipt.get("phase") == "done"
            and receipt.get("id")
            for receipt, action in zip(results, expected, strict=True)
        )
        and results[0]["id"] != results[1]["id"] == status.get("action_id")
    )


def _visual_evidence(outcome: Outcome, site: PackingSite) -> bool:
    """Recheck recorded, time-ordered observations at the three possession changes."""
    stages = ("start", "retract", "rest")
    observed = {phase: PackingFeedback(site) for phase in stages}
    last = -math.inf
    with recording(outcome) as store:
        endpoints: dict[str, float] = {}
        for row in store.streams["poses"]:
            phase = row.data["phase"]
            if phase == "settle" and "retract" not in endpoints:
                endpoints["start"] = row.ts
            elif phase in stages:
                endpoints[phase] = row.ts
        if list(endpoints) != list(stages):
            return False
        for row in store.streams["observations"]:
            phase = row.data.get("phase")
            view = row.data.get("estimate")
            if phase not in stages or view is None:
                continue
            end = endpoints[phase] + 1 / CONTROL_RATE + 1e-8
            if row.data.get("received", row.ts) > end:
                continue
            if row.ts <= last or row.ts > end:
                return False
            last = row.ts
            if not isinstance(view, PumpInventory) or abs(view.container.ts - row.ts) > 1e-6:
                return False
            observed[phase].count(row.ts, view)
    try:
        # A final capture can coincide with a transition on the next tick.
        observed["start"].stock(endpoints["start"] + 1 / CONTROL_RATE, "ready")
        observed["retract"].stock(endpoints["retract"] + 1 / CONTROL_RATE, "loaded")
        observed["rest"].stock(endpoints["rest"] + 1 / CONTROL_RATE, "delivered")
    except ValueError:
        return False
    return True


def _supports_confirmed(status: dict[str, Any], config: PackingConfig) -> bool:
    """Check both independent measurements against the physical setup after the run."""
    reading = status.get("worktops", {})
    if not reading.get("confirmed") or reading.get("failure") is not None:
        return False
    measured = np.asarray(reading.get("measurements_m", []), dtype=float)
    actual = np.array([config.site.source.height, config.site.destination.height])
    return bool(
        measured.shape == (2, 2)
        and np.all(np.isfinite(measured))
        and np.ptp(measured, axis=0).max() <= 0.003
        and np.max(np.abs(measured - actual)) <= 0.005
    )


def grade_packing(outcome: Outcome) -> float:
    """Require an observed, uninterrupted routine and an independent physical replay."""
    metrics = json.loads(outcome.artifacts["metrics"].read_bytes())
    manifest = json.loads(outcome.artifacts["manifest"].read_bytes())
    config = PackingConfig.model_validate(manifest["config"])
    if (
        config.interrupt
        or metrics["failure"]
        or not _confirmed(metrics["execution"], config.site)
        or (config.register_heights and not _supports_confirmed(metrics["execution"], config))
        # The judge uses the real surfaces for registered trials, never the pilot's fit.
        or not _visual_evidence(
            outcome, config.site if config.register_heights else config.observed_site
        )
    ):
        return 0.0
    replayed = replay_packing(outcome)
    return float(not replayed["qualification_issues"])
