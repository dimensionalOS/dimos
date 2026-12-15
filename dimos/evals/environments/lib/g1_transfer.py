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


"""Calibrate a surveyed delivery from a high-rate DimOS recording and independent bench data."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter
from scipy.spatial.transform import Rotation

from dimos.control.calibration.contact import ContactBench, LoadDynamics, fit_contact
from dimos.evals.environments.g1_kitchen import HZ, POLICY, SOLVES, KitchenConfig
from dimos.evals.environments.lib.g1_effort import Array, EffortCheck, check_effort
from dimos.evals.environments.lib.g1_plant import FeedbackNoise
from dimos.evals.environments.lib.g1_premap import apartment_premap
from dimos.evals.environments.lib.workspace_timing import WorkspaceTiming, recorded_delivery
from dimos.imitation.dataprep.schema import Episode
from dimos.manipulation.grasping.tote import TableFixture
from dimos.mapping.relocalization.utils import load_premap
from dimos.memory.store.base import Store
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.perception.fiducial.registration import (
    CameraIntrinsics,
    Correspondence,
    register_camera,
)
from dimos.perception.fiducial.rgbd import DepthFiducials, MarkerSurvey
from dimos.perception.survey.registration import registered_cloud
from dimos.robot.unitree.g1.workspace import (
    WorkspaceCalibration,
    WorkspaceFit,
    WorkspaceMounts,
    WorkspaceTracker,
    simulated_calibration,
)
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise, station_sensor
from dimos.simulation.scenes.procedural import Box

MAX_COMMAND_GAP_S = 0.030


class BenchEvidence(BaseModel):
    """Fixed mounts and independent load measurements before any body command."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    rig: WorkspaceMounts
    bench: ContactBench
    bench_check: ContactBench


class WorkspaceEvidence(BenchEvidence):
    """Measured camera intrinsics and separate fit and check landmarks."""

    optical_frame: str = Field(min_length=1)
    intrinsics: CameraIntrinsics
    calibration_points: tuple[Correspondence, ...]
    check_points: tuple[Correspondence, ...]


def _recorded_camera(store: Store) -> CameraInfo:
    required = {"workspace_camera_info", "workspace_color", "workspace_depth"}
    if missing := required - set(store.list_streams()):
        raise ValueError(
            f"Record lossless workspace images and intrinsics. Missing {sorted(missing)}"
        )
    metadata = iter(store.streams["workspace_camera_info"])
    first = next(metadata, None)
    if first is None or not isinstance(first.data, CameraInfo):
        raise ValueError("Missing camera intrinsics in the recording")
    info = first.data
    view = CameraIntrinsics.from_info(info)
    if any(m.data.frame_id != info.frame_id or not view.matches(m.data) for m in metadata):
        raise ValueError("The camera changed during registration")
    return info


class HeadingFit(BaseModel):
    """Stationary, camera-to-IMU yaw fit. The second half only checks the first."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    imu_frame: str
    imu_yaw_rad: float
    fit_frames: int
    check_frames: int
    missed_frames: int
    check_yaw_error_rad: float
    max_attitude_error_rad: float
    max_marker_motion_m: float

    @classmethod
    def measure(cls, store: Store, rig: WorkspaceCalibration, layout: TableFixture) -> "HeadingFit":
        """Estimate the one unknown heading from the tag and capture-aligned waist FK."""
        info = _recorded_camera(store)
        if not rig.intrinsics or not rig.intrinsics.matches(info):
            raise ValueError("Use the registered camera for the heading check")
        if not {"imu", "joint_state"}.issubset(store.list_streams()):
            raise ValueError("Record the body IMU and joint encoders during the heading check")
        sensor = DepthFiducials(
            info, rig.camera.transform(), rig.tag_size_m, depth_bias_m=rig.camera.depth_bias_m
        )
        color = store.streams["workspace_color"]
        pairs = color.align(store.streams["workspace_depth"], tolerance=0.005)
        body = pairs.align(store.streams["imu"], tolerance=0.012)
        synced = body.align(store.streams["joint_state"], tolerance=0.012)
        tracker = None
        rotations: list[Rotation] = []
        centers: list[Array] = []
        stamps: list[float] = []
        for sample in synced:
            images, inertial = sample.data[0].data
            rgb, depth = images.data
            tags = sensor.measure(rgb.data, depth.data, groups=(frozenset({rig.torso.marker_id}),))
            marker = tags.get(rig.torso.marker_id)
            if marker is None:
                continue
            imu = inertial.data
            if tracker is None:
                if imu.frame_id.split("/")[-1] != "base_link":
                    raise ValueError("Use the body IMU at base_link for the heading check")
                tracker = WorkspaceTracker(rig, layout, imu.frame_id)
            attitude, local = tracker.body_measurements(marker, imu, sample.data[1].data)
            if np.linalg.norm(tuple(imu.angular_velocity)) > 0.1:
                raise ValueError("Keep the body stationary during the heading check")
            waist = Rotation.from_quat(local.orientations[1], scalar_first=True)
            rotations.append(marker.rotation * (attitude * waist).inv())
            centers.append(marker.position_m)
            stamps.append(marker.ts)

        count = len(rotations)
        missed = color.count() - count
        if tracker is None or count < 20 or missed > count / 4:
            raise ValueError("Need at least 20 synchronized torso detections and 80% coverage")
        if stamps[-1] - stamps[0] < 0.5 or np.any(np.diff(stamps) <= 0):
            raise ValueError("Heading check needs ordered exposures over at least half a second")
        split = count // 2
        # The nearest rotation about the vertical axis maximizes trace(Rz.T @ R).
        # Sum the sine and cosine terms before atan2 to preserve wraparound.
        offsets = Rotation.concatenate(rotations)
        r = offsets.as_matrix()
        y, x = r[:, 1, 0] - r[:, 0, 1], r[:, 0, 0] + r[:, 1, 1]
        yaw = float(np.arctan2(y[:split].sum(), x[:split].sum()))
        check = float(np.arctan2(y[split:].sum(), x[split:].sum()))
        errors = (Rotation.from_euler("z", -yaw) * offsets).magnitude()
        shift = float(
            np.linalg.norm(np.asarray(centers) - np.mean(centers[:split], axis=0), axis=1).max()
        )
        drift = abs(math.remainder(check - yaw, math.tau))
        if shift > 0.015 or drift > 0.03 or errors.max() > 0.12:
            raise ValueError("Unstable heading or tilted tag. Check the mount and repeat at rest")
        return cls(
            imu_frame=tracker.pelvis_frame,
            imu_yaw_rad=yaw,
            fit_frames=split,
            check_frames=count - split,
            missed_frames=missed,
            check_yaw_error_rad=drift,
            max_attitude_error_rad=float(errors.max()),
            max_marker_motion_m=shift,
        )


class BoardCapture(BenchEvidence):
    """Surveyed locations for the printed markers in a short recorded RGB-D take."""

    markers: MarkerSurvey

    def measure(self, store: Store) -> WorkspaceEvidence:
        if self.rig.marker_ids & (self.markers.fit.keys() | self.markers.check.keys()):
            raise ValueError("Keep the body and object tags separate from stationary survey marks")
        info = _recorded_camera(store)
        paired = store.streams["workspace_color"].align(
            store.streams["workspace_depth"], tolerance=0.005
        )
        fit, check = self.markers.measure(
            info, ((row.data[0].data, row.data[1].data) for row in paired)
        )
        return WorkspaceEvidence(
            rig=self.rig,
            bench=self.bench,
            bench_check=self.bench_check,
            optical_frame=info.frame_id,
            intrinsics=CameraIntrinsics.from_info(info),
            calibration_points=fit,
            check_points=check,
        )


class TransferEvidence(WorkspaceEvidence):
    """Fixed fit and check windows in seconds after episode start. All captures use SI units."""

    episode: Episode
    fit_s: tuple[float, float]
    validation_s: tuple[float, float]
    hand_delay_steps: int = Field(ge=0, lt=SOLVES)
    hand_delay_source: str = Field(min_length=1)


class TransferFit(WorkspaceFit):
    """An inspectable fit. Only accepted measurements may parameterize a new rollout."""

    effort: EffortCheck
    hand_delay_steps: int = Field(ge=0, lt=SOLVES)
    hand_delay_source: str = Field(min_length=1)
    observations: WorkspaceTiming | None = None
    observation_check: WorkspaceTiming | None = None

    def issues(self) -> list[str]:
        """Engineering acceptance for this small rim and 500 Hz simulation, not hardware approval."""
        issues = super().issues()
        if self.rig.source == "measured" and self.observations is None:
            issues.append("Measure paired workspace timing before exporting a physical replay")
        for sample in (self.observations, self.observation_check):
            if sample and sample.survey_sha256 != self.rig.survey_sha256:
                issues.append("Observation timing belongs to another survey")
        timing = self.effort
        if timing.policy != POLICY:
            issues.append(f"Expected {POLICY} commands, received {timing.policy}")
        if (
            timing.exact_matches != timing.recorded_commands
            or timing.policy_records != timing.recorded_commands
            or timing.missing_sequences
        ):
            issues.append(
                f"Actuator alignment matched {timing.exact_matches}/{timing.recorded_commands} "
                f"commands with {timing.policy_records} receipts and "
                f"{timing.missing_sequences} missing sequences"
            )
        if timing.discontinuities_s:
            issues.append(
                f"Actuator alignment found {len(timing.discontinuities_s)} broken command intervals. "
                f"First ends {timing.discontinuities_s[0]:.3f} s into the episode. "
                f"Check receipt continuity and the {MAX_COMMAND_GAP_S * 1000:g} ms command gap limit"
            )
        for split, rows, excluded in (
            ("fit", timing.fit_rows, timing.fit_excluded),
            ("validation", timing.validation_rows, timing.validation_excluded),
        ):
            if rows < 100 or excluded > rows * 0.1:
                issues.append(
                    f"Insufficient actuator alignment data in {split}. "
                    f"{rows} valid joint samples, {excluded} excluded"
                )
        curve = timing.fit_rmse_nm
        if len(curve) != SOLVES or timing.effective_delay_s != int(np.argmin(curve)) / (
            SOLVES * HZ
        ):
            issues.append("Actuator alignment differs from the minimum on the 2 ms delay grid")
        elif np.partition(curve, 1)[1] - min(curve) < 0.001:
            issues.append(
                "Ambiguous actuator alignment. Check input excitation and 500 Hz feedback"
            )
        if curve:
            # A changed latency can still beat zero delay. Limit the jump
            # from the training residual, allowing 0.25 Nm for noise.
            limit = min(timing.validation_baseline_rmse_nm + 1e-6, 1.0, max(0.25, 2 * min(curve)))
            if timing.validation_rmse_nm > limit:
                issues.append(
                    f"Actuator alignment failed on held-out effort. "
                    f"RMSE {timing.validation_rmse_nm:.3f} Nm exceeds {limit:.3f} Nm"
                )
        return issues

    def delivery(self, layout: TableFixture, optics: OpticalNoise) -> KitchenConfig:
        if issues := self.issues():
            raise ValueError(", ".join(issues))
        profile = KitchenConfig(
            scenario="delivery",
            layout=layout,
            calibration=self.rig,
            optics=optics,
            feedback_noise=FeedbackNoise(
                seed=optics.seed,
                position_rad=0,
                velocity_rad_s=0,
                orientation_rad=0,
                gyro_rad_s=0,
                heading_offset_rad=-self.rig.imu_yaw_rad,
            )
            if self.rig.source == "measured" or self.rig.imu_yaw_rad != 0
            else None,
            dynamics=LoadDynamics(
                mass_kg=self.contact.mass_kg,
                sliding_coefficient=self.contact.sliding_coefficient,
            ),
            delay_steps=round(self.effort.effective_delay_s * HZ * SOLVES),
            hand_delay_steps=self.hand_delay_steps,
        )
        return self.observations.apply(profile) if self.observations else profile

    def export(self, output: Path, config: KitchenConfig) -> None:
        """Publish the fit, hardware calibration and the replayable simulation input together."""
        if config.layout is None or config.optics is None:
            raise ValueError("A delivery needs a reviewed layout and camera")
        fitted = self.delivery(config.layout, config.optics)
        if (
            config.dynamics,
            config.calibration,
            config.delay_steps,
            config.hand_delay,
            config.camera_hz,
            config.camera_delay_ticks,
        ) != (
            fitted.dynamics,
            fitted.calibration,
            fitted.delay_steps,
            fitted.hand_delay,
            fitted.camera_hz,
            fitted.camera_delay_ticks,
        ):
            raise ValueError("Simulation parameters disagree with the fit")
        slow = self.observations.apply(config, slow=True) if self.observations else None
        output.mkdir(parents=True, exist_ok=False)
        (output / "fit.json").write_text(self.model_dump_json(indent=2, exclude_none=True) + "\n")
        _write_deliveries(output, config, slow)
        (output / "rig.json").write_text(
            self.model_dump_json(indent=2, include=set(WorkspaceFit.model_fields)) + "\n"
        )


def _write_deliveries(output: Path, profile: KitchenConfig, slow: KitchenConfig | None) -> None:
    for name, config in (("delivery.json", profile), ("slow.json", slow)):
        if config is not None:
            (output / name).write_text(
                config.model_dump_json(indent=2, exclude={"output_root"}) + "\n"
            )


def pd_demand(
    q: Array, dq: Array, kp: Array, kd: Array, tau: Array, pos: Array, vel: Array
) -> Array:
    """Compare the full unclipped motor demand, including commanded velocity."""
    return kp * (q - pos) + kd * (dq - vel) + tau


def identify_workspace(data: WorkspaceEvidence) -> WorkspaceFit:
    """Fit the camera, load and grippers before a supported body trial."""
    contact = fit_contact(data.bench, data.bench_check)
    if set(contact.jaws) != {"left", "right"}:
        raise ValueError("Provide separate Dex1 force sweeps for left and right")
    registration = register_camera(
        data.calibration_points,
        data.check_points,
        frame_id="workspace",
        optical_frame=data.optical_frame,
    )
    jaws = [contact.jaws[key] for key in ("left", "right")]
    rig = WorkspaceCalibration.model_validate(
        {
            **data.rig.model_dump(),
            "pad_n_per_nm": tuple(j.n_per_nm for j in jaws),
            "effort_zero_nm": tuple(j.zero_nm for j in jaws),
            "camera": registration.camera,
            "intrinsics": data.intrinsics,
        }
    )
    return WorkspaceFit(
        evidence_sha256=hashlib.sha256(data.model_dump_json().encode()).hexdigest(),
        registration=registration,
        contact=contact,
        rig=rig,
    )


def identify_transfer(
    store: Store, data: TransferEvidence, *, observations: WorkspaceTiming | None = None
) -> TransferFit:
    """Fit on calibration rows only. Validation never chooses an alternative grid point."""
    workspace = identify_workspace(data)
    timing = check_effort(
        store,
        data.episode,
        pd_demand,
        fit=data.fit_s,
        validation=data.validation_s,
        delays_s=[step / (SOLVES * HZ) for step in range(SOLVES)],
        max_command_gap_s=MAX_COMMAND_GAP_S,
        max_state_gap_s=0.010,
    )
    check = None
    if observations is None and (
        data.rig.source == "measured" or "workspace_estimate" in store.list_streams()
    ):
        start = data.episode.start_ts
        observations = WorkspaceTiming.measure(
            store, interval=(start + data.fit_s[0], start + data.fit_s[1])
        )
        check = WorkspaceTiming.measure(
            store, interval=(start + data.validation_s[0], start + data.validation_s[1])
        )
    return TransferFit(
        **workspace.model_dump(),
        effort=timing,
        hand_delay_steps=data.hand_delay_steps,
        hand_delay_source=data.hand_delay_source,
        observations=observations,
        observation_check=check,
    )


def _station_overrides(
    profile: KitchenConfig, scene: TableFixture, survey: TableFixture, output: Path
) -> dict[str, dict[str, Any]]:
    rig = profile.calibration
    if rig is None:
        raise ValueError("The fixed station requires camera calibration")
    view = profile.physical_camera
    nominal = simulated_calibration(survey)
    # Live Sim2 publishes a rectified pinhole view, depth in metres, world-aligned IMU
    # and simulated shaft effort. Keep registration error and the actual tag mounts.
    lens = (rig.intrinsics or view.intrinsics).model_copy(update={"distortion": (0.0,) * 5})
    if lens != view.intrinsics.model_copy(update={"distortion": (0.0,) * 5}):
        raise ValueError("The fixed camera must match the calibrated pinhole projection")
    camera = rig.camera.model_copy(
        update={"optical_frame": nominal.camera.optical_frame, "depth_bias_m": 0.0}
    )
    estimate = nominal.model_copy(
        update={
            "torso": rig.torso,
            "load": rig.load,
            "tag_size_m": rig.tag_size_m,
            "intrinsics": lens,
            "camera": camera,
        }
    )
    physical = rig if rig.source == "measured" else simulated_calibration(scene)
    body = PrintedTag(**physical.torso.model_dump(), size_m=physical.tag_size_m)
    tags = [PrintedTag(**tag.model_dump(), size_m=physical.tag_size_m) for tag in physical.load]
    return {
        "kitchenliving": {
            "load_markers": [tag.model_dump() for tag in tags],
            "overhead": view.mount.model_dump(),
        },
        "overhead/simcameramodule": {"sensor": asdict(station_sensor(lens, profile.camera_hz))},
        "main/g1dex1bodysim": {"torso_marker": body.model_dump()},
        "main/workspacelocalizer": {
            "table_fixture": str(output / "survey.json"),
            "simulation_rig": estimate.model_dump(),
        },
    }


def export_desktop(
    profile: KitchenConfig,
    output: Path,
    *,
    premap: Path | None = None,
    reference_apartment: bool = False,
) -> Path:
    """Configure the existing live Sim2 blueprint. Timing and noise injections stay in replay."""
    scene, survey = profile.scene, profile.survey
    dynamics = profile.dynamics
    if profile.scenario != "delivery" or not (scene and survey and dynamics):
        raise ValueError("Desktop needs a calibrated two-surface delivery with load dynamics")
    if profile.camera_timeline or profile.setup_error:
        raise ValueError(
            "Use the fitted delivery before replay-only timeline or setup perturbations"
        )
    output = output.resolve()
    config: dict[str, dict[str, Any]]
    if premap is None:
        config = _station_overrides(profile, scene, survey, output)
    else:
        premap = premap.resolve(strict=True)
        if not len(load_premap(str(premap))):
            raise ValueError("The premap contains no points")
        config = _onboard_config(output, premap)
    if reference_apartment and (not premap or profile.static_boxes):
        raise ValueError("Reference apartment applies only to its own navigation fixture")
    return _write_desktop(
        output, config, scene, survey, dynamics, profile.static_boxes, reference_apartment
    )


def _onboard_config(output: Path, premap: Path) -> dict[str, dict[str, Any]]:
    return {
        "kitchenliving": {},
        "premapmodule": {"map_file": str(premap)},
        "main/onboardworkspace": {"table_fixture": str(output / "survey.json")},
    }


def export_survey(
    layout: TableFixture,
    registration: Path,
    dynamics: LoadDynamics,
    output: Path,
    *,
    static_boxes: tuple[Box, ...] = (),
) -> Path:
    """Configure onboard Sim2 directly from a phone layout and a registered walk.

    This is the nominal field model. No fixed RGB-D calibration, planted
    truth geometry, or assumed robot starting transform is required.
    """
    if not layout.delivery:
        raise ValueError("A destination support must be reviewed first")
    registration = registration.resolve(strict=True)
    output = output.resolve()
    cloud = registered_cloud(registration, layout)
    points = cloud.points_f32()
    # A requested static wall or obstacle must have returns on its sides.
    # Exclude floor points. This catches a shifted or invented proxy but
    # cannot establish completeness or prove an unobserved route is clear.
    for i, solid in enumerate(static_boxes):
        local = np.abs(solid.local(points))
        h = np.asarray(solid.half)
        face = (np.abs(local[:, :2] - h[:2]) <= 0.05).any(axis=1)
        hits = face & (local <= h + 0.05).all(axis=1) & (points[:, 2] > 0.1)
        if int(hits.sum()) < 10:
            raise ValueError(f"Static box {i} has too few supporting map returns")
    return _write_desktop(
        output,
        _onboard_config(output, registration / "map.db"),
        layout,
        layout,
        dynamics,
        static_boxes,
        False,
    )


def _write_desktop(
    output: Path,
    config: dict[str, dict[str, Any]],
    scene: TableFixture,
    survey: TableFixture,
    dynamics: LoadDynamics,
    static_boxes: tuple[Box, ...],
    reference_apartment: bool,
) -> Path:
    config["kitchenliving"].update(
        retain_room=reference_apartment,
        static_boxes=[asdict(box) for box in static_boxes],
        table_fixture=str(output / "scene.json"),
        load_dynamics=dynamics.model_dump(),
    )
    for side in ("left", "right"):
        config[f"main/{side}_hand/dex1sim"] = {"pad_friction": dynamics.sliding_coefficient}
    output.mkdir(parents=True, exist_ok=False)
    for path, layout in (("scene.json", scene), ("survey.json", survey)):
        (output / path).write_text(layout.model_dump_json(indent=2) + "\n")
    target = output / "desktop.json"
    target.write_text(json.dumps(config, indent=2, allow_nan=False) + "\n")
    return target


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="command", required=True)
    premap = modes.add_parser(
        "apartment-premap",
        help="Save an independent simulated LiDAR survey of the unloaded apartment",
    )
    premap.add_argument("layout", type=Path)
    premap.add_argument("output", type=Path)
    onboard = modes.add_parser(
        "onboard",
        help="Prepare a surveyed Sim2 workspace using the G1 head camera and registered LiDAR map",
    )
    for key in ("layout", "registration", "dynamics", "output"):
        onboard.add_argument(key, type=Path)
    onboard.add_argument(
        "--boxes", type=Path, help="Reviewed static boxes in the aligned scene frame"
    )
    desktop = modes.add_parser("desktop", help="Export a live Sim2 blueprint --config file")
    desktop.add_argument("delivery", type=Path)
    desktop.add_argument(
        "--reference-apartment",
        action="store_true",
        help="Use only for the built-in apartment-premap fixture",
    )
    desktop.add_argument("output", type=Path)
    desktop.add_argument(
        "--premap",
        type=Path,
        help="Register onboard LiDAR against this saved navigation map instead of using a fixed camera",
    )
    sensors = modes.add_parser(
        "sensors", help="Check registration and the bench sweeps before the first body trial"
    )
    capture = modes.add_parser(
        "capture", help="Register fixed markers from a DimOS RGB-D recording"
    )
    capture.add_argument("recording", type=Path)
    fit = modes.add_parser("fit", help="Identify the body response and prepare a simulation")
    fit.add_argument("recording", type=Path)
    fit.add_argument(
        "--observations",
        type=Path,
        help="Independent registered shadow recording for camera timing",
    )
    timing = modes.add_parser(
        "timing", help="Apply observed camera timing to a previously calibrated delivery"
    )
    timing.add_argument("recording", type=Path)
    timing.add_argument("delivery", type=Path)
    timing.add_argument("output", type=Path)
    timing.add_argument(
        "--timeline",
        action="store_true",
        help="Also export the recording's individual frame arrivals for one full trial",
    )
    for mode in (capture, sensors):
        mode.add_argument(
            "--heading",
            type=Path,
            help="Fit IMU heading from a separate stationary RGB-D and body recording",
        )
    for mode in (capture, sensors, fit):
        mode.add_argument("measurements", type=Path)
        mode.add_argument("layout", type=Path)
        mode.add_argument("output", type=Path)
    fit.add_argument("--optics", type=Path)
    args = parser.parse_args()
    if args.command == "apartment-premap":
        apartment_premap(args.layout, args.output)
        print(args.output)
        return
    if args.command == "onboard":
        print(
            export_survey(
                TableFixture.model_validate_json(args.layout.read_bytes()),
                args.registration,
                LoadDynamics.model_validate_json(args.dynamics.read_bytes()),
                args.output,
                static_boxes=TypeAdapter(tuple[Box, ...]).validate_json(args.boxes.read_bytes())
                if args.boxes
                else (),
            )
        )
        return
    if args.command == "desktop":
        print(
            export_desktop(
                KitchenConfig.model_validate_json(args.delivery.read_bytes()),
                args.output,
                premap=args.premap,
                reference_apartment=args.reference_apartment,
            )
        )
        return
    if args.command == "timing":
        profile = KitchenConfig.model_validate_json(args.delivery.read_bytes())
        with SqliteStore(path=args.recording, read_only=True) as db:
            timing_fit = WorkspaceTiming.measure(db)
            recorded = recorded_delivery(db, profile) if args.timeline else None
        typical = timing_fit.apply(profile)
        slow = timing_fit.apply(profile, slow=True)
        args.output.mkdir(parents=True, exist_ok=False)
        (args.output / "timing.json").write_text(timing_fit.model_dump_json(indent=2) + "\n")
        _write_deliveries(args.output, typical, slow)
        if recorded:
            (args.output / "recorded.json").write_text(
                recorded.model_dump_json(exclude={"output_root"}) + "\n"
            )
        return
    layout = TableFixture.model_validate_json(args.layout.read_bytes())
    raw = args.measurements.read_bytes()
    if args.command in ("sensors", "capture"):
        if args.command == "capture":
            with SqliteStore(path=args.recording, read_only=True) as db:
                measurements = BoardCapture.model_validate_json(raw).measure(db)
        else:
            measurements = WorkspaceEvidence.model_validate_json(raw)
        report = identify_workspace(measurements)
        if issues := report.issues():
            raise ValueError(", ".join(issues))
        if report.rig.survey_sha256 != layout.survey_sha256:
            raise ValueError("Calibration belongs to another workspace")
        heading = None
        if args.heading:
            with SqliteStore(path=args.heading, read_only=True) as db:
                heading = HeadingFit.measure(db, report.rig, layout)
            mounts = measurements.rig.model_copy(update={"imu_yaw_rad": heading.imu_yaw_rad})
            measurements = measurements.model_copy(update={"rig": mounts})
            report = identify_workspace(measurements)
        args.output.mkdir(parents=True, exist_ok=False)
        if heading:
            (args.output / "heading.json").write_text(heading.model_dump_json(indent=2) + "\n")
        (args.output / "rig.json").write_text(report.model_dump_json(indent=2) + "\n")
        (args.output / "measurements.json").write_text(
            measurements.model_dump_json(indent=2) + "\n"
        )
        return
    evidence = TransferEvidence.model_validate_json(raw)
    optics = (
        OpticalNoise.model_validate_json(args.optics.read_bytes())
        if args.optics
        else OpticalNoise()
    )
    observations = None
    if args.observations:
        if args.recording.samefile(args.observations):
            raise ValueError("Omit --observations to use disjoint windows of the body recording")
        with SqliteStore(path=args.observations, read_only=True) as db:
            observations = WorkspaceTiming.measure(db)
    with SqliteStore(path=args.recording, read_only=True) as db:
        result = identify_transfer(db, evidence, observations=observations)
    result.export(args.output, result.delivery(layout, optics))


if __name__ == "__main__":
    main()
