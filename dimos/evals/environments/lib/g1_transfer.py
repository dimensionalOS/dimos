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
import hashlib
from pathlib import Path

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from dimos.control.calibration.contact import ContactBench, fit_contact
from dimos.evals.environments.g1_kitchen import HZ, POLICY, SOLVES, KitchenConfig
from dimos.evals.environments.lib.g1_effort import Array, EffortCheck, check_effort
from dimos.evals.environments.lib.g1_plant import FeedbackNoise
from dimos.evals.environments.lib.load_dynamics import LoadDynamics
from dimos.imitation.dataprep.schema import Episode
from dimos.manipulation.grasping.tote import TableFixture
from dimos.memory.store.base import Store
from dimos.memory.store.sqlite import SqliteStore
from dimos.perception.fiducial.registration import (
    CameraIntrinsics,
    Correspondence,
    register_camera,
)
from dimos.perception.fiducial.rgbd import MarkerSurvey
from dimos.robot.unitree.g1.workspace import WorkspaceCalibration, WorkspaceFit, WorkspaceMounts
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise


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


class BoardCapture(BenchEvidence):
    """Surveyed locations for the printed markers in a short recorded RGB-D take."""

    markers: MarkerSurvey

    def measure(self, store: Store) -> WorkspaceEvidence:
        if self.rig.marker_ids & (self.markers.fit.keys() | self.markers.check.keys()):
            raise ValueError("Keep the body and object tags separate from stationary survey marks")
        missing = {"workspace_camera_info", "workspace_color", "workspace_depth"} - set(
            store.list_streams()
        )
        if missing:
            raise ValueError(
                f"Record lossless workspace images and intrinsics. Missing {sorted(missing)}"
            )
        metadata = iter(store.streams["workspace_camera_info"])
        first = next(metadata, None)
        if first is None:
            raise ValueError("Missing camera intrinsics in the recording")
        view = CameraIntrinsics.from_info(first.data)
        if any(
            m.data.frame_id != first.data.frame_id or not view.matches(m.data) for m in metadata
        ):
            raise ValueError("The camera changed during registration")
        paired = store.streams["workspace_color"].align(
            store.streams["workspace_depth"], tolerance=0.005
        )
        fit, check = self.markers.measure(
            first.data, ((row.data[0].data, row.data[1].data) for row in paired)
        )
        return WorkspaceEvidence(
            rig=self.rig,
            bench=self.bench,
            bench_check=self.bench_check,
            optical_frame=first.data.frame_id,
            intrinsics=view,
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

    def issues(self) -> list[str]:
        """Engineering acceptance for this small rim and 500 Hz simulation, not hardware approval."""
        issues = super().issues()
        timing = self.effort
        if (
            timing.policy != POLICY
            or timing.exact_matches != timing.recorded_commands
            or timing.policy_records != timing.recorded_commands
            or len(timing.fit_rmse_nm) != SOLVES
            or timing.effective_delay_s != int(np.argmin(timing.fit_rmse_nm)) / (SOLVES * HZ)
            or timing.validation_excluded > timing.validation_rows * 0.1
            or timing.fit_excluded > timing.fit_rows * 0.1
            or timing.missing_sequences
            or timing.discontinuities_s
            or min(timing.fit_rows, timing.validation_rows) < 100
            or timing.validation_rmse_nm > timing.validation_baseline_rmse_nm + 1e-6
            or timing.validation_rmse_nm > 1.0
            # A change in latency can still beat zero delay. Reject a large
            # jump from the training residual, allowing 0.25 Nm for noise.
            or timing.validation_rmse_nm > max(0.25, 2 * min(timing.fit_rmse_nm))
            or np.partition(timing.fit_rmse_nm, 1)[1] - min(timing.fit_rmse_nm) < 0.001
        ):
            issues.append("Unreliable actuator alignment or poor held-out torque prediction")
        return issues

    def delivery(self, layout: TableFixture, optics: OpticalNoise) -> KitchenConfig:
        if issues := self.issues():
            raise ValueError(", ".join(issues))
        return KitchenConfig(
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
            if self.rig.source == "measured"
            else None,
            dynamics=LoadDynamics(
                mass_kg=self.contact.mass_kg,
                sliding_coefficient=self.contact.sliding_coefficient,
            ),
            delay_steps=round(self.effort.effective_delay_s * HZ * SOLVES),
            hand_delay_steps=self.hand_delay_steps,
        )

    def export(self, output: Path, config: KitchenConfig) -> None:
        """Publish the fit, hardware calibration and the replayable simulation input together."""
        if config.layout is None or config.optics is None:
            raise ValueError("A delivery needs a reviewed layout and camera")
        fitted = self.delivery(config.layout, config.optics)
        if (config.dynamics, config.calibration, config.delay_steps, config.hand_delay) != (
            fitted.dynamics,
            fitted.calibration,
            fitted.delay_steps,
            fitted.hand_delay,
        ):
            raise ValueError("Simulation parameters disagree with the fit")
        output.mkdir(parents=True, exist_ok=False)
        (output / "fit.json").write_text(self.model_dump_json(indent=2) + "\n")
        (output / "delivery.json").write_text(
            config.model_dump_json(indent=2, exclude={"output_root"}) + "\n"
        )
        (output / "rig.json").write_text(
            self.model_dump_json(indent=2, include=set(WorkspaceFit.model_fields)) + "\n"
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


def identify_transfer(store: Store, data: TransferEvidence) -> TransferFit:
    """Fit on calibration rows only. Validation never chooses an alternative grid point."""
    workspace = identify_workspace(data)
    timing = check_effort(
        store,
        data.episode,
        pd_demand,
        fit=data.fit_s,
        validation=data.validation_s,
        delays_s=[step / (SOLVES * HZ) for step in range(SOLVES)],
        max_command_gap_s=0.030,
        max_state_gap_s=0.010,
    )
    return TransferFit(
        **workspace.model_dump(),
        effort=timing,
        hand_delay_steps=data.hand_delay_steps,
        hand_delay_source=data.hand_delay_source,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="command", required=True)
    sensors = modes.add_parser(
        "sensors", help="Check registration and the bench sweeps before the first body trial"
    )
    capture = modes.add_parser(
        "capture", help="Register fixed markers from a DimOS RGB-D recording"
    )
    capture.add_argument("recording", type=Path)
    fit = modes.add_parser("fit", help="Identify the body response and prepare a simulation")
    fit.add_argument("recording", type=Path)
    for mode in (capture, sensors, fit):
        mode.add_argument("measurements", type=Path)
        mode.add_argument("layout", type=Path)
        mode.add_argument("output", type=Path)
    fit.add_argument("--optics", type=Path)
    args = parser.parse_args()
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
        args.output.mkdir(parents=True, exist_ok=False)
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
    with SqliteStore(path=args.recording, read_only=True) as db:
        result = identify_transfer(db, evidence)
    result.export(args.output, result.delivery(layout, optics))


if __name__ == "__main__":
    main()
