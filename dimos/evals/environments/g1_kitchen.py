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

"""Repeated kitchen interactions and operator gait on the declared apartment plant."""

from collections.abc import Sequence
from dataclasses import asdict, dataclass, replace
import importlib.metadata
from itertools import groupby
import json
from pathlib import Path
import tempfile
from typing import Any, Final, Literal, NamedTuple

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation

from dimos.constants import STATE_DIR
from dimos.control.calibration.contact import LoadDynamics
from dimos.control.sonic.models import MODEL_FILES as SONIC_MODELS
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.lib.g1_plant import DEX1_PADS, FeedbackNoise, G1Plant, apartment_plant
from dimos.evals.environments.lib.gait import (
    GaitSample,
    measure_gait,
    measure_landings,
    measure_path,
)
from dimos.evals.environments.lib.load_dynamics import apply_load
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot
from dimos.evals.environments.lib.scene_rgbd import CameraInstallation, SceneRGBD
from dimos.evals.types import Outcome, RunningEnvironment, recording
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.unitree.g1.kitchen_workspace import COUNTER, TABLE
from dimos.robot.unitree.g1.manipulation import ObjectObservation
from dimos.robot.unitree.g1.tin_program import DIAMETER, HEIGHT, TINS
from dimos.robot.unitree.g1.workspace import WorkspaceCalibration, WorkspaceReading
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.simulation.scenes.kitchen_living.table import TableFixture
from dimos.simulation.scenes.procedural import Box
from dimos.spec.actions import Action, ActionResult, Possession

POLICY: Final = "holosoma_global_mocap"
HZ = 50
# Hardware delays stay in 2 ms increments even on a finer integration grid.
SOLVES = 10
SETTLE = 2 * HZ
RELEASE = HZ


@dataclass(frozen=True)
class ControlPosition:
    """Position seen by the policy on this tick, with the original sensor timestamp."""

    capture_s: float
    position_m: tuple[float, float, float]


@dataclass(frozen=True)
class KitchenSample:
    """One controller frame with all its subsequent solver observations."""

    time: float
    pelvis: tuple[float, float, float]
    heading: float
    torso: tuple[float, float, float]
    feet: tuple[GaitSample, ...]
    objects: dict[str, ObjectObservation]
    receipt: ActionResult | None
    possession: Possession | None
    foot_pitch_deg: tuple[float, float]  # left, right, in the same order as feet
    fixture_force_n: float | None = None
    # Minimum over four independently summed pad forces on each physics step.
    # This additional diagnostic is never published as controller feedback.
    carry_pad_min_n: tuple[float, ...] = ()
    control_pelvis: ControlPosition | None = None
    control_load: ControlPosition | None = None
    pickup_blocked: str | None = None


class SetupError(BaseModel):
    """Error in the operator's prior and a separate perturbation of the physical load."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    source_height_m: float = Field(ge=-0.05, le=0.05)
    destination_height_m: float = Field(ge=-0.05, le=0.05)
    destination_xy_m: tuple[float, float] = (0, 0)
    load_xy_m: tuple[float, float] = (0, 0)
    load_yaw_rad: float = Field(default=0, ge=-0.2, le=0.2)

    def survey(self, layout: TableFixture) -> TableFixture:
        goal = layout.delivery
        if (
            not goal
            or max(np.linalg.norm(self.destination_xy_m), np.linalg.norm(self.load_xy_m)) > 0.05
        ):
            raise ValueError("Check worktop binding and setup offsets in metres")
        dx, dy = self.destination_xy_m
        prior = layout.at_heights(
            layout.table_m[2] + self.source_height_m,
            goal.height_m + self.destination_height_m,
        )
        return TableFixture.model_validate(
            {
                **prior.model_dump(),
                "delivery": {
                    **goal.model_dump(),
                    "height_m": goal.height_m + self.destination_height_m,
                    "x_m": tuple(x + dx for x in goal.x_m),
                    "y_m": tuple(y + dy for y in goal.y_m),
                    "landing_xy_m": (goal.landing_xy_m[0] + dx, goal.landing_xy_m[1] + dy),
                },
            }
        )


class FrameArrival(NamedTuple):
    """Controller ticks from an exposure to the receipt of each estimate."""

    pelvis: int | None
    load: int | None


class CameraTimeline(BaseModel):
    """Exposure slots on the control clock. A blank slot means no observed frame."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    survey_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    frames: tuple[FrameArrival | None, ...] = Field(min_length=1)

    @model_validator(mode="after")
    def check_clock(self) -> "CameraTimeline":
        if self.frames[0] != FrameArrival(0, 0):
            raise ValueError("A timing trace starts with both estimates available")
        latest = [0, 0]
        for tick, frame in enumerate(self.frames):
            if frame is None:
                continue
            if frame == FrameArrival(None, None):
                raise ValueError("Empty frame in the timing trace")
            for i, delay in enumerate(frame):
                if delay is None:
                    continue
                if delay < 0 or delay > HZ or tick + delay < latest[i]:
                    raise ValueError("Invalid delay or reordered camera estimates")
                latest[i] = tick + delay
        return self


class KitchenConfig(EnvironmentConfig):
    scenario: Literal[
        "reverse", "pivot", "weave", "return", "sidestep", "clear_table", "repick", "delivery"
    ]
    layout: TableFixture | None = None
    # When provided, compose and grade a different physical world. The
    # estimator and routine always bind to the review in layout.
    plant_layout: TableFixture | None = None
    optics: OpticalNoise | None = None
    camera_installation: CameraInstallation | None = None
    camera_hz: int = Field(default=HZ, ge=1, le=HZ)
    camera_delay_ticks: int = Field(default=0, ge=0, le=HZ)
    camera_timeline: CameraTimeline | None = Field(
        default=None, exclude_if=lambda value: value is None
    )
    feedback_noise: FeedbackNoise | None = None
    setup_error: SetupError | None = None
    record_actuators: bool = False
    static_boxes: tuple[Box, ...] = Field(default=(), exclude_if=lambda v: not v)
    dynamics: LoadDynamics | None = None
    calibration: WorkspaceCalibration | None = None
    physics_hz: Literal[500, 1000, 2000] = Field(default=500, exclude_if=lambda value: value == 500)
    delay_steps: int = Field(default=0, ge=0, lt=SOLVES)
    hand_delay_steps: int | None = Field(default=None, ge=0, lt=SOLVES)
    output_root: Path = STATE_DIR / "evals" / "kitchen-artifacts"
    agent_artifacts: tuple[str, ...] = ("recording", "manifest", "model", "metrics")

    @model_validator(mode="after")
    def check_workspace(self) -> "KitchenConfig":
        if self.static_boxes and self.layout is None:
            raise ValueError("Static site geometry requires a reviewed layout")
        if self.plant_layout and (
            not self.optics
            or not self.layout
            or not self.plant_layout.delivery
            or self.plant_layout.obstacles
        ):
            raise ValueError("An independent plant needs a reviewed isolated two-surface trial")
        if self.optics is None and (
            self.camera_installation or self.camera_hz != HZ or self.camera_delay_ticks
        ):
            raise ValueError("Camera timing requires measured observations")
        if self.camera_timeline is not None:
            if (
                self.scenario != "delivery"
                or self.calibration is None
                or self.camera_timeline.survey_sha256 != self.calibration.survey_sha256
                or self.camera_hz != HZ
                or self.camera_delay_ticks
            ):
                raise ValueError(
                    "Use a timing trace from this survey without a fixed rate or delay"
                )
            if len(self.camera_timeline.frames) < SETTLE + self.ticks + RELEASE:
                raise ValueError("Timing trace does not cover the full trial")
        if self.setup_error and (not self.optics or not self.survey):
            raise ValueError("Setup errors require an observed workspace")
        if self.optics and self.layout and self.layout.obstacles:
            raise ValueError("The sensor-driven crossing needs an isolated load")
        if self.feedback_noise and not self.optics:
            raise ValueError("Degraded body sensors require a measured delivery trial")
        if self.scenario == "delivery" and self.optics is None:
            raise ValueError("Delivery requires measured sensor feedback")
        if self.calibration and (
            self.optics is None
            or self.layout is None
            or self.layout.survey_sha256 != self.calibration.survey_sha256
        ):
            raise ValueError("The controller needs a matching calibrated survey")
        if self.optics is not None or self.layout is not None or self.dynamics is not None:
            if (
                self.scenario not in ("delivery", "repick")
                or not self.layout
                or not self.layout.delivery
            ):
                raise ValueError("Surveyed transfer requires two reviewed surfaces")
        return self

    @property
    def solves_per_tick(self) -> int:
        return self.physics_hz // HZ

    def exposure(self, tick: int) -> bool:
        """Sample on the first control tick at or after each camera deadline."""
        if self.camera_timeline is not None:
            return self.camera_timeline.frames[tick] is not None
        return tick * self.camera_hz // HZ > (tick - 1) * self.camera_hz // HZ

    def frame_arrival(self, tick: int) -> FrameArrival | None:
        """The policy starts with a fix. Later updates retain their original capture time."""
        if self.camera_timeline is not None:
            return self.camera_timeline.frames[tick]
        if not self.exposure(tick):
            return None
        delay = self.camera_delay_ticks if tick else 0
        return FrameArrival(delay, delay)

    @property
    def scene(self) -> TableFixture | None:
        """Used only by the simulator and the independent physical grader."""
        return self.plant_layout or self.layout

    @property
    def survey(self) -> TableFixture | None:
        """Only this reviewed prior is visible to the estimator."""
        if self.layout and self.setup_error:
            return self.setup_error.survey(self.layout)
        return self.layout

    @property
    def physical_camera(self) -> CameraInstallation:
        """Use an independent installation when available, otherwise reconstruct the measured rig."""
        if self.camera_installation:
            return self.camera_installation
        if self.calibration and self.calibration.source == "measured":
            if self.calibration.intrinsics is None:
                raise ValueError("Measured replay requires calibrated camera intrinsics")
            return CameraInstallation(
                intrinsics=self.calibration.intrinsics, mount=self.calibration.camera
            )
        return CameraInstallation()

    @property
    def tote_id(self) -> str:
        return self.layout.roles.item if self.layout and self.layout.roles else "tote_sand"

    @property
    def hand_delay(self) -> int:
        # Older comparison suites applied a shared artificial delay.
        return self.delay_steps if self.hand_delay_steps is None else self.hand_delay_steps

    @property
    def ticks(self) -> int:
        return (
            HZ
            * {
                "reverse": 4,
                "pivot": 12,
                "weave": 5,
                "return": 8,
                "sidestep": 9,
                "clear_table": 245,
                "repick": 110,
                "delivery": 70,
            }[self.scenario]
        )

    def stick_sample(self, tick: int) -> tuple[float, float, float] | None:
        """Hold the last Twist between Desktop's 66 ms samples. Send releases immediately."""
        if self.scenario in ("clear_table", "repick", "delivery"):
            raise ValueError("The autonomous crossing owns its velocity")
        if tick > self.ticks:
            return None
        if tick == self.ticks:
            return 0.0, 0.0, 0.0
        returning = self.scenario in ("return", "sidestep") and tick >= 4 * HZ
        if returning:
            # Reverse before the last step has landed for S → W. For Q → E,
            # observe the entire stop, including the first footfall after release.
            if tick == 4 * HZ:
                return 0.0, 0.0, 0.0
            tick -= 4 * HZ + (HZ if self.scenario == "sidestep" else HZ // 5)
            if tick < 0:
                return None
        # Apply each input on the first controller tick after capture.
        frame = tick * 1000 // (66 * HZ)
        if frame == (tick - 1) * 1000 // (66 * HZ):
            return None
        if self.scenario in ("reverse", "return"):
            return (0.2 if returning else -0.2), 0.0, 0.0
        if self.scenario == "sidestep":
            return 0.0, -0.2 if returning else 0.2, 0.0
        if self.scenario == "pivot":
            return 0.0, 0.0, 0.25
        phase = frame * 0.066 * HZ / self.ticks
        return -0.18, 0.065 * float(np.sin(12 * phase)), 0.21 * float(np.sin(13 * phase))


@dataclass(frozen=True, kw_only=True)
class KitchenRun(RunningEnvironment):
    plant: G1Plant
    store: SqliteStore
    settings: KitchenConfig
    camera: SceneRGBD | None = None


class KitchenEnvironment(Environment):
    config: KitchenConfig
    # The subject selects the controller before the plant is composed.
    locomotion: Literal["procedural", "sonic"] = "procedural"

    def preflight(self, agent: EvalSubject) -> None:
        if agent.config.modules:
            raise ValueError("Kitchen evaluations require isolated physics")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> KitchenRun:
        if modules or requires_mcp:
            raise ValueError("Kitchen evaluations do not expose live modules or MCP")
        self.config.output_root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="g1-", dir=self.config.output_root))
        layout = None
        if self.config.scene:
            layout = directory / "layout.json"
            layout.write_text(self.config.scene.model_dump_json(indent=2) + "\n")
        rig = self.config.calibration
        # Reconstruct a measured installation. In synthetic experiments the
        # physical mount is independent of the fit used by the localizer.
        measured = rig if rig is not None and rig.source == "measured" else None
        plant = apartment_plant(
            self._resources,
            policy=POLICY,
            tote_scale=(0.75, 2 / 3, 0.75) if layout is None else None,
            locomotion=self.locomotion,
            table_fixture=layout,
            static_boxes=self.config.static_boxes,
            workspace=self.config.optics is not None,
            mounts=measured,
            main_spawn="tote_approach"
            if self.config.scenario in ("repick", "delivery")
            else "tin_approach",
        )
        if abs(plant.backend.model.opt.timestep * HZ * SOLVES - 1) > 1e-8:
            raise ValueError("The reference plant requires a 500 Hz command delay grid")
        # Refine only the offline integration step. Keep camera, command and
        # policy clocks unchanged. The saved model must contain the new step.
        plant.backend.model.opt.timestep = 1 / self.config.physics_hz
        artifacts = {
            "recording": directory / "recording.db",
            "model": directory / "plant.mjb",
            "manifest": directory / "manifest.json",
            "metrics": directory / "metrics.json",
        }
        applied = None
        if layout is not None:
            artifacts["layout"] = layout
            if self.config.survey is not None:
                artifacts["survey"] = directory / "survey.json"
                artifacts["survey"].write_text(self.config.survey.model_dump_json(indent=2) + "\n")
        if self.config.dynamics is not None:
            applied = apply_load(
                plant.backend.model,
                plant.backend.data,
                "/apartment/tote_sand",
                DEX1_PADS,
                self.config.dynamics,
            )
        model_hash = save_model_snapshot(
            plant.backend.model, artifacts["model"], self.config.output_root / "models"
        )
        camera = None
        if self.config.optics is not None:
            view = self.config.physical_camera
            camera = SceneRGBD(
                self._resources,
                plant.backend.model,
                self.config.optics,
                view.intrinsics,
                view.mount,
            )
        manifest = {
            "schema_version": 1,
            "composition": "unitree-g1-sonic-wbc",
            "policy": POLICY,
            "scene_sha256": plant.scene_sha256,
            "plant_sha256": model_hash,
            "load_applied": applied,
            "recording_stream": "poses",
            "reference_mode": "global_mocap",
            "manual_locomotion": self.locomotion,
            "planner_sha256": SONIC_MODELS["planner_sonic.onnx"]
            if self.locomotion == "sonic"
            else None,
            "follow_pelvis": True,
            "scope": (
                "Isolated MuJoCo, USD markers in scene RGB-D, IMU, encoders and motor effort. Independent contact grading. Excludes workers, UI and hardware."
                if self.config.optics is not None
                else "Isolated MuJoCo, truth pose and contacts. Excludes renderers, workers, UI and hardware."
            ),
            "config": self.config.model_dump(mode="json"),
            "control_hz": HZ,
            "physics_hz": self.config.physics_hz,
            "delay_ms": self.config.delay_steps * 1000 / (HZ * SOLVES),
            "hand_delay_ms": self.config.hand_delay * 1000 / (HZ * SOLVES),
            "versions": {
                name: importlib.metadata.version(name)
                for name in ("dimos", "mujoco", "holosoma-inference", "numpy", "scipy")
            },
        }
        artifacts["manifest"].write_text(json.dumps(manifest, indent=2) + "\n")
        store = SqliteStore(path=artifacts["recording"])
        self._resources.callback(store.stop)
        return KitchenRun(
            mcp_url="",
            streams=(),
            artifacts=artifacts,
            plant=plant,
            store=store,
            settings=self.config,
            camera=camera,
        )


def _on_counter(obs: ObjectObservation, stamp: float) -> bool:
    if obs.object_orientation is None or obs.robot_force is None:
        return False
    upright = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[2, 2]
    return bool(
        abs(stamp - obs.time) < 1 / HZ
        and COUNTER.contains(obs.object_position, margin=DIAMETER / 2)
        and abs(obs.object_position[2] - COUNTER.height - HEIGHT / 2) < 0.006
        and 1 <= obs.measured_support <= 6
        and obs.robot_force <= 0.2
        and upright >= np.cos(np.deg2rad(5))
    )


def _counter_tip(samples: Sequence[KitchenSample]) -> float:
    """Peak simultaneous forward pitch of the feet from braking to release."""
    return max(
        (
            min(row.foot_pitch_deg)
            for row in samples
            if row.receipt and row.receipt.phase in ("settle", "at_counter", "place")
        ),
        default=0.0,
    )


def _routine_runs(
    samples: Sequence[KitchenSample], steps: Sequence[Action]
) -> list[list[KitchenSample]]:
    """One distinct, continuous receipt per requested action, including repeated picks."""
    if not samples or any(r.receipt is None for r in samples):
        raise ValueError("Missing receipt during the routine")
    last = samples[-1].receipt
    if last and last.state in ("cancelled", "failed"):
        action = last.action
        raise ValueError(
            f"{action.verb} {action.target} {last.state} during {last.phase}. {last.detail}"
        )
    runs = [
        list(group)
        for _, group in groupby(samples, key=lambda s: s.receipt.id if s.receipt else None)
    ]
    if len(runs) != len(steps) or len({r[0].receipt.id for r in runs if r[0].receipt}) != len(
        steps
    ):
        raise ValueError(f"Expected {len(steps)} distinct steps, got {len(runs)}")
    for action, rows in zip(steps, runs, strict=True):
        receipt = rows[-1].receipt
        if (
            not receipt
            or receipt.state != "succeeded"
            or any(
                row.receipt is None
                or row.receipt.action != action
                or row.receipt.state not in ("running", "succeeded")
                for row in rows
            )
        ):
            raise ValueError(f"Missing completion of {action}")
    return runs


def _landing_issue(
    at_rest: Sequence[KitchenSample],
    anchor: KitchenSample,
    target: str,
    layout: TableFixture | None,
) -> str | None:
    """Check physical support and withdrawal independently of the preceding carry."""
    final = anchor.objects.get(target)
    if final is None or not at_rest:
        return "Missing fresh tote evidence"
    destination = layout.delivery.surface if layout and layout.delivery else COUNTER
    resting = np.asarray(final.object_position)
    if (
        layout
        and layout.delivery
        and np.linalg.norm(resting[:2] - layout.delivery.landing_xy_m) > 0.03
    ):
        return "Tote missed the surveyed landing by more than 3 cm"
    for row in at_rest:
        obs = row.objects.get(target)
        if obs is None or not abs(obs.time - row.time) < 1 / HZ:
            return "Missing fresh tote evidence"
        if not (
            obs.object_orientation is not None
            and abs(np.linalg.norm(obs.object_orientation) - 1) < 1e-5
            and Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[2, 2]
            >= np.cos(np.deg2rad(5))
            and np.linalg.norm(np.asarray(obs.object_position) - resting) < 0.01
            and destination.contains(obs.object_position, margin=0.15)
            and (
                not layout
                or destination.fits(
                    obs.object_position,
                    layout.tote_m,
                    float(
                        Rotation.from_quat(obs.object_orientation, scalar_first=True).as_euler(
                            "xyz"
                        )[2]
                    ),
                )
            )
            and abs(obs.object_position[2] - destination.height) <= 0.015
            and obs.measured_support >= 6
            and obs.robot_force is not None
            and obs.robot_force <= 0.5
        ):
            return "Tote was not supported and free on the counter"
    return None


def _repick_checks(
    samples: Sequence[KitchenSample],
    layout: TableFixture | None = None,
    *,
    repick: bool = True,
    solves_per_tick: int = SOLVES,
) -> list[str]:
    """Grade physical delivery and, if requested, a separate second pickup."""
    roles = layout.roles if layout else None
    pick = Action(verb="pick", target=roles.item if roles else "tote_sand")
    steps = [
        pick,
        *(
            Action(verb=v, target=roles.destination if roles else "counter")
            for v in ("carry", "place", "approach")
        ),
        pick,
    ]
    # Only a recorded wait for the first offer can precede the receipts.
    # The physical checks below still include every tick of that wait.
    waiting = 0
    while waiting < len(samples) and samples[waiting].pickup_blocked:
        if repick or samples[waiting].receipt is not None or waiting >= HZ:
            return ["Invalid wait for the initial pickup"]
        waiting += 1
    if any(s.pickup_blocked is not None for s in samples[waiting:]):
        return ["Unexpected pickup wait during the routine"]
    try:
        first, carry, place, *later = _routine_runs(
            samples[waiting:], steps if repick else steps[:3]
        )
    except ValueError as exc:
        return [str(exc)]
    for row in samples:
        obs = row.objects.get(pick.target)
        if not obs or not abs(obs.time - row.time) < 1 / HZ:
            return ["Missing fresh tote evidence"]
        if row.fixture_force_n is None or not np.isfinite(row.fixture_force_n):
            return ["Missing fixture contact evidence"]
        if row.fixture_force_n > 0.5:
            return [f"Robot contact with a fixture at {row.time:.2f} s"]
    initial = first[0].objects[pick.target]
    source = layout.surface if layout else TABLE
    if not source.contains(initial.object_position) or initial.measured_support < 6:
        return ["Tote did not start on the table"]
    for row in carry:
        obs = row.objects[pick.target]
        if min(obs.finger_forces) < 1 or obs.measured_support > 0.5:
            return ["Tote lost bilateral contact during transport"]
        # A camera or policy frame can completely miss a short unload.
        # Surveyed deliveries require all four pads on every solver tick.
        if not repick or layout is not None:
            if len(row.carry_pad_min_n) != solves_per_tick:
                return ["Missing solver contact evidence during transport"]
            if not all(np.isfinite(n) and n >= 1 for n in row.carry_pad_min_n):
                return ["A carrying pad fell below 1 N between policy frames"]
    released = place[-1].possession
    if not released or released.state != "released" or released.pickup != first[-1].receipt:
        return ["Missing release of the original pickup"]
    if repick:
        withdraw, second = later
        at_rest = [place[-1], *withdraw, second[0]]
    else:
        if len(place) < RELEASE or not all(
            r.receipt and r.receipt.state == "succeeded" for r in place[-RELEASE:]
        ):
            return ["Missing sustained release"]
        second = []
        at_rest = place[-RELEASE:]
    if reason := _landing_issue(at_rest, place[-1], pick.target, layout):
        return [reason]
    if repick and (
        len(second) < RELEASE
        or not all(r.receipt and r.receipt.state == "succeeded" for r in second[-RELEASE:])
    ):
        return ["Missing sustained second lift"]
    for row in (first[-1], *second[-RELEASE:]):
        hold = row.possession
        obs = row.objects[pick.target]
        if not (
            hold
            and hold.pickup == row.receipt
            and hold.state == "held"
            and hold.gripper == "both"
            and min(obs.finger_forces) >= 1
            and obs.measured_support <= 0.5
            and obs.clearance >= 0.05
        ):
            return ["Missing measured bilateral lift"]
    return []


def _delivery_checks(samples: Sequence[KitchenSample]) -> list[str]:
    """Cross-check the receipt chain, both pad forces and both final supports."""
    steps = [
        Action(verb=verb, target=tin if verb in ("approach", "pick") else f"{tin}/counter")
        for tin in TINS
        for verb in ("approach", "pick", "navigate", "place")
    ]
    try:
        runs = _routine_runs(samples, steps)
    except ValueError as exc:
        return [str(exc)]
    for name in TINS:
        start = samples[0].objects.get(name)
        if (
            start is None
            or not TABLE.contains(start.object_position)
            or abs(start.time - samples[0].time) >= 1 / HZ
            or start.measured_support < 1
        ):
            return [f"{name} did not start on the table"]

    pickup: ActionResult | None = None
    for action, rows in zip(steps, runs, strict=True):
        receipt = rows[-1].receipt
        assert receipt is not None
        tin = action.target.split("/")[0]
        if action.verb == "pick":
            pickup = receipt
        if action.verb == "navigate":
            if len(rows) < HZ:
                return [f"Missing transport of {tin}"]
            for sample in rows:
                obs, hand = sample.objects.get(tin), sample.possession
                if (
                    obs is None
                    or abs(sample.time - obs.time) >= 1 / HZ
                    or hand is None
                    or hand.pickup != pickup
                    or hand.state != "held"
                    or hand.gripper not in ("left", "right")
                    or obs.finger_forces[int(hand.gripper == "right")] < 3
                    or obs.measured_support > 0.5
                ):
                    return [f"Unverified grip on {tin} at {sample.time:.2f} s"]
            if not COUNTER.contains(rows[-1].objects[tin].object_position):
                return [f"Transport did not reach the counter with {tin}"]
        if action.verb == "place":
            released = rows[-1].possession
            if (
                not released
                or released.pickup != pickup
                or released.state != "released"
                or released.observed_action_id != receipt.id
                or receipt.phase != "ready"
            ):
                return [f"Unverified release or withdrawal of {tin}"]

    if len(runs[-1]) <= RELEASE or any(
        not row.receipt or row.receipt.state != "succeeded" for row in runs[-1][-RELEASE:]
    ):
        return ["Missing observation after withdrawal"]
    for row in samples[-RELEASE:]:
        for name in TINS:
            if name not in row.objects or not _on_counter(row.objects[name], row.time):
                return [f"{name} did not stay upright and free on the counter"]
    return []


def _walk_metrics(motion: Sequence[KitchenSample], physics_hz: int) -> dict[str, Any]:
    """Keep long stationary reaches out of the reported walking cadence and jerk."""
    seconds = len(motion) / HZ
    feet = [f for sample in motion for f in sample.feet]
    dt = 1 / physics_hz
    path = measure_path(
        np.array([s.time for s in motion]), np.array([s.torso for s in motion]), cutoff_hz=8
    )
    # The existing gait reducer gates on load. Select the whole walk here,
    # and keep the original contact-qualified mask for the transport alone.
    whole = measure_gait([replace(s, loaded=True) for s in feet])
    left, right = (measure_landings(feet, foot, timestep_s=dt) for foot in (0, 1))
    landings = [*left, *right]
    loads = np.asarray([s.normal_force for s in feet]).max(axis=1)
    gaps = np.flatnonzero(loads < 10)
    steps = sum(whole.loaded_steps)
    return {
        "duration_s": seconds,
        "clear_steps": steps,
        "steps_by_foot": whole.loaded_steps,
        "landings": len(landings),
        "landings_by_foot": (len(left), len(right)),
        "cadence_per_min": len(landings) * 60 / seconds,
        "min_swing_clearance_m": min((s.clearance_m for s in landings), default=None),
        "slip_m": sum(whole.loaded_slip_distance),
        "slip_by_foot_m": whole.loaded_slip_distance,
        "unsupported_s": dt * len(gaps),
        "first_unsupported_at_s": dt * int(gaps[0]) if len(gaps) else None,
        "peak_foot_force_n": float(loads.max()),
        "peak_foot_force_at_s": dt * int(loads.argmax()),
        "min_pelvis_m": min(s.pelvis[2] for s in motion),
        "torso": asdict(path),
    }


def _crossings(motion: Sequence[KitchenSample], physics_hz: int) -> list[dict[str, Any]]:
    """Expose loaded turns separately from the empty return. A boundary step
    belongs to the whole walk even when it spans two phase recordings.
    """
    crossings = []
    for action, group in groupby(motion, key=lambda s: s.receipt.action if s.receipt else None):
        if not action or action.verb not in ("approach", "navigate"):
            continue
        rows = list(group)
        if len(rows) < HZ:
            continue
        phases = []
        for phase, frames in groupby(rows, key=lambda s: s.receipt.phase if s.receipt else None):
            segment = list(frames)
            if len(segment) >= HZ:
                phases.append(
                    {
                        "phase": phase,
                        "start_s": segment[0].time - motion[0].time,
                        **_walk_metrics(segment, physics_hz),
                    }
                )
        crossings.append(
            {"action": action.model_dump(), **_walk_metrics(rows, physics_hz), "phases": phases}
        )
    return crossings


def _carry_contacts(
    samples: Sequence[KitchenSample], solves_per_tick: int = SOLVES
) -> dict[str, Any]:
    """Report brief unloading even when it falls entirely between policy frames."""
    carry = [s for s in samples if s.receipt and s.receipt.action.verb == "carry"]
    values = np.array([n for s in carry for n in s.carry_pad_min_n])
    if not len(values):
        return {"solver_samples": 0}
    if (
        any(len(s.carry_pad_min_n) != solves_per_tick for s in carry)
        or not np.isfinite(values).all()
    ):
        raise ValueError("Missing or invalid pad force samples during the carry")
    weak = values < 1.0
    edges = np.flatnonzero(np.diff(np.r_[False, weak, False])).reshape(-1, 2)
    rate = solves_per_tick * HZ
    return {
        "solver_samples": len(values),
        "minimum_n": float(values.min()),
        "p01_n": float(np.percentile(values, 1)),
        "below_one_n": int(weak.sum()),
        "longest_below_one_s": max((int(b - a) for a, b in edges), default=0) / rate,
        "first_below_one_s": (
            float(carry[0].time - samples[0].time + edges[0, 0] / rate) if len(edges) else None
        ),
    }


def _control_errors(samples: Sequence[KitchenSample], item: str) -> dict[str, Any]:
    """Compare the policy's current input to the plant at use, including held frames."""
    pelvis: list[tuple[float, float, bool]] = []
    load: list[tuple[float, float, bool]] = []
    for row in samples:
        walking = bool(row.receipt and row.receipt.phase == "walk")
        obj = row.objects.get(item)
        for signal, truth, errors in (
            (row.control_pelvis, row.pelvis, pelvis),
            (row.control_load, obj.object_position if obj else None, load),
        ):
            if signal is None or truth is None:
                continue
            age = row.time - signal.capture_s
            error = float(np.linalg.norm(np.subtract(signal.position_m, truth)))
            if age < -1e-6 or not np.isfinite((age, error)).all():
                raise ValueError("Invalid position or future capture in the controller trace")
            errors.append((max(age, 0.0), error, walking))

    result: dict[str, Any] = {}
    for name, rows in (("pelvis", pelvis), ("load", load)):
        if rows:
            ages, distance, walk = np.array(rows).T
            moving = distance[walk.astype(bool)]
            result[name] = {
                "pairs": len(rows),
                "age_p95_s": float(np.percentile(ages, 95)),
                "max_age_s": float(np.max(ages)),
                "position_p95_m": float(np.percentile(distance, 95)),
                "walk_p95_m": float(np.percentile(moving, 95)) if len(moving) else None,
            }
    return result


def workspace_metrics(
    config: KitchenConfig,
    samples: Sequence[KitchenSample],
    readings: Sequence[WorkspaceReading],
) -> dict[str, Any]:
    """Separate optical accuracy at capture from the controller's actual inputs at use."""
    pelvis, load, attitude, force = [], [], [], []
    issues: list[str] = []
    survey, scene = config.survey, config.scene
    binding: TableFixture | None = None
    heights: tuple[float, float] | None = None
    exposures = [row for tick, row in enumerate(samples) if config.exposure(tick)]
    for row, reading in zip(exposures, readings, strict=False):
        root, item = reading.odometry, reading.load
        if item and binding is None:
            observed = item.layout
            if not (survey and scene and scene.delivery and observed.delivery):
                issues.append("Missing measured worktops")
                break
            binding = survey.at_heights(observed.surface.height, observed.delivery.height_m)
            heights = (
                observed.surface.height - scene.surface.height,
                observed.delivery.height_m - scene.delivery.height_m,
            )
            if max(map(abs, heights)) > 0.003:
                issues.append("Worktop height estimate exceeds the support tolerance")
        if (
            abs(reading.ts - row.time) > 1e-6
            or (root and abs(root.ts - reading.ts) > 1e-6)
            or (item and (abs(item.ts - reading.ts) > 1e-6 or item.layout != binding))
            or (item and root and item.frame_id != root.frame_id)
        ):
            issues.append("Workspace capture time, frame or survey mismatch")
            break
        if root:
            pelvis.append(float(np.linalg.norm(np.asarray(tuple(root.position)) - row.pelvis)))
        truth = row.objects.get(config.tote_id)
        if item and truth and truth.object_orientation:
            load.append(float(np.linalg.norm(np.subtract(item.position_m, truth.object_position))))
            relative = Rotation.from_quat(item.orientation_xyzw).inv() * Rotation.from_quat(
                truth.object_orientation, scalar_first=True
            )
            attitude.append(float(np.rad2deg(relative.magnitude())))
            force.extend(np.abs(np.subtract(item.grip_n, truth.finger_forces)).tolist())
    if len(readings) != len(exposures) or not pelvis or not load:
        issues.append("Incomplete paired workspace recording")

    def percentile(values: list[float]) -> float | None:
        return float(np.percentile(values, 95)) if values else None

    return {
        "issues": issues,
        "captures": len(readings),
        "expected_captures": len(exposures),
        "camera_hz": None if config.camera_timeline else config.camera_hz,
        "camera_delay_s": None if config.camera_timeline else config.camera_delay_ticks / HZ,
        **({"camera_timing": "recorded"} if config.camera_timeline else {}),
        "pelvis_pairs": len(pelvis),
        "object_pairs": len(load),
        "support_errors_m": heights,
        "pelvis_p95_m": percentile(pelvis),
        "load_p95_m": percentile(load),
        "attitude_p95_deg": percentile(attitude),
        "jaw_abs_error_p95_n": percentile(force),
        "at_control": _control_errors(samples, config.tote_id),
    }


def kitchen_metrics(
    config: KitchenConfig,
    samples: Sequence[KitchenSample],
    readings: Sequence[WorkspaceReading] = (),
) -> dict[str, Any]:
    """Report movement after settlement. Grade physical progress before smoothness."""
    checks: list[str] = []
    metrics: dict[str, Any] = {"ticks": len(samples), "issues": checks}
    if config.optics:
        metrics["perception"] = workspace_metrics(config, samples, readings)
        checks.extend(metrics["perception"]["issues"])
    motion = samples[SETTLE:]
    if motion and motion[0].pickup_blocked:
        metrics["pickup_wait_s"] = sum(row.pickup_blocked is not None for row in motion) / HZ
        metrics["pickup_blocked"] = motion[0].pickup_blocked
    if len(motion) < RELEASE or any(len(s.feet) != config.solves_per_tick for s in motion):
        checks.append("Incomplete observation window")
        return metrics
    time_s = np.array([s.time for s in motion])
    if not np.allclose(np.diff(time_s), 1 / HZ):
        checks.append("Non-contiguous controller recording")
        return metrics
    xy = np.array([s.pelvis[:2] for s in motion])
    yaw = np.unwrap([s.heading for s in motion])
    delta = xy[-1] - xy[0]
    progress = float(delta @ [np.cos(yaw[0]), np.sin(yaw[0])])
    turn = float(yaw[-1] - yaw[0])
    feet = [f for sample in motion for f in sample.feet]
    dt = 1 / config.physics_hz
    if not np.allclose(np.diff([s.time for s in feet]), dt, atol=1e-8):
        checks.append("Non-contiguous physics recording")
        return metrics
    metrics.update(_walk_metrics(motion, config.physics_hz), forward_m=progress, turn_rad=turn)
    if (
        metrics["min_pelvis_m"] < 0.68
        or metrics["unsupported_s"] > 0
        or metrics["peak_foot_force_n"] > 850
    ):
        checks.append("Unstable support or hard impact")
    if config.scenario in ("repick", "delivery"):
        metrics["carry_contacts"] = _carry_contacts(samples, config.solves_per_tick)
        if config.scenario == "delivery":
            # A stopped attempt can be close in XY while still grasped. Conversely
            # a successful release can follow a failed carry. Keep both outcomes.
            metrics["resting_at_destination"] = (
                _landing_issue(motion[-RELEASE:], motion[-1], config.tote_id, config.scene) is None
            )
        issues = _repick_checks(
            motion,
            config.scene,
            repick=config.scenario == "repick",
            solves_per_tick=config.solves_per_tick,
        )
        metrics["transfer_issues"] = issues
        checks.extend(issues)
        last = motion[-1].objects.get(config.tote_id)
        if last and config.scene and config.scene.delivery:
            metrics["landing_error_m"] = float(
                np.linalg.norm(
                    np.asarray(last.object_position[:2]) - config.scene.delivery.landing_xy_m
                )
            )
        metrics["peak_fixture_force_n"] = max(
            (s.fixture_force_n for s in motion if s.fixture_force_n is not None), default=None
        )
        metrics["objects"] = {name: asdict(o) for name, o in motion[-1].objects.items()}
        return metrics
    if config.scenario == "clear_table":
        checks.extend(_delivery_checks(motion))
        metrics["counter_tip_deg"] = _counter_tip(motion)
        if metrics["counter_tip_deg"] > 4:
            checks.append("Both heels tipped up while setting down a load")
        metrics["carrying"] = asdict(measure_gait(feet))
        metrics["crossings"] = _crossings(motion, config.physics_hz)
        metrics["objects"] = {name: asdict(o) for name, o in motion[-1].objects.items()}
        return metrics

    def drift(start: int) -> tuple[float, float]:
        pause = slice(start, start + RELEASE)
        travel = np.linalg.norm(xy[pause] - xy[start], axis=1)
        turn = np.abs(yaw[pause] - yaw[start])
        return float(travel.max()), float(turn.max())

    if len(motion) != config.ticks + RELEASE:
        checks.append("Missing drive or release interval")
    if config.scenario == "reverse" and (not -0.96 <= progress <= -0.60 or abs(turn) > 0.2):
        checks.append("Reverse travel or final heading out of bounds")
    if config.scenario == "return" and len(motion) == config.ticks + RELEASE:
        heading = np.array([np.cos(yaw[0]), np.sin(yaw[0])])
        away = float((xy[0] - xy[4 * HZ]) @ heading)
        back = progress + away
        metrics.update(away_m=away, return_m=back)
        if not (0.60 <= away <= 0.96 and 0.56 <= back <= 0.91 and abs(turn) <= 0.2):
            checks.append("Missing return trip or heading")
    if config.scenario == "sidestep" and len(motion) == config.ticks + RELEASE:
        left = np.array([-np.sin(yaw[0]), np.cos(yaw[0])])
        out = float((xy[4 * HZ] - xy[0]) @ left)
        back = float((xy[5 * HZ] - xy[-1]) @ left)
        pause, rotation = drift(4 * HZ)
        metrics.update(
            left_m=out, right_m=back, mid_release_travel_m=pause, mid_release_turn_rad=rotation
        )
        if not (
            0.45 <= out <= 0.75
            and 0.45 <= back <= 0.75
            and abs(progress) <= 0.15
            and abs(turn) <= 0.20
        ):
            checks.append("Missing lateral travel or heading")
        if pause > 0.10 or rotation > 0.2:
            checks.append("Excessive travel between sidesteps")
    if config.scenario == "weave":
        excursion = float(np.ptp(yaw))
        metrics["heading_range_rad"] = excursion
        if not -1.05 <= progress <= -0.70 or abs(turn) > 0.20 or not 0.08 <= excursion <= 0.45:
            checks.append("Weave lost travel, steering or final heading")
    if config.scenario == "pivot" and (not 2.25 <= turn <= 3.6 or np.linalg.norm(delta) > 0.15):
        checks.append("Turn or pivot drift out of bounds")
    coast, yaw_coast = drift(len(motion) - RELEASE)
    metrics.update(release_travel_m=coast, release_turn_rad=yaw_coast)
    if coast > 0.10 or yaw_coast > 0.2:
        checks.append("Excessive travel after release")
    if min(metrics["steps_by_foot"]) < 2 or metrics["clear_steps"] < 0.8 * metrics["landings"]:
        checks.append("Incomplete or low-clearance steps")
    if (
        metrics["slip_m"] > 0.025 * config.ticks / HZ
        or metrics["torso"]["jerk_rms_lowpass_m_s3"] > 90
    ):
        checks.append("Excessive slip or torso jerk")
    return metrics


def grade_kitchen(outcome: Outcome) -> float:
    if json.loads(outcome.artifacts["metrics"].read_text())["failure"]:
        return 0.0
    manifest = json.loads(outcome.artifacts["manifest"].read_text())
    settings = KitchenConfig.model_validate(manifest["config"])
    with recording(outcome) as store:
        samples = [row.data for row in store.streams["kitchen"]]
        readings = (
            [row.data for row in store.streams["workspace"]]
            if settings.optics and "workspace" in store.streams
            else []
        )
    return float(not kitchen_metrics(settings, samples, readings)["issues"])
