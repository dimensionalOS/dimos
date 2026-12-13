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

"""Fixed apartment tote trials using sim2, mem2 and the existing EvalRunner.

The environment owns initial conditions and physical grading. Candidate files
only select task references/timing/feedback. This is simulator-truth execution
qualification; it does not establish perception, live UI or hardware acceptance.
"""

from collections.abc import Sequence
from dataclasses import asdict, dataclass
import importlib.metadata
import json
from pathlib import Path
import tempfile
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.constants import STATE_DIR
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.g1_tracking import sha256
from dimos.evals.environments.lib.g1_plant import G1Plant, apartment_plant
from dimos.evals.environments.lib.gait import (
    measure_foot_placement,
    measure_gait,
    measure_landings,
    measure_path,
)
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot
from dimos.evals.environments.lib.placement import PlacementLimits
from dimos.evals.environments.lib.tote import ToteLimits, ToteResult, grade_tote
from dimos.evals.types import Outcome, RunningEnvironment, recording
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.unitree.g1.kitchen_workspace import table_path_blocked
from dimos.simulation.scenes.kitchen_living.room import ORIGINAL_TOTE_SCALE, ToteScale
from dimos.simulation.scenes.kitchen_living.table import PICKUP_XY, TableFixture

PROTOCOL_PATH = Path(__file__).parents[1] / "suites" / "g1_tote_protocol.json"
SOLVES_PER_TICK = 10
DESTINATION_OFFSET = (0.0, 0.16, 0.0)
INITIAL_ROOT_POSITION = (0.12, 0.08, 0.79)
OBJECT_BODY = "/apartment/tote_sand"


def protocol(path: Path = PROTOCOL_PATH) -> dict[str, Any]:
    return dict(json.loads(path.read_text()))


def table_fixture(
    settings: dict[str, Any], *, source: NDArray[np.float64] | None = None
) -> TableFixture | None:
    """Reject an apartment route or an unreviewed surface before creating a plant."""
    if "table_fixture" not in settings:
        return None
    layout = TableFixture.model_validate(settings["table_fixture"])
    destination = np.asarray(settings.get("destination_position", []), dtype=float)
    if (
        destination.shape != (3,)
        or not np.isfinite(destination).all()
        or not layout.contains(float(destination[0]), float(destination[1]))
        or abs(destination[2] - layout.table_m[2]) > 1e-6
        or "destination_quaternion" in settings
        or "gait" in settings
    ):
        raise ValueError(
            "Declare a placement on the surveyed table within the reviewed strip or patch"
        )
    origin = np.asarray((*PICKUP_XY, layout.table_m[2])) if source is None else source
    if reason := table_path_blocked(origin, destination, layout):
        raise ValueError(reason)
    return layout


def tote_limits(
    initial: Sequence[float], quaternion: Sequence[float], *, settings: dict[str, Any] | None = None
) -> ToteLimits:
    p = protocol() if settings is None else settings
    return ToteLimits(
        initial_position=(initial[0], initial[1], initial[2]),
        placement=PlacementLimits(
            position=tuple(p.get("destination_position", np.asarray(initial) + DESTINATION_OFFSET)),
            quaternion=tuple(p.get("destination_quaternion", quaternion)),
            tolerance=(p["placement_position_tolerance_m"],) * 3,
            angle=p["placement_angle_tolerance_rad"],
            linear_speed=p["placement_linear_speed_m_s"],
            angular_speed=p["placement_angular_speed_rad_s"],
            dwell=p["release_dwell_s"],
        ),
        lift_clearance=p["lift_clearance_m"],
        lift_dwell=p["lift_dwell_s"],
        transport_distance=p["transport_distance_m"],
        support_max_during_lift=p["support_force_max_during_lift_n"],
        pelvis_height_min=p["pelvis_height_min_m"],
        joint_speed_max=p["joint_velocity_max_rad_s"],
    )


class ToteConfig(EnvironmentConfig):
    seed: int = Field(default=0, ge=0)
    protocol_path: Path = PROTOCOL_PATH
    tote_scale: ToteScale = ORIGINAL_TOTE_SCALE
    output_root: Path = STATE_DIR / "evals" / "tote-artifacts"
    agent_artifacts: tuple[str, ...] = ("recording", "manifest", "model", "metrics")


@dataclass(frozen=True, kw_only=True)
class ToteRun(RunningEnvironment):
    plant: G1Plant
    store: SqliteStore
    settings: ToteConfig
    task: dict[str, Any]


class ToteEnvironment(Environment):
    config: ToteConfig

    def preflight(self, agent: EvalSubject) -> None:
        if agent.config.modules:
            raise ValueError("Tote trials use isolated physics, without live modules")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> ToteRun:
        if modules or requires_mcp:
            raise ValueError("Tote trials do not expose live modules or MCP")
        task = protocol(self.config.protocol_path)
        fixture = table_fixture(task)
        declared_scale = tuple(task.get("tote_scale", ORIGINAL_TOTE_SCALE))
        if self.config.tote_scale != declared_scale:
            raise ValueError(
                "Tote geometry differs from the protocol; declare a new geometry experiment"
            )
        self.config.output_root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="g1-tote-", dir=self.config.output_root))
        fixture_path = None
        if fixture is not None:
            fixture_path = directory / "fixture.json"
            fixture_path.write_text(fixture.model_dump_json(indent=2))
        plant = apartment_plant(
            self._resources, tote_scale=self.config.tote_scale, table_fixture=fixture_path
        )
        model_path = directory / "plant.mjb"
        model_hash = save_model_snapshot(
            plant.backend.model, model_path, self.config.output_root / "models"
        )
        artifacts = {
            "recording": directory / "recording.db",
            "manifest": directory / "manifest.json",
            "model": model_path,
            "metrics": directory / "metrics.json",
        }
        artifacts["manifest"].write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "track": "isolated world-target coordinator and Dex1Sim execution; not live workers, UI, perception or real robot",
                    "composition": "unitree-g1-sonic-wbc",
                    "scene": "kitchen_living"
                    if fixture is None
                    else "kitchen_living/table_fixture",
                    "plant": "model15",
                    "scene_sha256": plant.scene_sha256,
                    "plant_sha256": model_hash,
                    "protocol": task,
                    "protocol_sha256": sha256(self.config.protocol_path),
                    "config": self.config.model_dump(mode="json"),
                    "root_measurement_source": "simulator_truth",
                    "object_measurement_source": "simulator_truth: initial task pose and continuous object/contact feedback",
                    "recording_stream": "tote",
                    "physical_observations_stream": "tote_physics",
                    "destination_offset": None
                    if "destination_position" in task
                    else DESTINATION_OFFSET,
                    "initial_root_position": INITIAL_ROOT_POSITION,
                    "initial_root_heading_rad": float(np.pi),
                    "gripper_control": "rate-limited Dex1Sim.write through sim2 world actions; not operator button validation",
                    "native_install": json.loads(
                        importlib.metadata.distribution("holosoma-inference").read_text(
                            "direct_url.json"
                        )
                        or "null"
                    ),
                    "versions": {
                        name: importlib.metadata.version(name)
                        for name in ("dimos", "mujoco", "holosoma-inference", "numpy", "scipy")
                    },
                },
                indent=2,
            )
            + "\n"
        )
        store = SqliteStore(path=artifacts["recording"])
        self._resources.callback(store.stop)
        return ToteRun(
            mcp_url="",
            streams=(),
            artifacts=artifacts,
            plant=plant,
            store=store,
            settings=self.config,
            task=task,
        )


def recorded_walk_diagnostics(store: SqliteStore) -> dict[str, Any] | None:
    """Compare motion commands, body, load and contacts on the same recorded ticks.

    Include 200 ms either side of the loaded walk to expose handoff jerk.
    Masked ankle poses outside the five-point interval are never foot goals.
    This diagnostic cannot promote a failed physical result.
    """
    t: list[float] = []
    actual = []
    target = []
    box = []
    active = []
    advanced: list[float] = []
    for record in store.streams["tote"]:
        row = record.data
        measured = row["status"].get("world_observation")
        if measured is None or row["reference_keypoints"] is None:
            continue
        if row["phase"] == "walk" and row["reference_mode"] == "five_point":
            active.append(len(t))
            # A terminal observation with a failure produces no actuator interval.
            if not row.get("failure"):
                advanced.append(row["sim_time"])
        t.append(row["sim_time"])
        actual.append(measured["keypoint_positions"])
        target.append(row["reference_keypoints"])
        box.append(row["tote_pose"][:3])
    if len(active) < 16:
        return None
    if len(active) != active[-1] - active[0] + 1:
        raise ValueError("Discontinuous walk reference")
    times = np.asarray(t, dtype=np.float64)
    body = np.asarray(actual, dtype=np.float64)
    command = np.asarray(target, dtype=np.float64)
    window = slice(max(0, active[0] - 10), active[-1] + 11)
    paths = {
        "torso_target": command[:, 1],
        "pelvis": body[:, 0],
        "torso": body[:, 1],
        "grasp_midpoint": body[:, 4:6].mean(axis=1),
        "load": np.asarray(box, dtype=np.float64),
    }
    # Ankle keypoints are right then left at indices 2 and 3.
    # GaitSample is left, then right. Match by clock rather than assuming
    # an initial settling time or the same length across different streams.
    by_time = {r.data.time: r.data for r in store.streams["gait_physics"]}
    if any(times[i] not in by_time for i in active):
        raise ValueError("A planned step is missing its contact observation")
    contacts = [by_time[times[i]] for i in active]
    impacts: dict[str, Any] = {}
    if "gait_substeps" in store.streams:
        batches = [row.data for row in store.streams["gait_substeps"]]
        if (
            not advanced
            or len(batches) != len(advanced)
            or any(
                len(batch) != SOLVES_PER_TICK or batch[0].time != tick
                for batch, tick in zip(batches, advanced, strict=True)
            )
        ):
            raise ValueError("Missing or misaligned solver observations for walking")
        solves = [s for batch in batches for s in batch]
        dt = float(times[active[1]] - times[active[0]]) / SOLVES_PER_TICK
        impacts["landings"] = {
            "timestep_s": dt,
            "samples": len(solves),
            "feet": {
                side: [asdict(event) for event in measure_landings(solves, index, timestep_s=dt)]
                for index, side in enumerate(("left", "right"))
            },
        }
    return {
        **impacts,
        "from_s": float(times[window][0]),
        "to_s": float(times[window][-1]),
        "paths": {
            name: asdict(measure_path(times[window], points[window]))
            for name, points in paths.items()
        },
        "steps": {
            side: [
                asdict(landing)
                for landing in measure_foot_placement(
                    contacts,
                    index,
                    command[active, ankle],
                    body[active, ankle],
                    ankle_height_m=0.035,
                )
            ]
            for index, (side, ankle) in enumerate((("left", 3), ("right", 2)))
        },
    }


def recorded_tote_result(outcome: Outcome) -> ToteResult:
    manifest = json.loads(outcome.artifacts["manifest"].read_text())
    path = Path(manifest["config"].get("protocol_path", PROTOCOL_PATH))
    if manifest["protocol_sha256"] != sha256(path):
        raise ValueError("Trial protocol differs from the fixed evaluator")
    limits = tote_limits(
        manifest["settled_initial_tote"],
        manifest["initial_object_rotation"],
        settings=protocol(path),
    )
    with recording(outcome) as store:
        samples = [row.data for row in store.streams["tote_physics"]]
    return grade_tote(samples, limits)


def grade_tote_workflow(outcome: Outcome) -> float:
    metrics = json.loads(outcome.artifacts["metrics"].read_text())
    if metrics["failure"] or not metrics["program_completed"]:
        return 0.0
    if not recorded_tote_result(outcome).success:
        return 0.0
    manifest = json.loads(outcome.artifacts["manifest"].read_text())
    gait_limits = manifest["protocol"].get("gait")
    if gait_limits is None:
        return 1.0
    with recording(outcome) as store:
        gait = measure_gait(
            [row.data for row in store.streams["gait_physics"]],
            minimum_swing_seconds=gait_limits["minimum_swing_seconds"],
            minimum_clearance=gait_limits["minimum_clearance_m"],
        )
    return float(
        min(
            1.0,
            min(gait.loaded_steps) / gait_limits["minimum_loaded_steps_per_foot"],
            gait_limits["maximum_loaded_seconds"] / max(gait.loaded_seconds, 1e-9),
            gait_limits["maximum_loaded_slip_distance_per_foot_m"]
            / max(*gait.loaded_slip_distance, 1e-9),
        )
    )
