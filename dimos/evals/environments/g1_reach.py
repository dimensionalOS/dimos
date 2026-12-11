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

"""Physically gated tote approach in the existing apartment, before any grasp.

Targets use simulator-truth object pose, frozen after preparation. This is a
prescribed reference experiment, not perception, planning or operator input.
The protocol deliberately ends outside the handle: insertion is not qualified.
"""

from collections.abc import Sequence
from dataclasses import asdict, dataclass, replace
import importlib.metadata
import json
import math
from pathlib import Path
import tempfile

import mujoco
import numpy as np
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.constants import STATE_DIR
from dimos.control.holosoma.policy import KeypointPoses
from dimos.control.holosoma.reference import refine_wrist_positions
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.g1_tracking import sha256
from dimos.evals.environments.lib.arrival import ArrivalGate, ArrivalLimits, ArrivalSample
from dimos.evals.environments.lib.g1_plant import G1Plant, apartment_plant
from dimos.evals.types import Outcome, RunningEnvironment, recording
from dimos.memory.store.sqlite import SqliteStore

ARM_CONTACT_LIMIT_N = 1.0
PREPARE_SECONDS = 1.0
GRIPPER_OPENING = 0.6
STAGES = ("above_handle", "outside_handle")
DURATIONS = (6.0, 2.0)
ARRIVAL_LIMITS = tuple(
    ArrivalLimits(
        position=0.015,
        angle=0.1,
        linear_speed=0.03,
        angular_speed=0.1,
        dwell=0.2,
        timeout=duration + 2.0,
        max_gap=0.04,
    )
    for duration in DURATIONS
)


@dataclass(frozen=True)
class RefinementLimits:
    gain: float = 0.7
    max_offset: float = 0.08
    max_corrections: int = 3
    duration: float = 1.0
    settle: float = 0.3
    extra_stage_time: float = 4.0


REFINEMENT = RefinementLimits()


def stage_limits(refine: bool) -> tuple[ArrivalLimits, ...]:
    """Extra time for bounded corrections; physical accuracy/dwell never changes."""
    return (
        tuple(
            replace(limits, timeout=limits.timeout + REFINEMENT.extra_stage_time)
            for limits in ARRIVAL_LIMITS
        )
        if refine
        else ARRIVAL_LIMITS
    )


def approach_targets(
    object_pose: KeypointPoses, robot_pose: KeypointPoses
) -> tuple[KeypointPoses, ...]:
    """Prescribed wrist/torso poses, with mirrored wrists and outward cameras.

    Local +X is the tote's near short end; the handle is at x ~= 0.194 m.
    Wrists stay at x=0.390 m, outside the handle. Heights are relative to the
    tote bottom. No fitted arm joints or body-tracking estimates are supplied.
    """
    rotation = Rotation.from_quat(object_pose.orientations[0], scalar_first=True)
    wrist_rotations = [
        rotation * Rotation.from_euler("z", np.pi) * Rotation.from_euler("x", roll)
        for roll in (-np.pi / 2, np.pi / 2)
    ]
    orientations = robot_pose.orientations[[4, 5, 1]].copy()
    orientations[:2] = [r.as_quat(scalar_first=True) for r in wrist_rotations]
    targets = []
    for height in (0.30, 0.191):
        positions = robot_pose.positions[[4, 5, 1]].copy()
        positions[:2] = rotation.apply([[0.390, -0.06, height], [0.390, 0.06, height]])
        positions[:2] += object_pose.positions[0]
        targets.append(KeypointPoses(positions, orientations.copy()))
    return tuple(targets)


class ReachConfig(EnvironmentConfig):
    seed: int = Field(default=0, ge=0)
    initial_joint_noise_rad: float = Field(default=0.003, ge=0, allow_inf_nan=False)
    output_root: Path = STATE_DIR / "evals" / "tracker-artifacts"
    agent_artifacts: tuple[str, ...] = ("recording", "manifest", "model", "metrics")


@dataclass(frozen=True, kw_only=True)
class ReachRun(RunningEnvironment):
    plant: G1Plant
    store: SqliteStore
    settings: ReachConfig


class ReachEnvironment(Environment):
    config: ReachConfig

    def preflight(self, agent: EvalSubject) -> None:
        if agent.config.modules:
            raise ValueError("Isolated reach evaluation does not start live modules")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> ReachRun:
        if modules or requires_mcp:
            raise ValueError("Isolated reach evaluation does not expose live modules or MCP")
        self.config.output_root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="g1-reach-", dir=self.config.output_root))
        plant = apartment_plant(self._resources)
        model_path = directory / "plant.mjb"
        mujoco.mj_saveModel(plant.backend.model, str(model_path))
        manifest_path = directory / "manifest.json"
        manifest_path.write_text(
            json.dumps(
                {
                    "track": "native sparse world-reference approach; not coordinator/Desktop/AVP acceptance or a grasp",
                    "recording_stream": "reach",
                    "composition": "unitree-g1-sonic-wbc",
                    "scene": "kitchen_living",
                    "plant": "model15",
                    "scene_sha256": plant.scene_sha256,
                    "plant_sha256": sha256(model_path),
                    "root_measurement_source": "simulator_truth",
                    "object_measurement_source": "simulator_truth_frozen_after_preparation",
                    "control_clock": "explicit simulation time; no wall-clock patching",
                    "physics_dt": float(plant.backend.model.opt.timestep),
                    "policy_dt": 0.02,
                    "config": self.config.model_dump(mode="json"),
                    "stages": STAGES,
                    "durations": DURATIONS,
                    "arrival_limits": [asdict(limits) for limits in ARRIVAL_LIMITS],
                    "arm_contact_limit_n": ARM_CONTACT_LIMIT_N,
                    "gripper_opening": GRIPPER_OPENING,
                    "gripper_control": "constant physical fixture using declared Dex calibration/gains; not driver or button acceptance",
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
        store = SqliteStore(path=directory / "recording.db")
        self._resources.callback(store.stop)
        return ReachRun(
            mcp_url="",
            streams=(),
            artifacts={
                "recording": directory / "recording.db",
                "manifest": manifest_path,
                "model": model_path,
                "metrics": directory / "metrics.json",
            },
            plant=plant,
            store=store,
            settings=self.config,
        )


def grade_reach(outcome: Outcome) -> float:
    """Recheck recorded physical arrival in order; endpoint time alone never passes."""
    metrics = json.loads(outcome.artifacts["metrics"].read_text())
    if metrics["failure"] or metrics["completed_stages"] != list(STAGES):
        return 0.0
    mode = metrics.get("refinement", "none")
    if mode not in ("none", "bounded_position"):
        return 0.0
    refine = mode == "bounded_position"
    limits = stage_limits(refine)
    targets = []
    if refine:
        manifest = json.loads(outcome.artifacts["manifest"].read_text())
        if manifest.get("refinement") != mode or manifest.get("refinement_limits") != asdict(
            REFINEMENT
        ):
            return 0.0
        targets = [np.asarray(target["positions"]) for target in manifest["targets"]]
        if len(targets) != len(STAGES):
            return 0.0
    index = 0
    gate: ArrivalGate | None = None
    started = 0.0
    previous: float | None = None
    reference_started = 0.0
    reference_duration = 0.0
    corrections = 0
    endpoint = np.zeros((3, 3))
    with recording(outcome) as store:
        if "reach" not in store.streams:
            return 0.0
        for entry in store.streams["reach"]:
            row = entry.data
            if row["failure"] or not (
                math.isfinite(row["arm_contact_force_n"])
                and 0 <= row["arm_contact_force_n"] <= ARM_CONTACT_LIMIT_N
            ):
                return 0.0
            if row["stage"] == "prepare":
                if gate is not None or index:
                    return 0.0
                continue
            if index >= len(STAGES) or row["stage"] != STAGES[index]:
                return 0.0
            sample = ArrivalSample(**row["arrival_sample"])
            if refine:
                actual_wrists = np.asarray(row["world_keypoints"])[[4, 5]]
                physical_errors = np.linalg.norm(actual_wrists - targets[index][:2], axis=1)
                if not np.allclose(sample.position_errors, physical_errors, atol=1e-10, rtol=0):
                    return 0.0
            if not math.isfinite(sample.time) or (
                previous is not None
                and not 0 < sample.time - previous <= limits[index].max_gap + 1e-9
            ):
                return 0.0
            previous = sample.time
            if gate is None:
                started = sample.time
                gate = ArrivalGate(start_time=started, bodies=2, limits=limits[index])
                reference_started, reference_duration = started, DURATIONS[index]
                corrections = 0
                if refine:
                    endpoint = targets[index].copy()
            if refine and (
                row["reference_started_at"] != reference_started
                or row["reference_duration"] != reference_duration
            ):
                return 0.0
            result = gate.update(
                sample,
                reference_finished=sample.time - reference_started + 1e-9 >= reference_duration,
            )
            if result.state == "failed":
                return 0.0
            correction = row.get("correction")
            if correction is not None:
                if (
                    not refine
                    or result.state != "waiting"
                    or corrections >= REFINEMENT.max_corrections
                    or sample.time - reference_started + 1e-9
                    < reference_duration + REFINEMENT.settle
                    or max(sample.linear_speeds) > limits[index].linear_speed
                    or max(sample.angular_speeds) > limits[index].angular_speed
                    or max(sample.position_errors) <= limits[index].position
                ):
                    return 0.0
                try:
                    expected = refine_wrist_positions(
                        targets[index],
                        endpoint,
                        np.asarray(row["world_keypoints"])[[4, 5]],
                        gain=REFINEMENT.gain,
                        max_offset=REFINEMENT.max_offset,
                    )
                except ValueError:
                    return 0.0
                if not np.allclose(correction["positions"], expected, atol=1e-12, rtol=0):
                    return 0.0
                endpoint = expected
                corrections += 1
                reference_started, reference_duration = sample.time, REFINEMENT.duration
            if result.state == "arrived":
                index += 1
                gate = None
    return float(index == len(STAGES))
