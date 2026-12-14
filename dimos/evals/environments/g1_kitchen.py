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
from typing import Any, Final, Literal

import numpy as np
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.constants import STATE_DIR
from dimos.control.sonic.models import MODEL_FILES as SONIC_MODELS
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.lib.g1_plant import G1Plant, apartment_plant
from dimos.evals.environments.lib.gait import (
    GaitSample,
    measure_gait,
    measure_landings,
    measure_path,
)
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot
from dimos.evals.types import Outcome, RunningEnvironment, recording
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.unitree.g1.kitchen_workspace import COUNTER, TABLE
from dimos.robot.unitree.g1.manipulation import ObjectObservation
from dimos.robot.unitree.g1.tin_program import DIAMETER, HEIGHT, TINS
from dimos.spec.actions import Action, ActionResult, Possession

POLICY: Final = "holosoma_global_mocap"
HZ = 50
SOLVES = 10
SETTLE = 2 * HZ
RELEASE = HZ


@dataclass(frozen=True)
class KitchenSample:
    """One controller frame with the ten subsequent solver observations."""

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


class KitchenConfig(EnvironmentConfig):
    scenario: Literal["reverse", "pivot", "weave", "return", "sidestep", "clear_table", "repick"]
    delay_steps: int = Field(default=0, ge=0, lt=SOLVES)
    output_root: Path = STATE_DIR / "evals" / "kitchen-artifacts"
    agent_artifacts: tuple[str, ...] = ("recording", "manifest", "model", "metrics")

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
            }[self.scenario]
        )

    def stick_sample(self, tick: int) -> tuple[float, float, float] | None:
        """Hold the last Twist between Desktop's 66 ms samples. Send releases immediately."""
        if self.scenario in ("clear_table", "repick"):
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
        plant = apartment_plant(
            self._resources,
            policy=POLICY,
            tote_scale=(0.75, 2 / 3, 0.75),
            locomotion=self.locomotion,
            main_spawn="tote_approach" if self.config.scenario == "repick" else "tin_approach",
        )
        if abs(plant.backend.model.opt.timestep * HZ * SOLVES - 1) > 1e-8:
            raise ValueError("Kitchen evaluation requires 10 physics steps per 50 Hz tick")
        artifacts = {
            "recording": directory / "recording.db",
            "model": directory / "plant.mjb",
            "manifest": directory / "manifest.json",
            "metrics": directory / "metrics.json",
        }
        model_hash = save_model_snapshot(
            plant.backend.model, artifacts["model"], self.config.output_root / "models"
        )
        manifest = {
            "schema_version": 1,
            "composition": "unitree-g1-sonic-wbc",
            "policy": POLICY,
            "scene_sha256": plant.scene_sha256,
            "plant_sha256": model_hash,
            "recording_stream": "poses",
            "reference_mode": "global_mocap",
            "manual_locomotion": self.locomotion,
            "planner_sha256": SONIC_MODELS["planner_sonic.onnx"]
            if self.locomotion == "sonic"
            else None,
            "follow_pelvis": True,
            "scope": "Isolated MuJoCo, truth pose and contacts. Excludes renderers, workers, UI and hardware.",
            "config": self.config.model_dump(mode="json"),
            "control_hz": HZ,
            "physics_hz": HZ * SOLVES,
            "delay_ms": self.config.delay_steps * 1000 / (HZ * SOLVES),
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
        )


def _on_counter(obs: ObjectObservation, stamp: float) -> bool:
    if obs.object_orientation is None or obs.robot_force is None:
        return False
    upright = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[2, 2]
    return bool(
        abs(stamp - obs.time) < 1 / HZ
        and COUNTER.contains(obs.object_position, margin=DIAMETER / 2)
        and abs(obs.object_position[2] - COUNTER.height - HEIGHT / 2) < 0.006
        and 1 <= obs.support_force <= 6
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


def _repick_checks(samples: Sequence[KitchenSample]) -> list[str]:
    """Require two independent acquisitions, separated by an unloaded counter visit."""
    pick = Action(verb="pick", target="tote_sand")
    steps = [
        pick,
        *(Action(verb=v, target="counter") for v in ("carry", "place", "approach")),
        pick,
    ]
    try:
        first, carry, place, withdraw, second = _routine_runs(samples, steps)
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
    if not TABLE.contains(initial.object_position) or initial.support_force < 6:
        return ["Tote did not start on the table"]
    for row in carry:
        obs = row.objects[pick.target]
        if min(obs.finger_forces) < 1 or obs.support_force > 0.5:
            return ["Tote lost bilateral contact during transport"]
    released = place[-1].possession
    if not released or released.state != "released" or released.pickup != first[-1].receipt:
        return ["Missing release of the original pickup"]
    resting = np.asarray(place[-1].objects[pick.target].object_position)
    for row in (place[-1], *withdraw, second[0]):
        obs = row.objects[pick.target]
        if not (
            obs.object_orientation is not None
            and abs(np.linalg.norm(obs.object_orientation) - 1) < 1e-5
            and Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[2, 2]
            >= np.cos(np.deg2rad(5))
            and np.linalg.norm(np.asarray(obs.object_position) - resting) < 0.01
            and COUNTER.contains(obs.object_position, margin=0.15)
            and abs(obs.object_position[2] - COUNTER.height) <= 0.015
            and obs.support_force >= 6
            and obs.robot_force is not None
            and obs.robot_force <= 0.5
        ):
            return ["Tote was not supported and free on the counter"]
    if len(second) < RELEASE or not all(
        r.receipt and r.receipt.state == "succeeded" for r in second[-RELEASE:]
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
            and obs.support_force <= 0.5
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
            or start.support_force < 1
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
                    or obs.support_force > 0.5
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


def _walk_metrics(motion: Sequence[KitchenSample]) -> dict[str, Any]:
    """Keep long stationary reaches out of the reported walking cadence and jerk."""
    seconds = len(motion) / HZ
    feet = [f for sample in motion for f in sample.feet]
    dt = 1 / (HZ * SOLVES)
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


def _crossings(motion: Sequence[KitchenSample]) -> list[dict[str, Any]]:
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
                        **_walk_metrics(segment),
                    }
                )
        crossings.append({"action": action.model_dump(), **_walk_metrics(rows), "phases": phases})
    return crossings


def kitchen_metrics(config: KitchenConfig, samples: Sequence[KitchenSample]) -> dict[str, Any]:
    """Report movement after settlement. Grade physical progress before smoothness."""
    checks: list[str] = []
    metrics: dict[str, Any] = {"ticks": len(samples), "issues": checks}
    motion = samples[SETTLE:]
    if len(motion) < RELEASE or any(len(s.feet) != SOLVES for s in motion):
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
    dt = 1 / (HZ * SOLVES)
    if not np.allclose(np.diff([s.time for s in feet]), dt, atol=1e-8):
        checks.append("Non-contiguous physics recording")
        return metrics
    metrics.update(_walk_metrics(motion), forward_m=progress, turn_rad=turn)
    if (
        metrics["min_pelvis_m"] < 0.68
        or metrics["unsupported_s"] > 0
        or metrics["peak_foot_force_n"] > 850
    ):
        checks.append("Unstable support or hard impact")
    if config.scenario == "repick":
        checks.extend(_repick_checks(motion))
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
        metrics["crossings"] = _crossings(motion)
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
    return float(not kitchen_metrics(settings, samples)["issues"])
