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

"""Run five G1 skills in stepped Sim2. Score the final contents separately from the physics audit."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from typing import Any

from grade import grade
from motion_trace import MotionTrace, save_references
import numpy as np
from numpy.typing import NDArray
from pickup import Control, PickupCamera, pickup_model
from reach_data import ReachPilot, events
from scipy.spatial.transform import Rotation
from station import packing_routine

from dimos.autoresearch.artifact import digest
from dimos.evals.agents.g1_packing import PackingSubject, _Pilot, _Routine
from dimos.evals.environments.g1_packing import PackingEnvironment, PackingRun
from dimos.evals.environments.lib.g1_plant import velocity_command_bounds
from dimos.evals.environments.lib.packing_score import _Force
from dimos.robot.unitree.g1.body_reference import BodyTarget
from dimos.robot.unitree.g1.packing import PackingSite
from dimos.robot.unitree.g1.packing_control import PickupGuidance
from dimos.robot.unitree.g1.pickup_policy import PickupRequest
from dimos.spec.actions import ActionContext


def inside_tote(local: NDArray[np.float64], size: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Same base-in-tote labels for the physical grade and offline camera supervision."""
    half = size[:2] / 2 - 0.005
    return np.asarray(
        (np.abs(local[..., :2]) < half).all(axis=-1)
        & (local[..., 2] > -0.003)
        & (local[..., 2] < size[2]),
        dtype=np.bool_,
    )


def delivery(
    site: PackingSite,
    loads: NDArray[np.float64],
    forces: NDArray[np.float64],
    dt: float,
) -> dict[str, Any]:
    """Use the same tote interior and receiver contact as the strict audit.

    A bottle can lean against another bottle and its pump can extend above
    the rim. Count its base center in the tote frame. Report the duration
    continuously supported on the receiving desk with all six inside so
    a final contact sample can be distinguished from a sustained placement.
    """
    tote = loads[:, 0]
    local = (loads[:, 1:, :3] - tote[:, None, :3]) @ Rotation.from_quat(
        tote[:, 3:], scalar_first=True
    ).as_matrix()
    inside = inside_tote(local, np.array(site.tote_m))
    # Report what the physical run achieved independently of the camera
    # receipts. A bottle hovering over the tote earns no loading credit.
    counts = inside.sum(axis=1)
    released = forces[:, _Force.ROBOT_LOAD] == 0
    at_source = (forces[:, _Force.TOTE_SOURCE] >= 1.0) & released
    floor_contact = forces[:, _Force.BOTTOM : _Force.OTHER_BODY] > 0
    desk = site.destination
    supported = (
        (forces[:, _Force.TOTE_DESTINATION] >= 1.0)
        & (tote[:, 0] >= desk.x[0])
        & (tote[:, 0] <= desk.x[1])
        & (tote[:, 1] >= desk.y[0])
        & (tote[:, 1] <= desk.y[1])
    )
    arrived = supported & (counts == 6)
    complete = arrived & released
    return {
        "initial_bottles_inside": int(counts[0]),
        "source_released_peak": int(counts[at_source].max(initial=0)),
        "source_floor_peak": int((inside & floor_contact)[at_source].sum(axis=1).max(initial=0)),
        "empty_start_delivered": bool(counts[0] == 0 and complete[-1]),
        "delivered": bool(complete[-1]),
        "arrived": bool(arrived[-1]),
        "continuous_s": float(np.logical_and.accumulate(complete[::-1]).sum() * dt),
        "destination_supported": bool(supported[-1]),
        "destination_contact_n": float(forces[-1, _Force.TOTE_DESTINATION]),
        "bottles_retained": int(inside[-1].sum()),
        "bottle_bases_inside": inside[-1].tolist(),
        "final_robot_contact_n": float(forces[-1, _Force.ROBOT_LOAD]),
        "tote_xyz_m": tote[-1, :3].tolist(),
    }


class _Delivery(_Routine):
    picks: int | None = None

    def start(self, item: str, goal: str) -> None:
        menu = ActionContext.model_validate(json.loads(self.skills.list_actions())["context"])
        routine = packing_routine(item, goal, self.picks, delivery=True)
        menu.resolve(routine.steps[0], menu.revision)
        self.routine_id = self.skills.save_routine(
            routine.name,
            [a.model_dump(exclude_none=True) for a in routine.steps],
            repeat=routine.repeat.model_dump() if routine.repeat else None,
        )["id"]
        self.run_id = self.skills.run_routine(self.routine_id, menu.revision)
        self._barrier()


def _trace(env: PackingRun, output: Path, trial: str) -> None:
    """Save 50 Hz kinematics and the 500 Hz pad forces for diagnosing a failed grip."""
    poses = [row.data for row in env.store.streams["poses"]]
    refs = [row.data for row in env.store.streams["reference"]]
    qpos = np.asarray([row["qpos"] for row in poses])
    loads = np.asarray(env.audit._loads)[::10]
    save_references(output, refs)
    with (output / "reach.jsonl").open("w") as stream:
        for event in events(trial, env.settings.observed_site.frame, refs, qpos, loads):
            print(json.dumps(event), file=stream)
    np.savez_compressed(
        output / "trajectory.npz",
        phase=[row["phase"] for row in poses],
        qpos=qpos.astype(np.float32),
        loads=loads.astype(np.float32),
        pads=np.asarray(env.audit._forces, dtype=np.float32)[:, _Force.TOTE : _Force.BOTTOM],
    )


def run(
    root: Path,
    case: str,
    method: str,
    output: Path,
    assets: Path,
    bundle: Path,
    *,
    trace: bool = False,
    save_reference: bool = False,
) -> dict[str, Any]:
    cfg = json.loads((root / "input/office.json").read_text())
    approach = {}
    row: dict[str, Any] = {}
    if case != "office":
        split = "nudge.json" if case.startswith("nudge") else "split.json"
        row = json.loads((root / "input" / split).read_text())[case]
        # The pickup ablation also perturbs a free bottle mid-descent. These
        # episodes vary the start and initial object poses only.
        approach = {k: v for k, v in row.items() if k not in ("band", "dv", "during_lower")}
        cfg.update(approach)
    output.mkdir(parents=True, exist_ok=True)
    sha = digest(bundle)
    with TemporaryDirectory() as tmp, ExitStack() as stack:
        cfg.update(record_cameras=False, record_scans=False, output_root=tmp)
        scenario = PackingEnvironment(**cfg)
        stack.callback(scenario.stop)
        env = scenario.start([])
        plant = env.plant
        pilot_type = ReachPilot if trace else _Pilot
        pilot = pilot_type(
            stack,
            env.settings.observed_site,
            bundle,
            sha,
            env.artifacts["metrics"].parent,
            plant.control,
            plant.backend,
            register_heights=env.settings.register_heights,
        )
        routine = _Delivery(stack, pilot.motion, Path(tmp))
        count = 1 + len(env.settings.additional_loose_xy_m)
        if pilot.feedback.scene_model is None:
            routine.picks = count
        pilot.routine = routine
        env.initialize(pilot.task.default_q, sha)
        sensors = PickupCamera(stack, env, pilot.feedback, wrist=method == "wrist")
        sensors.impulse = row.get("dv", 0.0)
        sensors.perturb_tick = row.get("during_lower")
        sensors.control = Control(None)
        model = pickup_model(sensors, assets)
        sensors.policy = model

        decisions: list[dict[str, Any]] = []

        def submit(request: PickupRequest) -> None:
            response = model.infer(request)
            if response:
                guidance.receive(response)
                if response.decision == 0:
                    return
                decisions.append(
                    dict(
                        tick=len(env.audit._phases) // 10,
                        phase="set"
                        if request.placing
                        else "close"
                        if request.is_closing
                        else "lower",
                        hand=request.hand,
                        attempt=2 if "-attempt-2" in request.execution_id else 1,
                        shaft_rad=request.shaft,
                        effort=request.effort,
                        pocket_xy_m=request.pocket_xy_m,
                        xy_m=response.xy,
                        rate=response.rate,
                        opening=response.opening,
                    )
                )

        guidance = (
            MotionTrace(submit, model.motion, lambda: len(env.audit._phases) // 10)
            if model.motion is not None
            else PickupGuidance(submit)
        )
        pilot.motion.guidance = guidance
        targets: dict[int, dict[str, Any]] = {}
        if save_reference:

            def capture(target: BodyTarget) -> None:
                # One target arrives after the current control output. Preserve empty ticks.
                targets[len(env.audit._phases) // 10] = {
                    k: v.tolist() if isinstance(v, np.ndarray) else v
                    for k, v in asdict(target).items()
                }

            stack.callback(pilot.io.coordinator.body_target.subscribe(capture))
        started = time.monotonic_ns()
        failure = PackingSubject._trial(
            env, pilot, sensors, started + 1800 * 10**9, max_ticks=50 * (95 + 45 * count)
        )
        audit = env.audit
        forces = np.asarray(audit._forces)
        outcome = delivery(env.settings.site, np.asarray(audit._loads), forces, audit.dt)
        loads = np.asarray(audit._loads)
        rotation = Rotation.from_quat(loads[:, 0, 3:], scalar_first=True)
        relative = rotation.inv().apply(loads[:, 1, :3] - loads[:, 0, :3])
        outside = (
            np.abs(relative[:, :2]) >= np.array(env.settings.site.tote_m[:2]) / 2 - 0.005
        ).any(axis=1)
        pickup = grade(
            np.asarray(audit._phases)[::10],
            loads[:, 1],
            forces,
            env.settings.site.source.height,
            outside,
        )
        physics = audit.metrics(env.settings.site, velocity_command_bounds(plant.control))
        result = {
            "case": case,
            "approach": approach,
            "method": method,
            "program": sha,
            "adaptive_sha256": digest(assets / "adaptive.onnx"),
            "wrist_sha256": digest(assets / "wrist.onnx") if method == "wrist" else None,
            "decisions": len(decisions),
            "wrist_decisions": model.wrist_decisions,
            "place_decisions": model.place_decisions,
            "second_reach": any(d["attempt"] == 2 for d in decisions),
            "impulse_mps": sensors.impulse,
            "impulse_tick": sensors.started + sensors.perturb_tick
            if sensors.started is not None and sensors.perturb_tick is not None
            else None,
            "phases": list(dict.fromkeys(audit._phases)),
            "failure": failure,
            "routine": pilot.routine.summary(),
            "outcome": outcome,
            "pickup": pickup,
            "recent_view_errors": [
                str(row.data["error"])
                for row in env.store.streams["observations"]
                if "error" in row.data
            ][-6:],
            "physics_pass": not physics["issues"],
            "issues": physics["issues"],
            "terminal_phase": audit._phases[-1],
            "wall_s": (time.monotonic_ns() - started) * 1e-9,
        }
        (output / "decisions.json").write_text(json.dumps(decisions) + "\n")
        (output / "audit.json").write_text(json.dumps(physics, indent=2) + "\n")
        (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        if isinstance(guidance, MotionTrace):
            guidance.save(output / "continuous.npz", len(audit._phases[::10]))
        if save_reference:
            poses = [row.data for row in env.store.streams["poses"]]
            (output / "reset.json").write_bytes(env.artifacts["manifest"].read_bytes())
            (output / "targets.json").write_text(
                json.dumps([targets.get(i) for i in range(len(poses))])
            )
            np.savez(
                output / "trace.npz",
                phase=[p["phase"] for p in poses],
                qpos=[p["qpos"] for p in poses],
                qvel=[p["qvel"] for p in poses],
                ctrl=[p["applied"] for p in poses],
            )
        if trace:
            _trace(env, output, case)
        return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root", type=Path, required=True, help="Contains input/office.json and input/split.json"
    )
    parser.add_argument(
        "--assets", type=Path, required=True, help="Contains adaptive.onnx and optional wrist.onnx"
    )
    parser.add_argument("--case", default="office")
    parser.add_argument("--method", choices=("adaptive", "wrist"), default="adaptive")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--bundle", type=Path, help="Frozen packing candidate (default: assets/base.zip)"
    )
    parser.add_argument("--trace", action="store_true")
    parser.add_argument(
        "--save-reference",
        action="store_true",
        help="Save 50 Hz BodyTargets and full-precision branch replay evidence",
    )
    args = parser.parse_args()
    result = run(
        args.root,
        args.case,
        args.method,
        args.output,
        args.assets,
        args.bundle or args.assets / "base.zip",
        trace=args.trace,
        save_reference=args.save_reference,
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
