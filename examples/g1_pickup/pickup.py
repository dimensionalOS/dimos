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

"""One sensor-driven reach. Stepped simulation only, on the ordinary packing task."""

from __future__ import annotations

import argparse
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from typing import Any, cast

from bundle import resolve
from grade import score
import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation
from servo import Reach
from wrist_render import WristView, wrist_camera

from dimos.evals.agents.g1_packing import PackingSubject, _Pilot, _Sensors
from dimos.evals.environments.g1_packing import PackingEnvironment, PackingRun
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingProgram
from dimos.robot.unitree.g1.packing_control import PickupGuidance
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Head, Tensor, observe
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy, PickupRequest


def load(path: Path) -> ort.InferenceSession:
    options = cast("Any", ort).SessionOptions()
    options.intra_op_num_threads = 1
    return ort.InferenceSession(str(path), sess_options=options, providers=["CPUExecutionProvider"])


@dataclass
class Control:
    """No simulator or scene state. One additional command every ten control ticks."""

    actor: ort.InferenceSession | None
    blind: bool = False
    schedule: Callable[[int], Float] | None = None
    reach: Reach = field(default_factory=lambda: Reach(0))
    last: Tensor | None = None
    images: list[tuple[int, Any]] = field(default_factory=list)
    actions: list[list[float]] = field(default_factory=list)
    start: int | None = None

    def request(self, tick: int, tr: dict[str, Any], head: Head, surface: float) -> None:
        if "measured_m" in tr:
            self.reach.pelvis = Rotation.from_quat(tr["measured_wxyz"][0], scalar_first=True)
        if tr["phase"] == "lower":
            if self.start is None:
                self.start = tick
            if self.images and self.images[-1][0] == tick:
                if self.actor is not None:
                    depth = self.images[-1][1].astype("f") * 0.0001
                    patch, h = observe(
                        head,
                        depth,
                        tr["measured_m"],
                        tr["measured_wxyz"],
                        tr["target_m"][0],
                        tr["target_wxyz"][0],
                        surface,
                        self.reach.request[:2],
                    )
                    hist = np.stack([h if self.last is None else self.last, h])
                    view = np.zeros_like(patch) if self.blind else patch
                    u = self.actor.run(["action"], dict(depth=view[None], history=hist[None]))[0]
                    self.reach.request[:2] = u[0] * 0.01
                    self.last = h
                elif self.schedule is not None:
                    self.reach.request[:2] = self.schedule(tick - self.start + 1)
        self.actions.append([*self.reach.request[:2], *self.reach.offset[:2]])


class PickupCamera(_Sensors):
    control: Control
    impulse: float = 0.0
    policy: PickupPolicy | None = None
    perturb_tick: int | None = None
    started: int | None = None

    def __init__(
        self,
        stack: ExitStack,
        env: PackingRun,
        feedback: PackingFeedback,
        *,
        wrist: bool = False,
        record_wrist: bool = False,
    ) -> None:
        # Filament packs all configured views into an atlas. Changing its size
        # changes head-depth rounding. Render the same pair for both policies.
        self.cameras = tuple(wrist_camera(env, side) for side in ("left", "right"))
        self.use_wrist = wrist
        self.wrist = WristView(env, self.cameras[0]) if record_wrist else None
        self.wrist_rows: list[dict[str, Any]] = []
        super().__init__(stack, env, feedback, extra_cameras=self.cameras)

    def publish(self, io: Any, frame: Any, tick: int, program: PackingProgram | None) -> Any:
        # Separate paired diagnostic. A one-time lateral impulse on the
        # free bottle after inventory. Only the simulator owns this disturbance.
        if (
            self.perturb_tick is not None
            and self.started is None
            and program
            and program.phase == "lower"
        ):
            self.started = tick
        due = (
            180
            if self.perturb_tick is None
            else (-1 if self.started is None else self.started + self.perturb_tick)
        )
        if self.impulse and tick == due:
            model = self.backend.model
            idx = model.body(self.settings.bodies.loose).id
            dof = model.jnt_dofadr[model.body_jntadr[idx]]
            self.backend.data.qvel[dof + 1] += self.impulse
        joints = super().publish(io, frame, tick, program)
        if (
            program
            and (
                program.phase in ("over", "lower", "close", "lift", "move", "set")
                or (
                    program.loading
                    and program.policy.visual_motion is not None
                    and program.phase in ("release", "clear", "retract")
                )
            )
            and tick % STRIDE == 0
        ):
            wrist = self.cameras[program.hand].frame_id
            # Keep the most recent wrist frame through transfer. The first
            # insertion request can precede the next camera tick.
            ids = (
                (wrist,)
                if program.phase in ("move", "set", "release", "clear", "retract")
                else (self.frame_id, wrist)
            )
            images = self.renderer.render(frame, ids)
            ts = tick / CONTROL_RATE
            rgb, _ = images[wrist]
            if self.use_wrist and self.policy is not None:
                self.policy.wrist(rgb, ts, program.hand)
            if self.wrist is not None and program.hand == 0:
                self.wrist_rows.append(self.wrist.labels(tick, rgb))
            if self.frame_id not in images:
                return joints
            _, z = images[self.frame_id]
            depth = (z.clip(0, 5) * 10000).round().astype(np.uint16)
            self.control.images.append((tick, depth))
            if self.policy is not None:
                self.policy.depth(depth.astype(np.float32) * np.float32(0.0001), ts)
        return joints


def pickup_model(sensors: PickupCamera, assets: Path) -> PickupPolicy:
    """Use the stepped camera calibration and the same policy graphs as the worker."""
    lens = sensors.lens
    return PickupPolicy(
        assets / "adaptive.onnx",
        tuple(sensors.mount.origin_m),
        tuple(sensors.mount.rotation_xyzw),
        (lens.fx, lens.fy, lens.cx, lens.cy),
        wrist_onnx=assets / "wrist.onnx" if sensors.use_wrist else None,
        motion_onnx=assets / "motion.onnx"
        if sensors.use_wrist and (assets / "motion.onnx").is_file()
        else None,
    )


class PickupPilot(_Pilot):
    control: Control
    head: Head
    traces: list[dict[str, Any]]
    guidance: list[list[float]]
    jaws: list[tuple[float, float, float]]

    def reference(self) -> dict[str, Any]:
        tr = super().reference()
        program = self.program
        if (
            tr["phase"] == "raise"
            and program is not None
            and program.wrist_correction is not self.control.reach
        ):
            self.control.reach.hand = program.hand
            if self.control.actor is not None or self.control.schedule is not None:
                self.control.reach.continue_from(program.wrist_correction)
                program.wrist_correction = self.control.reach
        self.control.request(len(self.traces), tr, self.head, self.feedback.site.source.height)
        policy = self.motion.guidance
        if policy is not None:
            c = policy.command
            self.guidance.append(
                [
                    *c.xy,
                    *c.offset[:2],
                    c.rate,
                    c.opening,
                    policy.decisions,
                    self.task.grippers[0].opening,
                ]
            )
        hands = self.feedback._hands
        self.jaws.append(
            (hands[0], float(hands[1].position[0]), float(hands[1].effort[0]))
            if hands is not None
            else (np.nan, np.nan, np.nan)
        )
        self.traces.append(tr)
        return tr

    def result(self, tick: int) -> dict[str, Any] | None:
        if self.program and self.program.phase == "move":
            # End the sample at the boundary before transfer. The independent
            # contact grader determines the result, regardless of this receipt.
            return {"state": "succeeded"}
        return super().result(tick)


def exploration(number: int) -> Callable[[int], Float]:
    rng = np.random.default_rng(5400 + number)
    schedule = rng.uniform([-10, -19], [14, 6], size=(6, 2)).T
    if number % 4 in (0, 1):
        schedule[0] = rng.uniform(-5, 9)
        schedule[1] = rng.uniform(-15, -2)

    def displacement(k: int) -> Float:
        return np.array([np.interp(k, [1, 56, 123, 200, 280, 334], v) for v in schedule]) * 0.001

    return displacement


def run(
    root: Path,
    case: str,
    method: str,
    out: Path,
    assets: Path,
    *,
    wrist: bool = False,
) -> None:
    cfg = json.loads((root / "input/office.json").read_text())
    plan = "nudge.json" if case.startswith("nudge") else "split.json"
    row = json.loads((root / "input" / plan).read_text())[case]
    perturb_tick = row.pop("during_lower", None)
    impulse = row.pop("dv", 0.0)
    cfg.update({k: v for k, v in row.items() if k != "band"})
    path = (assets / "base.zip").resolve()
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    control = Control(None)
    actor = ""
    if method == "shift":
        control.schedule = exploration(int(case[-2:]))
    elif method == "fixed":
        offset = np.array(json.loads((assets / "fixed.json").read_text()))
        control.schedule = lambda _: offset
    elif method in ("adaptive", "wrist"):
        file = assets / f"{method}.onnx"
        actor = hashlib.sha256(file.read_bytes()).hexdigest()
    elif method != "base":
        file = assets / f"{method}.onnx"
        control.actor = load(file)
        actor = hashlib.sha256(file.read_bytes()).hexdigest()
        control.blind = method == "proprio"
    with TemporaryDirectory() as tmp, ExitStack() as stack:
        cfg.update(record_cameras=False, record_scans=False, output_root=tmp)
        scenario = PackingEnvironment(**cfg)
        stack.callback(scenario.stop)
        env = scenario.start([])
        plant = env.plant
        pilot = PickupPilot(
            stack,
            env.settings.observed_site,
            path,
            sha,
            env.artifacts["metrics"].parent,
            plant.control,
            plant.backend,
            register_heights=env.settings.register_heights,
        )
        env.initialize(pilot.task.default_q, sha)
        sensors = PickupCamera(
            stack, env, pilot.feedback, wrist=method == "wrist", record_wrist=wrist
        )
        sensors.impulse = impulse
        sensors.control = pilot.control = control
        lens = sensors.lens
        pilot.head = Head(
            np.array(sensors.mount.origin_m),
            Rotation.from_quat(sensors.mount.rotation_xyzw),
            np.array([lens.fx, lens.fy, lens.cx, lens.cy]),
        )
        pilot.traces = []
        pilot.guidance = []
        pilot.jaws = []
        sensors.perturb_tick = perturb_tick
        progress: dict[int, float] = {}
        if method in ("adaptive", "wrist"):
            model = pickup_model(sensors, assets)

            # Offline training advances on the stepped clock. Feed the same measured
            # messages through the actor synchronously so replay is deterministic.
            def submit(request: PickupRequest) -> None:
                if wrist:
                    progress[len(pilot.traces)] = request.progress
                response = model.infer(request)
                if response:
                    guidance.receive(response)

            guidance = PickupGuidance(submit)
            pilot.motion.guidance = guidance
            sensors.policy = model
        fail = PackingSubject._trial(env, pilot, sensors, time.monotonic_ns() + 1800 * 10**9)
        poses = [row.data for row in env.store.streams["poses"]]
        arrays: dict[str, Any] = {
            key: np.asarray([row[key] for row in poses]) for key in ("phase", "qpos", "applied")
        }
        for key in ("target_m", "measured_m", "measured_wxyz", "target_wxyz"):
            if any(key in tr for tr in pilot.traces):
                empty = np.full_like(next(tr[key] for tr in pilot.traces if key in tr), np.nan)
                arrays[key] = np.asarray([tr.get(key, empty) for tr in pilot.traces])
        captured = [row for row in sensors.wrist_rows if row["frame"] < len(poses)]
        if sensors.wrist is not None and captured:
            arrays.update(sensors.wrist.arrays(captured))
            ticks = arrays["wrist_frame"]
            arrays["wrist_progress"] = [progress.get(tick, np.nan) for tick in ticks]
            arrays["wrist_phase"] = arrays["phase"][ticks]
        if method == "wrist":
            arrays.update(
                adaptive_sha256=hashlib.sha256((assets / "adaptive.onnx").read_bytes()).hexdigest(),
                wrist_sha256=actor,
                wrist_decisions=model.wrist_decisions,
            )
        np.savez_compressed(
            out,
            **arrays,
            frame=[r[0] for r in control.images],
            z=np.array([r[1] for r in control.images]),
            contact=np.asarray(env.audit._forces, dtype="f"),
            loads=np.asarray(env.audit._loads, dtype="f")[:, 1],
            tote=np.asarray(env.audit._loads, dtype="f")[:, 0],
            actions=control.actions,
            guidance=pilot.guidance,
            jaws=pilot.jaws,
            disturbed_at=-1 if sensors.started is None else sensors.started + (perturb_tick or 0),
            fail=fail or "",
            candidate=sha,
            actor=actor,
            head_surface_m=pilot.feedback.site.source.height,
            method=method,
            case=case,
        )


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("case")
    p.add_argument("candidate", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--record-wrist", action="store_true", help="Save left RGB and training labels")
    args = p.parse_args()
    with resolve(args.candidate) as (method, assets):
        run(args.root, args.case, method, args.out, assets, wrist=args.record_wrist)
    site = json.loads((args.root / "input/office.json").read_text())["site"]
    print(json.dumps(score(args.out, site), indent=2))


if __name__ == "__main__":
    main()
