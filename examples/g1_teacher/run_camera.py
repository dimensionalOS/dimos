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

"""Package or score a camera-driven delivery in stepped Sim2."""

from __future__ import annotations

import argparse
from collections import defaultdict
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from delivery_motion import Follower, Reach, Segment, View
from delivery_program import Program
from delivery_student import Student, StudentFollower
from delivery_teacher import Teacher, options
from delivery_vision import Tracker, camera
from insertion import Insertion
import numpy as np
from run_delivery import score
from sonic_branch import Loop
from wrist_render import wrist_camera

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.robot.unitree.g1.onboard_workspace import simulated_head_mount
from dimos.sim2.projection import wall_stamp
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer

RUNTIME = "examples.g1_teacher.camera.v2"
CONTRACT = (
    b"Body requests, relative references and placement profiles are part of the candidate. "
    b"50 Hz measured G1 encoder and pelvis IMU. Two planted feet. "
    b"Registered torso RGB-D with optical depth in meters and calibrated table height. "
    b"Active left/right Dex1 128x96 RGB, gravity in wrist frame, one-hot pick index. "
    b"Head logits at stride 4 on 224x320 RGB+height, 3.2 mm per pixel, X rows Y columns. "
    b"Six ordered bases then four corners for start, four corners for rim. "
    b"Wrist output base from pivot in mm, up vector, bilateral contact logit. "
    b"BodyTarget positions in meters and WXYZ relative to pelvis, normalized openings."
)


STUDENT_RUNTIME = "examples.g1_teacher.camera.distilled.v1"
STUDENT_CONTRACT = CONTRACT + (
    b" Layout ONNX, two surface maps per object and four rim maps. "
    b"At pickup use target in pelvis frame in metres. At move+65 use axis and base "
    b"in tote coordinates then wrist offset mm, axis and contact logit. "
    b"Action order and affine coefficients including final bias in student."
)


def reference_files(root: Path) -> dict[str, str]:
    """Bind the candidate to its public motion inputs and retired reference labels."""
    return {f: digest(root / f) for f in ("targets.json", "trace.npz", "stages.jsonl")}


def pack(
    path: Path,
    reference: Path,
    source: str,
    assets: dict[str, Path],
    profile: list[int],
    insertions: dict[int, Insertion],
    student: dict[str, Any] | None = None,
    reaches: dict[int, Reach] | None = None,
) -> None:
    actions = [stage[j] for j, stage in zip(profile, options(), strict=True)]
    for index, reach in (reaches or {}).items():
        actions[index] = reach
    if student is not None:
        menu = options()
        student = dict(
            student,
            placement_reaches={k: asdict(menu[k][profile[k]]) for k in (reaches or {})},
            reaches={
                k: {name: asdict(menu[int(k)][int(name)]) for name in selector["actions"]}
                for k, selector in student["pick"].items()
            },
        )
    with ExitStack() as context:
        source_motion = Teacher(Loop(context, reference), reference)
        motion = Program(source_motion.segments, source_motion.phase, actions, insertions)
    with TemporaryDirectory() as tmp:
        spec = Path(tmp) / "inputs.txt"
        spec.write_bytes(STUDENT_CONTRACT if student else CONTRACT)
        policy = Path(tmp) / "program.json"
        policy.write_text(
            json.dumps(
                dict(
                    profile=profile,
                    **({"student": student} if student else {}),
                    steps=motion.write(Path(tmp)),
                    reference=reference_files(reference),
                ),
                sort_keys=True,
            )
        )
        pack_candidate(
            path,
            {
                **assets,
                spec.name: spec,
                policy.name: policy,
                "references.npz": Path(tmp) / "references.npz",
                "targets.json": reference / "targets.json",
            },
            runtime=STUDENT_RUNTIME if student else RUNTIME,
            entrypoint=policy.name,
            contract=spec.name,
            source_revision=source,
            requirements=RuntimeRequirements.installed(
                "dimos", "numpy", "scipy", "onnxruntime", "opencv-contrib-python"
            ),
        )


class Cameras:
    """Acquire synchronized optical and low-state inputs from the evaluator.

    The tracking code only receives measured arrays. It cannot read the
    simulated scene or ask for a different future.
    """

    def __init__(self, stack: ExitStack, loop: Loop) -> None:
        self.loop = loop
        plant = loop.env.plant
        device = next(
            p for p in plant.parts if isinstance(p, SimCameraModule) and p.config.sensor.depth
        )
        head = device.camera_config(device.config.renderer_name)
        left, right = (wrist_camera(loop.env, side) for side in ("left", "right"))
        self.ids = dict(head=head.frame_id, left=left.frame_id, right=right.frame_id)
        self.renderer = MujocoRenderer()
        stack.callback(self.renderer.close)
        self.renderer.load(plant.world, (head, left, right))
        self.intrinsics = np.array([head.fx, head.fy, head.cx, head.cy])
        self.mount = simulated_head_mount(head.frame_id)

    def start(self, assets: Path, support: float, student: Student | None = None) -> None:
        self.student = student
        self.tracker = Tracker(assets, self.intrinsics, self.mount, support)
        self.wrist_samples: list[list[float]] = []
        self.rim_samples: list[list[float]] = []
        self.frames: dict[str, list[Any]] = defaultdict(list)

    def observe(self, s: Segment) -> View:
        tick = self.loop.tick
        shot = camera(tick, s)
        frame = self.loop.backend.frame()
        stamp = wall_stamp(frame)
        assert stamp is not None
        self.tracker.body.read(*self.loop.low.read(frame, stamp))
        if (
            self.student is not None
            and s.hand is not None
            and tick in (s.start, s.ticks["move"] + 65)
        ):
            body = self.tracker.body
            self.frames["fk_ticks"].append(tick)
            self.frames["root"].append(body.root)
            self.frames["pelvis"].append(body.pelvis)
            self.frames["grip"].append(body.grips[s.hand])
            self.frames["orientation"].append(body.wrists[s.hand])
        if shot:
            frame_id = self.ids[shot]
            rgb, z = self.renderer.render(frame, (frame_id,))[frame_id]
            if shot == "head":
                self.tracker.head(rgb, z, opening=tick <= 310)
                if self.student is not None:
                    self.student.scene.observe(self.tracker, s, tick)
                    self.frames["head"].append(self.tracker.overhead)
                    self.frames["head_ticks"].append(tick)
                    self.frames["head_center"].append(self.tracker.center)
                self.rim_samples.append([tick, *self.tracker.tote, *self.tracker.rotation[:, 0]])
            else:
                image, state = self.tracker.wrist(rgb, s)
                if self.student is not None:
                    self.frames["wrist"].append(image)
                    self.frames["wrist_state"].append(state)
                    self.frames["wrist_ticks"].append(tick)
                    self.frames["wrist_bottles"].append(s.index)
                self.wrist_samples.append(
                    [
                        tick,
                        s.index,
                        *self.tracker.offset_mm,
                        *self.tracker.axis,
                        self.tracker.contact_logit,
                    ]
                )
        return self.tracker.view(tick, s)


def execute(
    inputs: Cameras,
    entrypoint: Path,
    name: str,
    start: dict[str, Any],
    out: Path,
    candidate: str,
    display: Callable[[], None] | None = None,
) -> dict[str, Any]:
    """Read the entire policy from a candidate. The scene and reset only belong to the evaluator."""
    motion = Program.read(entrypoint)
    loop = inputs.loop
    loop.reset(start)
    recipe = json.loads(entrypoint.read_bytes())
    student = Student(entrypoint.parent, recipe["student"]) if "student" in recipe else None
    inputs.start(entrypoint.parent, loop.env.settings.site.source.height, student)

    def follow(k: int) -> Follower:
        if student is not None and k in student.place:
            style = motion.actions[k]
            assert isinstance(style, Reach)
            return StudentFollower(motion.segments[k], loop.targets, style, student, inputs.tracker)
        return motion.follower(k, loop.targets)

    result = score(
        loop,
        motion.segments,
        motion.phase,
        follow,
        inputs.observe,
        out / f"{name}.npz",
        display,
    )
    result.update(
        case=name,
        candidate=candidate,
        method="camera",
        program=recipe["profile"],
        planning_s=0.0,
        planning_ticks=0,
        probes=0,
        prefix_exact=0,
    )
    if student is not None:
        # Save exactly what was used, before normalization. No second render.
        arrays: dict[str, Any] = {k: np.asarray(v) for k, v in inputs.frames.items()}
        np.savez_compressed(out / f"{name}.inputs.npz", **arrays)
        result["decisions"] = [asdict(d) for d in student.decisions]
    (out / f"{name}.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    np.savez_compressed(
        out / f"{name}.observations.npz",
        opening=inputs.tracker.positions,
        rim=inputs.rim_samples,
        wrist=inputs.wrist_samples,
    )
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    commands = parser.add_subparsers(dest="command", required=True)
    package = commands.add_parser("pack")
    package.add_argument("--revision", required=True)
    package.add_argument("--reaches", type=Path, help="JSON of fitted reaches by pick index")
    for name in ("start", "rim", "wrist"):
        package.add_argument("--" + name, type=Path, required=True)
    package.add_argument("--profile", nargs=7, type=int, default=[0] * 7)
    package.add_argument(
        "--insertions", type=Path, help="JSON map from zero-based pick to insertion parameters"
    )
    package.add_argument("--student", type=Path, nargs=2, metavar=("POLICY", "LAYOUT"))
    score = commands.add_parser("run")
    score.add_argument("--distilled", action="store_true")
    score.add_argument("--split", type=Path, required=True)
    score.add_argument("--case", nargs="+")
    score.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "pack":
        files = {f"{k}.onnx": getattr(args, k) for k in ("start", "rim", "wrist")}
        student = None
        if args.student:
            policy, files["layout.onnx"] = args.student
            student = json.loads(policy.read_bytes())
        reaches = json.loads(args.reaches.read_bytes()) if args.reaches else {}
        shapes = json.loads(args.insertions.read_bytes()) if args.insertions else {}
        pack(
            args.candidate,
            args.reference,
            args.revision,
            files,
            args.profile,
            {int(k): Insertion(**v) for k, v in shapes.items()},
            student,
            {int(k): Reach(**v) for k, v in reaches.items()},
        )
        print(digest(args.candidate))
        return
    args.output.mkdir(parents=True, exist_ok=True)
    rows = json.loads(args.split.read_bytes())
    with ExitStack() as stack:
        artifact = stack.enter_context(
            open_candidate(
                args.candidate,
                runtime=STUDENT_RUNTIME if args.distilled else RUNTIME,
                contract=STUDENT_CONTRACT if args.distilled else CONTRACT,
            )
        )
        cameras = Cameras(stack, Loop(stack, args.reference, recording=artifact.root))
        sha = digest(args.candidate)
        for name in args.case or rows:
            result = execute(cameras, artifact.entrypoint, name, rows[name], args.output, sha)
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
