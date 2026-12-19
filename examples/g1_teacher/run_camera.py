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
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from delivery_motion import Pinch, Reach, Segment, View
from delivery_teacher import Choice, Teacher, options
from delivery_vision import Tracker, camera
import numpy as np
from run_delivery import run
from sonic_branch import Loop
from wrist_render import wrist_camera

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.robot.unitree.g1.onboard_workspace import simulated_head_mount
from dimos.sim2.projection import wall_stamp
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer

RUNTIME = "examples.g1_teacher.camera.v1"
CONTRACT = (
    b"50 Hz measured G1 encoder and pelvis IMU. Two planted feet. "
    b"Registered torso RGB-D with optical depth in meters and calibrated table height. "
    b"Active left/right Dex1 128x96 RGB, gravity in wrist frame, one-hot pick index. "
    b"Head logits at stride 4 on 224x320 RGB+height, 3.2 mm per pixel, X rows Y columns. "
    b"Six ordered bases then four corners for start, four corners for rim. "
    b"Wrist output base from pivot in mm, up vector, bilateral contact logit. "
    b"BodyTarget positions in meters and WXYZ relative to pelvis, normalized openings."
)


def reference_files(root: Path) -> dict[str, str]:
    """Bind the candidate to its public motion inputs and retired reference labels."""
    return {f: digest(root / f) for f in ("targets.json", "trace.npz", "stages.jsonl")}


def pack(
    path: Path, reference: Path, source: str, assets: dict[str, Path], profile: list[int]
) -> None:
    actions = [asdict(stage[j]) for j, stage in zip(profile, options(), strict=True)]
    with TemporaryDirectory() as tmp:
        spec = Path(tmp) / "inputs.txt"
        spec.write_bytes(CONTRACT)
        policy = Path(tmp) / "program.json"
        policy.write_text(
            json.dumps(
                dict(profile=profile, actions=actions, reference=reference_files(reference)),
                sort_keys=True,
            )
        )
        pack_candidate(
            path,
            {**assets, spec.name: spec, policy.name: policy},
            runtime=RUNTIME,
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

    def start(self, assets: Path, support: float) -> None:
        self.tracker = Tracker(assets, self.intrinsics, self.mount, support)
        self.wrist_samples: list[list[float]] = []
        self.rim_samples: list[list[float]] = []

    def observe(self, s: Segment) -> View:
        tick = self.loop.tick
        shot = camera(tick, s)
        frame = self.loop.backend.frame()
        stamp = wall_stamp(frame)
        assert stamp is not None
        self.tracker.body.read(*self.loop.low.read(frame, stamp))
        if shot:
            frame_id = self.ids[shot]
            rgb, z = self.renderer.render(frame, (frame_id,))[frame_id]
            if shot == "head":
                self.tracker.head(rgb, z, opening=tick <= 310)
                self.rim_samples.append([tick, *self.tracker.tote, *self.tracker.rotation[:, 0]])
            else:
                self.tracker.wrist(rgb, s)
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
    teacher: Teacher,
    inputs: Cameras,
    assets: Path,
    policy: dict[str, Any],
    name: str,
    start: dict[str, Any],
    out: Path,
) -> dict[str, Any]:
    """One sensor pass and the same independent contact audit as the teacher."""
    poses = policy["actions"]
    menu: list[list[Choice]] = [[Reach(**r)] for r in poses[:-1]]
    menu.append([Pinch(**poses[-1])])
    inputs.start(assets, teacher.loop.env.settings.site.source.height)
    result = run(
        teacher, name, start, out, method="camera", budget=0, actions=menu, observer=inputs.observe
    )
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
    for name in ("start", "rim", "wrist"):
        package.add_argument("--" + name, type=Path, required=True)
    package.add_argument("--profile", nargs=7, type=int, default=[0] * 7)
    score = commands.add_parser("run")
    score.add_argument("--split", type=Path, required=True)
    score.add_argument("--case", nargs="+")
    score.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "pack":
        files = {f"{k}.onnx": getattr(args, k) for k in ("start", "rim", "wrist")}
        pack(args.candidate, args.reference, args.revision, files, args.profile)
        print(digest(args.candidate))
        return
    args.output.mkdir(parents=True, exist_ok=True)
    rows = json.loads(args.split.read_bytes())
    with ExitStack() as stack:
        artifact = stack.enter_context(
            open_candidate(args.candidate, runtime=RUNTIME, contract=CONTRACT)
        )
        program = json.loads(artifact.entrypoint.read_bytes())
        if program["reference"] != reference_files(args.reference):
            raise ValueError("This candidate was fitted to a different motion reference")
        teacher = Teacher(Loop(stack, args.reference), args.reference)
        cameras = Cameras(stack, teacher.loop)
        for name in args.case or rows:
            result = execute(
                teacher, cameras, artifact.root, program, name, rows[name], args.output
            )
            result.update(candidate=digest(args.candidate), program=program["profile"])
            (args.output / f"{name}.json").write_text(
                json.dumps(result, indent=2, allow_nan=False) + "\n"
            )
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
