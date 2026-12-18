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


"""Re-render the active wrist from development rollouts on the original sensor clock."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import cv2
import mujoco
import numpy as np
from wrist_render import wrist_replay

from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE
from dimos.robot.unitree.g1.pickup_observation import STRIDE


def collect(root: Path, manifest: Path, output: Path) -> None:
    output.mkdir(exist_ok=True, parents=True)
    with wrist_replay(root) as replay:
        backend = replay.view.backend
        for line in manifest.read_text().splitlines():
            started = time.monotonic()
            path = Path(line)
            dest = output / f"{path.parent.name}-{path.name}.npz"
            with np.load(path / "trajectory.npz") as trace:
                phase, q = trace["phase"], trace["qpos"]
            stages = [json.loads(row) for row in (path / "stages.jsonl").read_text().splitlines()]
            changes = np.flatnonzero(np.r_[True, phase[1:] != phase[:-1]])
            ticks = []
            hands = []
            images = []
            for t in range(0, len(q), STRIDE):
                if phase[t] not in (
                    "over",
                    "lower",
                    "close",
                    "lift",
                    "move",
                    "set",
                    "release",
                    "clear",
                    "retract",
                ):
                    continue
                i = changes.searchsorted(t, side="right") - 1
                stage = stages[i]
                assert stage["phase"] == phase[t]
                hand = stage["arm"]
                if hand is None or stage["bottle"] is None:
                    continue
                camera = replay.cameras[hand].frame_id
                backend.data.qpos[:] = q[t]
                backend.data.time = t / CONTROL_RATE
                mujoco.mj_forward(backend.model, backend.data)
                rgb, _ = replay.renderer.render(backend.frame(), (camera,))[camera]
                small = cv2.resize(rgb, (80, 60), interpolation=cv2.INTER_AREA)
                images.append(small)
                hands.append(hand)
                ticks.append(t)
            np.savez_compressed(dest, rgb=np.asarray(images), tick=ticks, hand=hands)
            print(dest.name, len(images), round(time.monotonic() - started, 2), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    collect(args.root, args.manifest, args.output)
