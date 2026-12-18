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


"""Generate examples for eye-in-hand alignment from archived stepped runs.

Perturb the source bottle before contact, re-render the mounted camera, then
supervise its location relative to the fingers. Simulator state never enters
the deployed visual model. Split by trajectory before making augmented views.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
from wrist_render import wrist_replay


def collect(
    root: Path, traces: list[Path], out: Path, *, seed: int = 4506, repeats: int = 4
) -> None:
    rng = np.random.default_rng(seed)
    images: list[NDArray[np.uint8]] = []
    states: list[NDArray[np.float64]] = []
    offsets, sources = [], []
    with wrist_replay(root) as replay:
        view = replay.view
        model = view.backend.model
        start = model.jnt_qposadr[model.body_jntadr[view.bottle]]
        for number, path in enumerate(traces):
            with np.load(path) as trace:
                ticks = np.flatnonzero(trace["phase"] == "lower")[::9]
                ticks = np.concatenate((ticks, np.flatnonzero(trace["phase"] == "close")[:32:8]))
                if not len(ticks):
                    continue
                q = np.repeat(trace["qpos"][ticks], repeats, axis=0)
            q[:, start : start + 2] += rng.uniform(-0.027, 0.027, (len(q), 2))
            for i in range(0, len(q), 16):
                batch = replay.render(q, np.arange(i, min(i + 16, len(q))))
                turn = Rotation.from_quat(batch["wrist_true_wxyz"], scalar_first=True)
                center = batch["wrist_true_m"] + turn.apply([0.154, 0, 0])
                error = batch["wrist_object_m"] - center
                rpy = turn.as_euler("xyz")
                horizontal = Rotation.from_euler("z", rpy[:, 2:3])
                offsets.extend(horizontal.inv().apply(error)[:, :2] * 100)
                states.extend(
                    np.column_stack(
                        (
                            rpy[:, 0] * 10,
                            (rpy[:, 1] - np.deg2rad(33)) * 10,
                            (center[:, 2] - 0.725 - 0.093) * 10,
                        )
                    )
                )
                images.extend(
                    np.asarray(
                        cv2.resize(frame, (80, 60), interpolation=cv2.INTER_AREA), dtype=np.uint8
                    )
                    for frame in batch["wrist_rgb"]
                )
                sources.extend([number] * len(turn))
            print(path.name, len(images), flush=True)
            np.savez(
                out,
                rgb=np.asarray(images),
                state=np.asarray(states, dtype="f"),
                target=np.asarray(offsets, dtype="f"),
                source=np.asarray(sources),
                paths=[p.name for p in traces],
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--repeats", type=int, default=4)
    args = parser.parse_args()
    collect(args.root, args.traces, args.output, repeats=args.repeats)
