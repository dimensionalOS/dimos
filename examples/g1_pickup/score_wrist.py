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

"""Score frozen wrist actors on unperturbed trajectories using the shipped inference path."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.wrist_policy import WristPolicy


def metrics(error: NDArray[np.float64]) -> dict[str, Any]:
    radius = np.linalg.norm(error, axis=1)
    return dict(
        frames=len(error),
        mae_mm=np.abs(error).mean(0).round(3).tolist(),
        mean_mm=float(radius.mean()),
        median_mm=float(np.median(radius)),
        p95_mm=float(np.percentile(radius, 95)),
    )


def evaluate(path: Path, model: Path) -> dict[str, Any]:
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    actor = WristPolicy(model, options)
    with np.load(path) as a:
        mask = a["split"][a["source"]] != "train"
        rgb = a["rgb"][mask]
        rpy = a["rpy"][mask]
        target = a["target"][mask]
        hand = a["hand"][mask]
        phase = a["phase"][mask]
        source = a["paths"][a["source"][mask]]
        chamber = a["chamber"][mask]
    yaw = Rotation.from_euler("z", rpy[:, 2:3])
    truth = yaw.apply(np.c_[target, np.zeros(len(target))])[:, :2] * 10
    estimates = []
    for i, angle in enumerate(rpy):
        side = int(hand[i])
        actor.observe(rgb[i], float(i), side)
        estimates.append(actor.displacement(Rotation.from_euler("xyz", angle), side))
    error = np.stack(estimates) * 1000 - truth
    groups = {}
    traces = []
    for h, name in enumerate(("left", "right")):
        for step in np.unique(phase[hand == h]):
            group = (hand == h) & (phase == step)
            groups[f"{name}-{step}"] = metrics(error[group])
            for src, obj in sorted(
                set(zip(source[group].tolist(), chamber[group].tolist(), strict=True))
            ):
                idx = group & (source == src) & (chamber == obj)
                traces.append(
                    dict(path=src, target=obj, hand=name, phase=step, **metrics(error[idx]))
                )
    return dict(
        model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        aggregate=metrics(error),
        by_hand=groups,
        by_trace=traces,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("examples", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("models", type=Path, nargs="+")
    args = p.parse_args()
    report = {str(m): evaluate(args.examples, m) for m in args.models}
    args.output.write_text(json.dumps(report, indent=2))
