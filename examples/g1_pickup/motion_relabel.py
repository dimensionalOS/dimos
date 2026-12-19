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

"""Query the same privileged wrist teacher on fixed and on-policy episodes.

The reference actor is frozen across rounds. Its command supplies the channels
the teacher leaves unchanged. The recorded student action is a separate field.
Only demonstrations are labeled here. Neither the solver nor the reference
actor is needed when running the resulting student.
"""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from typing import Any

from motion_teacher import examples
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort

from dimos.autoresearch.artifact import digest
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.pickup_observation import Float


def withdrawal(phase: NDArray[np.str_], privileged: Float, reference: Float) -> Float:
    """Track a higher pinch on exit in the same normalized Z channel as the actor.

    The first Z error is measured at the 94 mm grasp point and the second
    measures bottle-base height above the selected tote slot. Their sum
    cancels bottle motion, even on a missed grasp or a tilted pump.
    """
    target = reference.copy()
    leaving = (phase == "clear") | (phase == "retract")
    height = privileged[leaving, 11] * 0.25 + privileged[leaving, 2] * 0.05
    target[leaving, 2] = np.tanh((0.23 - height) / 0.040)
    return target


def relabel(rows: dict[str, Any], actor: ort.InferenceSession) -> None:
    """Query the reference on the actual observations at each student visit."""
    reference = np.asarray(
        [
            actor.run(["action"], {"depth": image[None], "history": history[None]})[0][0]
            for image, history in zip(rows["image"], rows["history"], strict=True)
        ],
        dtype=np.float64,
    )
    rows["reference"] = reference
    rows["command"] = withdrawal(rows["phase"], rows["privileged"], reference)


def collect(source: Path, output: Path, reference: Path, office: Path | None) -> None:
    """Process either previous training episodes or a fresh batch of stepped trials."""
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    actor = ort.InferenceSession(
        str(reference), sess_options=options, providers=["CPUExecutionProvider"]
    )
    output.mkdir(parents=True)
    records: list[dict[str, Any]] = []
    if office is None:
        files = sorted(source.glob("*.npz"))
    else:
        site = json.loads(office.read_text())["site"]
        mark = np.array([*site["mark_xy_m"], 0.0])
        kin = KeypointKinematics()
        files = sorted(source.glob("*/result.json"))
    for path in files:
        if office is None:
            with np.load(path) as old:
                rows = {name: old[name] for name in old.files}
            count = len(rows["tick"])
            name = path.name
        else:
            trial = path.parent
            inputs = trial / "continuous.npz"
            with np.load(inputs) as packet:
                count = len(packet["inference"]) if "inference" in packet else 0
            name = trial.name + ".npz"
            if count == 0:
                records.append(dict(name=name, queries=0, labeled=0))
                continue
            rows = examples(trial, inputs, mark, site["tote_m"][2], kin)
            with np.load(trial / "trajectory.npz") as trace:
                rows["group"] = np.asarray(hashlib.sha256(trace["qpos"][0].tobytes()).hexdigest())
        rows["geometry_command"] = rows.pop("command")
        relabel(rows, actor)
        np.savez_compressed(output / name, **rows)
        records.append(
            dict(
                name=name,
                source_sha256=digest(path),
                sha256=digest(output / name),
                queries=count,
                labeled=len(rows["tick"]),
                phases=dict(Counter(rows["phase"].tolist())),
                hands=np.bincount(rows["hand"], minlength=2).tolist(),
                group=str(rows["group"]),
            )
        )
    manifest = dict(reference=digest(reference), source=str(source), episodes=records)
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(output.name, len(records), "episodes,", sum(r["labeled"] for r in records), "labels")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument(
        "--office", type=Path, help="For a folder of delivery trials, supply office.json"
    )
    args = parser.parse_args()
    collect(args.source, args.output, args.reference, args.office)
