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


"""Build insertion and withdrawal supervision from recorded DimOS rollouts.

Group identical resets before matching. Only training-fold placements that remained
in the tote after withdrawal can supply demonstrations. All annotations stay offline.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from typing import Any

from motion_teacher import locations, measured_cell
import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
from train_scene import inside_tote

from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.robot.unitree.g1.pickup_observation import Float
from dimos.robot.unitree.g1.visual_motion import PHASES, SCALE

STROKE = Dex1Calibration()
STEPS = PHASES[4:]


@dataclass
class Placement:
    group: str
    signature: str
    hand: int
    cell: Float
    phase: NDArray[np.str_]
    progress: Float
    state: Float
    retained: bool
    seated: bool
    opened: bool
    observations: dict[str, Any]

    @property
    def validation(self) -> bool:
        return int(self.group[:8], 16) % 5 == 0


def placements(path: Path, joints: NDArray[np.int64]) -> Iterator[Placement]:
    config = json.loads((path / "reset.json").read_text())["config"]
    size = np.array(config["site"]["tote_m"])
    group = hashlib.sha256((path / "initial.npy").read_bytes()).hexdigest()
    stages = [json.loads(row) for row in (path / "stages.jsonl").read_text().splitlines()]
    with np.load(path / "trajectory.npz") as tape:
        phase, q, loads = tape["phase"], tape["qpos"], tape["loads"].astype(float)
    with np.load(path / "continuous.npz") as tape:
        ticks = tape["inference"]
        sensor = {key: tape[key] for key in ("image", "history", "phase")}
    changes = np.r_[0, np.flatnonzero(phase[1:] != phase[:-1]) + 1, len(q)]
    starts = [i for i, row in enumerate(stages) if row["phase"] == "over"]
    for start, stop in zip(starts, [*starts[1:], len(stages)], strict=True):
        times = {stages[k]["phase"]: (changes[k], changes[k + 1]) for k in range(start, stop)}
        if not all(name in times for name in STEPS):
            continue
        first = changes[start]
        end = times["retract"][1]
        rows = (ticks >= times["move"][0]) & (ticks < end)
        names = sensor["phase"][rows]
        # The separate side pickup skill records no upright camera requests.
        if not all(name in names for name in STEPS):
            continue
        sample = ticks[rows]
        progress = np.array(
            [
                (t - times[name][0]) / (times[name][1] - times[name][0])
                for name, t in zip(names, sample, strict=True)
            ]
        )
        stage = stages[start]
        hand = stage["arm"]
        source = np.array(stage["bottle"])
        item = int(np.linalg.norm(loads[first, 1:, :2] - source[:2], axis=1).argmin()) + 1
        bottle, tote = loads[sample, item], loads[sample, 0]
        cell = measured_cell(
            source, np.array(stage["slot"]), hand, loads[first, item], loads[first, 0]
        )
        base = bottle[:, :3] - locations(tote, cell)
        up = Rotation.from_quat(bottle[:, 3:], scalar_first=True).as_matrix()[:, :, 2]
        wrist = sensor["history"][rows, -1, 19:22] / 5
        # The two sliding finger joints for each hand share one motor.
        fingers = q[sample][:, joints[hand]].mean(axis=1)
        shaft = np.asarray([STROKE.motor_position(position) for position in fingers])
        aperture = (shaft - STROKE.command_closed_rad) / (
            STROKE.command_open_rad - STROKE.command_closed_rad
        )
        seated, opened, retained = [
            bool(inside_tote(loads[times[name][1] - 1], size)[item - 1])
            for name in ("set", "release", "retract")
        ]
        yield Placement(
            group,
            hashlib.sha256(q[first:end].tobytes()).hexdigest(),
            hand,
            cell,
            names,
            progress,
            np.column_stack((base, up, wrist, aperture)),
            retained,
            seated,
            opened,
            {"tick": sample, "image": sensor["image"][rows], "history": sensor["history"][rows]},
        )


def align(example: Placement, demo: Placement) -> Float:
    """Compare corresponding moments even when the skill durations differ."""
    aligned = np.empty_like(example.state)
    for name in STEPS:
        src = demo.phase == name
        dst = example.phase == name
        aligned[dst] = np.column_stack(
            [
                np.interp(example.progress[dst], demo.progress[src], column)
                for column in demo.state[src].T
            ]
        )
    return aligned


def correction(example: Placement, target: Float, gain: float) -> Float:
    """Guide the held base into the pocket, then guide the departing fingers.

    Use the error at the start of insertion to anticipate it during transport.
    Once the object is free, compare wrist paths and opening instead of trying
    to steer a falling bottle via an empty gripper.
    """
    now = example.state
    delta = np.zeros((len(now), len(SCALE)))
    if example.retained:
        return delta
    error = target - now
    tilt = np.cross(now[:, 3:6], target[:, 3:6])[:, :2]
    phase, u = example.phase, example.progress
    move, insert, opening, clear, retract = (phase == name for name in STEPS)
    start, finish = np.flatnonzero(insert)[[0, -1]]
    delta[move, :2] = u[move, None] * error[start, :2]
    delta[move, 3:5] = u[move, None] * tilt[start]
    delta[insert, :3] = error[insert, :3]
    delta[insert, 3:5] = tilt[insert]
    delta[opening, :5] = (1 - u[opening, None]) * delta[finish, :5]
    delta[opening, :3] += u[opening, None] * error[opening, 6:9]
    delta[clear, :3] = error[clear, 6:9]
    delta[opening | clear, 6] = error[opening | clear, 9]
    delta[retract, :3] = (1 - u[retract, None]) * error[retract, 6:9]
    return np.asarray(np.tanh(delta / (gain * SCALE)), dtype=float)


def collect(manifest: Path, out: Path, gain: float, model: Path) -> None:
    plant = mj.MjModel.from_binary_path(str(model))
    joints = np.array(
        [plant.joint(f"{name}_joint").qposadr[0] for name in DEX1_PADS], dtype=np.int64
    ).reshape(2, 2)
    episodes: dict[str, Placement] = {}
    for path in manifest.read_text().splitlines():
        for example in placements(Path(path), joints):
            episodes[example.signature] = example
    bank = [ex for ex in episodes.values() if ex.retained and not ex.validation]
    out.mkdir(parents=True, exist_ok=True)
    records = []
    for ex in episodes.values():
        command = np.zeros((len(ex.state), len(SCALE)))
        if not ex.retained:
            peers = [d for d in bank if d.hand == ex.hand]
            distance = np.array([np.linalg.norm(d.cell - ex.cell) for d in peers])
            reference = np.median(
                [
                    align(ex, d)
                    for d, dist in zip(peers, distance, strict=True)
                    if dist == distance.min()
                ],
                axis=0,
            )
            command = correction(ex, reference, gain)
        records.append(
            dict(
                group=ex.group,
                signature=ex.signature,
                validation=ex.validation,
                hand=ex.hand,
                seated=ex.seated,
                opened=ex.opened,
                retained=ex.retained,
            )
        )
        np.savez(
            out / f"{ex.signature}.npz",
            **ex.observations,
            privileged=ex.state.astype(np.float32),
            target=command.astype(np.float32),
        )
    (out / "index.json").write_text(json.dumps(records, indent=2))
    for valid in (False, True):
        split = [ex for ex in episodes.values() if ex.validation == valid]
        print(
            "validation" if valid else "train",
            len(split),
            "failed",
            sum(not ex.retained for ex in split),
            "frames",
            sum(len(ex.state) for ex in split),
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--gain", type=float, required=True)
    parser.add_argument("--model", type=Path, required=True)
    args = parser.parse_args()
    collect(args.manifest, args.out, args.gain, args.model)
