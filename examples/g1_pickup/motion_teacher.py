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


"""Supervise the complete reach from recorded sensor packets and post-trial geometry.

The camera branch never sees qpos, contact, success, future ticks or object poses.
The teacher uses the recorded entry, first rim crossing and release height
to anticipate errors before placing the object. Repeated simulator resets stay together.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS, UPPER_BODY_ONNX_INDICES
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.packing import _COLUMN_M, _CROSS_INSERT, _INSERT, _ROW_M
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Tensor
from dimos.robot.unitree.g1.visual_motion import HISTORY, PHASES, SCALE, context, view

CELLS = np.array([[x, y, 0.0] for x in (-_COLUMN_M, _COLUMN_M) for y in (-_ROW_M, 0.0, _ROW_M)])
ENCODERS = np.r_[34:40, 28:34, 7:10, 19:26, 10:17]


def measured_cell(source: Float, slot: Float, hand: int, bottle: Float, tote: Float) -> Float:
    """Recover the chosen cavity in tote axes from the historical grasp anchor."""
    anchor = _CROSS_INSERT if hand else _INSERT
    offset = anchor - np.array([-_COLUMN_M if hand else _COLUMN_M, -_ROW_M, anchor[2]])
    turn = Rotation.from_quat(tote[3:], scalar_first=True) * Rotation.from_euler("z", -np.pi / 2)
    point = turn.inv().apply(slot - source + bottle[:3] - tote[:3]) - offset
    return np.asarray(
        CELLS[np.argmin(np.linalg.norm(CELLS[:, :2] - point[:2], axis=1))], dtype=np.float64
    )


def locations(tote: Float, cell: Float) -> Float:
    yaw = Rotation.from_quat(tote[:, 3:], scalar_first=True) * Rotation.from_euler("z", -np.pi / 2)
    return np.asarray(yaw.apply(cell) + tote[:, :3], dtype=float)


def response_input(
    kin: KeypointKinematics, hand: int, q: Float, wire: Float, tip: Float, wrist: Rotation
) -> Float:
    """Summarize post-IK targets over the exposure interval in teacher units.

    Use the measured pelvis at the start for both FK calls. The log lacks
    jaw demands, so jaw separation is context, not a counterfactual action.
    """
    joints = q[ENCODERS].copy()
    joints[ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]] = wire.mean(axis=0)
    goal = kin.world(joints, q[:3], q[3:7])
    commanded = Rotation.from_quat(goal.orientations[4 + hand], scalar_first=True)
    center = goal.positions[4 + hand] + commanded.apply([GRIP_PIVOT_M, 0, 0])
    roll, pitch, _ = (commanded * wrist.inv()).as_rotvec()
    offset = np.r_[center - tip, roll, pitch, joints[14] - q[9]] / SCALE[:6]
    # The archived plant stores right then left. The action interface is left then right.
    fingers = (26, 17)[hand]
    return np.asarray(np.r_[offset, q[fingers : fingers + 2].mean() / 0.0229], dtype=float)


def teacher(
    kin: KeypointKinematics,
    hand: int,
    sample: int,
    phase: str,
    start: int,
    stops: dict[str, int],
    q: Float,
    wire: Float,
    bottle: Float,
    goal: Float,
    cell: Float,
    source: Float,
    height: float,
) -> tuple[Float, Float, Float]:
    """A pinch-centred correction in the worktop frame with offline lookahead."""
    current = q[sample]
    pose = kin.world(current[ENCODERS], current[:3], current[3:7])
    wrist = Rotation.from_quat(pose.orientations[4 + hand], scalar_first=True)
    tip = pose.positions[4 + hand] + wrist.apply([GRIP_PIVOT_M, 0, 0])
    obj = bottle[sample]
    axis = Rotation.from_quat(obj[3:], scalar_first=True).apply([0.0, 0.0, 1.0])
    tip_error = tip - obj[:3] - [0.010, 0, 0.094]
    insertion = goal[sample] - obj[:3]
    inputs = np.r_[
        tip_error / 0.05, insertion / 0.15, axis, cell[:2] / 0.08, (obj[2] - goal[sample, 2]) / 0.25
    ]
    cmd = np.zeros(7)
    t = min(1.0, (sample + STRIDE - start) / max(1, stops[phase] - start))
    far = source[0] < goal[sample, 0] - cell[0]
    near_wall = cell[0] > 0
    if phase in ("over", "lower", "close"):
        # Follow the approach until the fingers reach the top of the pump.
        if phase == "over":
            proximity = t**3
        else:
            proximity = 1.0
        cmd[:2] = -proximity * tip_error[:2]
        cmd[2] = -min(0.0, tip_error[2]) if phase != "over" else 0.0
        if phase == "over":
            cmd[:2] *= 0.25
        if phase == "close":
            cmd[:3] *= 1.0 - t
        if phase in ("over", "lower"):
            cmd[6] = -proximity * max(0.0, 0.10 - float(np.linalg.norm(tip_error[:2])))
    if phase in ("lift", "move", "set", "release", "clear"):
        # Correct the orientation around the pinch. Account for the induced
        # base displacement so that the two objectives work together.
        weight = {"lift": t, "move": 1.0, "set": 1.0, "release": 1.0 - t, "clear": 0.0}[phase]
        rotation = np.cross(axis, [0.0, 0.0, 1.0])
        cmd[3:5] = weight * rotation[:2]
        cmd[5] = (
            weight * np.arctan2(goal[sample, 0] - tip[0], 0.45) * 0.15 if phase == "set" else 0.0
        )
        if phase in ("move", "set", "release", "clear") and "set" in stops:
            # At the rim the error is still actionable. A final settled base
            # after an impact would teach the student to chase a loose bottle.
            entry = stops["move"]
            interval = np.arange(entry, stops["set"])
            z = bottle[interval, 2] - goal[interval, 2]
            below = np.flatnonzero(z <= height)
            rim = interval[below[0] if below.size else np.argmin(z)]
            preview = min(rim, max(entry, sample + STRIDE))
            target = goal[preview] - bottle[preview, :3]
            up = Rotation.from_quat(bottle[preview, 3:], scalar_first=True).apply([0.0, 0.0, 1.0])
            # Levelling the bottle about the grasp moves its foot ~94 mm * sin(tilt).
            target[:2] -= 0.094 * up[:2]
            scale = {"move": t * t, "set": 1.0, "release": 1.0, "clear": 1.0 - t}[phase]
            cmd[:2] = target[:2] * scale
            # Raise a low crossing and recover the seating height on descent.
            clearance = height + 0.075
            cmd[2] = max(0.0, clearance - (bottle[entry, 2] - goal[entry, 2])) * scale
            if phase == "set":
                cmd[2] = cmd[2] * (1.0 - t) + t * (0.09 if near_wall else 0.035) - t * z[-1]
            if phase == "release":
                cmd[2] = (0.09 if near_wall else 0.035) - z[-1]
                cmd[6] = -((1.0 - t) ** 2) * max(
                    0.0, 0.38 - 3.0 * float(np.linalg.norm(target[:2]))
                )
        if not far:
            cmd[:3] *= 0.5
    # Insertion and grip positioning have different characteristic scales.
    # This is the teacher's soft action parameterization, never a deployment check.
    drive = response_input(kin, hand, current, wire[sample : sample + STRIDE], tip, wrist)
    return np.asarray(inputs), np.tanh(cmd / SCALE), drive


def examples(
    path: Path, images: Path, mark: Float, height: float, kin: KeypointKinematics
) -> dict[str, Any]:
    """Join rendered RGB or MotionTrace queries to the 50 Hz trial at inference time.

    A recorded query already contains the actor's normalized crop and history.
    Capture can precede inference, especially on the first update after a miss.
    """
    with np.load(path / "trajectory.npz") as trace:
        ph, q, loads = trace["phase"], trace["qpos"].astype(float), trace["loads"].astype(float)
    with np.load(images) as rows, np.load(path / "motion.npz") as m:
        wire = m["wire"].astype(float)
        hands = rows["hand"]
        recorded = "inference" in rows
        if recorded:
            ticks = rows["inference"]
            assert np.array_equal(rows["phase"], ph[ticks])
            frames = rows["image"]
            histories = rows["history"]
            captures = rows["capture"]
            actions = rows["action"]
        else:
            ticks = rows["tick"]
            rgb = rows["rgb"]
            actual = m["hand"] * [-1.0, -1.0, 1.0] + mark
            reference = m["target"] * [-1.0, -1.0, 1.0] + mark
    stages = [json.loads(line) for line in (path / "stages.jsonl").read_text().splitlines()]
    steps = np.r_[np.flatnonzero(np.r_[True, ph[1:] != ph[:-1]]), len(ph)]
    history: list[Tensor] = []
    records = []
    attempt = 0
    current = -1
    for j, tick in enumerate(ticks):
        i = steps.searchsorted(tick, side="right") - 1
        phase = ph[tick]
        if i != current and phase == "over":
            history = []
            attempt += 1
            r = stages[i]
            hand = int(r["arm"])
            source = np.array(r["bottle"])
            slot = np.array(r["slot"])
            before = loads[tick]
            index = 1 + int(np.argmin(np.linalg.norm(before[1:, :2] - source[:2], axis=1)))
            bottle = loads[:, index]
            cell = measured_cell(source, slot, hand, bottle[tick], before[0])
            goal = locations(loads[:, 0], cell)
            stops = {}
            for n in range(i, len(stages)):
                stage = stages[n]["phase"]
                # Recovery opens without an actor query, then clears with the same hand.
                if recorded and stage == "open":
                    continue
                if stage not in PHASES or (n > i and stage == "over"):
                    break
                stops[stage] = int(steps[n + 1])
        current = i
        if not attempt or phase not in stops:
            continue
        assert hands[j] == hand and phase == stages[i]["phase"]
        if recorded:
            observation = dict(
                image=frames[j],
                history=histories[j],
                capture=captures[j],
                recorded_action=actions[j],
            )
        else:
            state = context(
                phase,
                hand,
                actual[tick, 0],
                actual[tick, 4 + hand],
                reference[tick, 4 + hand],
                source,
                slot,
            )
            if not history:
                history = [state] * (HISTORY - 1)
            history.append(state)
            observation = dict(image=view(rgb[j]), history=np.stack(history[-HISTORY:]))
        privileged, command, drive = teacher(
            kin,
            hand,
            int(tick),
            phase,
            steps[i],
            stops,
            q,
            wire,
            bottle,
            goal,
            cell,
            source,
            height,
        )
        records.append(
            dict(
                **observation,
                privileged=privileged,
                command=command,
                drive=drive,
                hand=hand,
                phase=phase,
                attempt=attempt,
                tick=tick,
            )
        )
    return {key: np.asarray([row[key] for row in records]) for key in records[0]}


def collect(manifest: Path, frames: Path, office: Path, output: Path) -> None:
    site = json.loads(office.read_text())["site"]
    mark = np.array([*site["mark_xy_m"], 0])
    kin = KeypointKinematics()
    output.mkdir(exist_ok=True, parents=True)
    for line in manifest.read_text().splitlines():
        p = Path(line)
        name = f"{p.parent.name}-{p.name}.npz"
        images = frames / name
        if not images.exists() or (output / name).exists():
            continue
        rows = examples(p, images, mark, site["tote_m"][2], kin)
        # Group any exact repeated start together for the diagnostic split.
        with np.load(p / "trajectory.npz") as trace:
            group = hashlib.sha256(trace["qpos"][0].tobytes()).hexdigest()
        np.savez_compressed(output / name, **rows, group=group)
        print(name, len(rows["command"]), group[:10], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("manifest", "frames", "office", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    collect(args.manifest, args.frames, args.office, args.out)
