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

"""Relabel recorded sensor requests by replaying the active finger collision geometry.

Only the offline teacher has access to the plant and to future observations.
The imitation targets are changes to the existing policy in its action units.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from clearance import FingerClearance
from motion_teacher import locations, measured_cell
import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.evals.environments.g1_packing import PackingEnvironment
from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.packing_score import PackingBodies
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.robot.unitree.g1.pickup_observation import STRIDE
from dimos.robot.unitree.g1.visual_motion import SCALE

Array = NDArray[np.float64]
DEX = Dex1Calibration()
TRAVEL = DEX.finger_position(DEX.command_open_rad) - DEX.finger_position(DEX.command_closed_rad)


def avoid(gaps: Array, jacobian: Array, nominal: Array, scale: Array, margin: float) -> Array:
    """Minimize a smooth clearance penalty around a requested displacement.

    One row per sampled obstacle and finger. Work in units of one policy
    correction so jaw travel and spatial displacements share a metric.
    """
    design = jacobian * scale / margin
    base = nominal / scale
    slack = gaps / margin - 1
    value = base.copy()
    # Four short descent steps on a local squared hinge surrogate. The
    # Frobenius norm bounds curvature. Clear pairs contribute no gradient.
    step = 1 / (1 + np.sum(design * design))
    for _ in range(12):
        violation = np.minimum(slack + design @ value, 0)
        value -= step * (value - base + design.T @ violation)
    return value * scale


def preview(phase: str, progress: float, pickup: Array, insertion: Array, tilt: Array) -> Array:
    """Blend the approach, grasp, seated base and vertical escape objectives."""
    u = np.zeros(7)
    if phase in ("lower", "close"):
        weight = progress**2 if phase == "lower" else 1 - progress
        u[:3] = pickup * weight
    if phase in ("move", "set", "release", "clear"):
        weight = {"move": progress**2, "set": 1.0, "release": 1.0 - progress, "clear": 0.0}[phase]
        u[:3] = insertion * weight
        u[3:5] = tilt * weight
        if phase == "move":
            u[2] = 0
        if phase == "set":
            u[2] *= progress
    return u


def relabel(
    folder: Path, probe: FingerClearance, data: mj.MjData, pads: NDArray[np.int64], rim: float
) -> list[dict[str, Any]]:
    with np.load(folder / "trajectory.npz") as tape:
        ph = tape["phase"]
        q = tape["qpos"]
        loads = tape["loads"].astype(float)
    with np.load(folder / "continuous.npz") as log:
        trace = {k: log[k] for k in ("phase", "hand", "image", "history", "inference", "action")}
    stages = [json.loads(line) for line in (folder / "stages.jsonl").read_text().splitlines()]
    steps = np.r_[np.flatnonzero(np.r_[True, ph[1:] != ph[:-1]]), len(ph)]
    assert len(steps) == len(stages) + 1
    assert np.array_equal(ph[trace["inference"]], trace["phase"])
    far = np.argsort(loads[0, 1:, 0])[:2] + 1
    starts = [i for i, s in enumerate(stages) if s["phase"] == "over"]
    result = []
    for begin, finish in zip(starts, [*starts[1:], len(stages)], strict=True):
        first, last = steps[begin], steps[finish]
        row = stages[begin]
        hand = int(row["arm"])
        source = np.asarray(row["bottle"])
        times = {
            stages[k]["phase"]: (int(steps[k]), int(steps[k + 1])) for k in range(begin, finish)
        }
        item = 1 + int(np.linalg.norm(loads[first, 1:, :2] - source[:2], axis=1).argmin())
        late = item in far
        obj = loads[:, item]
        idx = np.flatnonzero((trace["inference"] >= first) & (trace["inference"] < last))
        # The pre-contact pad midpoint is trained toward the barrel. Use the
        # undisturbed object as the reference when descent knocked it aside.
        pickup = np.zeros(3)
        insertion = np.zeros(3)
        tilt = np.zeros(2)
        if "close" in times:
            data.qpos[:] = q[times["close"][0]]
            mj.mj_kinematics(probe.model, data)
            center = data.geom_xpos[pads[hand]].mean(0)
            pickup = obj[first, :3] + [0.015, 0, 0.097] - center
        if "set" in times:
            cell = measured_cell(source, np.asarray(row["slot"]), hand, obj[first], loads[first, 0])
            a, b = times["set"]
            pocket = locations(loads[a:b, 0], cell)
            depth = obj[a:b, 2] - pocket[:, 2]
            entered = np.flatnonzero(depth <= rim)
            i = int(entered[0] if len(entered) else depth.argmin())
            up = Rotation.from_quat(obj[a + i, 3:], scalar_first=True).apply([0.0, 0.0, 1.0])
            tilt = np.cross(up, [0.0, 0.0, 1.0])[:2]
            insertion = pocket[i] - obj[a + i, :3]
            insertion[:2] -= 0.094 * up[:2]
            # At the rim correct excessive height, preserving the hanging
            # grasp when the base has already entered the tote.
            insertion[2] = min(0.0, rim - depth[-1])
        group = []
        for j in idx:
            t = int(trace["inference"][j])
            stage = str(ph[t])
            a, b = times[stage]
            progress = min(1.0, (t + STRIDE - a) / (b - a))
            nominal = preview(stage, progress, pickup, insertion, tilt)
            unit = SCALE * 0.5
            correction = unit * np.tanh(nominal / unit)
            info = np.zeros(4)
            if late and stage in ("lower", "set", "release", "clear", "retract"):
                # One request persists for STRIDE control ticks. Include
                # the next exposure to account for the controller filter.
                horizon = min(t + 2 * STRIDE, last - 1)
                samples = [t, (t + horizon) // 2, horizon]
                gaps = []
                slopes = []
                for k in samples:
                    data.qpos[:] = q[k]
                    mj.mj_kinematics(probe.model, data)
                    gap, grad = probe.gradient(data, hand)
                    axis = data.xaxis[probe.joints[hand]]
                    jaw = TRAVEL * np.einsum("ijk,ik->ij", grad, axis)
                    # In-hand contact is expected until the fingers part.
                    # Only opening/clearance accept a jaw correction here.
                    if ph[k] not in ("clear", "retract"):
                        gap[:, item] = np.inf
                    if stage not in ("release", "clear"):
                        jaw.fill(0.0)
                    gaps.append(gap)
                    slopes.append(np.concatenate([grad, jaw[..., None]], axis=-1))
                distance = np.stack(gaps)
                design = np.stack(slopes)
                nearest = distance.argmin(axis=0)
                fingers, objects = np.indices(nearest.shape)
                gap = distance[nearest, fingers, objects]
                jac = design[nearest, fingers, objects]
                info[:2] = np.minimum(gap.min(axis=1), 0.05) / 0.05
                info[2:] = np.minimum(gap[:, 0], 0.05) / 0.05
                # A margin of one spatial action unit defines training
                # loss only. Distant pairs have zero weight.
                near = gap < 3 * unit[0]
                select = [0, 1, 2, 6]
                if stage in ("clear", "retract"):
                    correction[2] = unit[2] * np.exp(-max(0.0, float(gap.min())) / unit[2])
                if near.any():
                    correction[select] = avoid(
                        gap[near], jac[near], correction[select], unit[select], unit[0]
                    )
            # This is a residual branch. The base actor keeps its original
            # visual and gripper commands outside the trained phases.
            target = np.clip(correction / unit, -1.0, 1.0)
            group.append(
                dict(
                    phase=stage,
                    tick=t,
                    hand=hand,
                    late=late,
                    history=trace["history"][j],
                    image=trace["image"][j],
                    target=target,
                    privileged=np.r_[target, info, progress],
                )
            )
        result.append(dict(records=group, late=late, hand=hand))
    return result


def compile_office(office: Path, destination: Path) -> None:
    with TemporaryDirectory(dir=destination.parent) as tmp:
        cfg = json.loads(office.read_text())
        cfg.update(record_cameras=False, record_scans=False, output_root=tmp)
        env = PackingEnvironment(**cfg)
        try:
            run = env.start([])
            mj.mj_saveModel(run.plant.backend.model, str(destination), None)
        finally:
            env.stop()


def collect(model: Path, office: Path, episodes: list[Path], out: Path) -> None:
    cfg = json.loads(office.read_text())
    plant = mj.MjModel.from_binary_path(str(model))
    probe = FingerClearance(plant, PackingBodies.model_validate(cfg["bodies"]))
    data = mj.MjData(plant)
    pads = np.array(
        [
            np.flatnonzero(
                (plant.geom_bodyid == plant.body(n).id) & (plant.geom_contype != 0)
            ).item()
            for n in DEX1_PADS
        ]
    ).reshape(2, 2)
    out.mkdir(parents=True, exist_ok=True)
    for i, folder in enumerate(episodes):
        result = json.loads((folder / "result.json").read_text())
        group = hashlib.sha256(json.dumps(result["approach"]["robot_error_m"]).encode()).hexdigest()
        rows: list[dict[str, Any]] = []
        for attempt, part in enumerate(
            relabel(folder, probe, data, pads, cfg["site"]["tote_m"][2])
        ):
            for sample in part["records"]:
                # Only one frame per phase needed for negative specialization examples.
                if not part["late"] and rows and rows[-1]["phase"] == sample["phase"]:
                    continue
                rows.append(dict(attempt=attempt, **sample))
        if rows:
            arrays: dict[str, Any] = {k: np.asarray([r[k] for r in rows]) for k in rows[0]}
            np.savez_compressed(
                out / f"{i:04d}.npz",
                group=group,
                episode=str(folder),
                **arrays,
            )
        if i % 20 == 0:
            print(i, folder.name, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("office", type=Path)
    p.add_argument("episodes", type=Path, help="One recorded episode folder per line")
    p.add_argument("out", type=Path)
    p.add_argument(
        "--compile", action="store_true", help="Save the surveyed environment as the requested MJB"
    )
    args = p.parse_args()
    if args.compile:
        compile_office(args.office, args.model)
    collect(
        args.model, args.office, [Path(s) for s in args.episodes.read_text().splitlines()], args.out
    )
