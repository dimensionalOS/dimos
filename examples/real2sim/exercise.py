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

"""Independently measure imported contacts and replay a loaded release in MuJoCo."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
from time import perf_counter
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.robot.assets.model import UsdModel
from dimos.simulation.scenes.usd_scene import compile_scene, scene_revision, scene_usd

Array = NDArray[np.float64]


class _Plant:
    """Isolated dynamic MuJoCo plant compiled directly from the packaged USDZ."""

    def __init__(self, scene: UsdModel) -> None:
        self.model = compile_scene(scene)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.body_ids = tuple(
            self.model.body(i).name or f"body{i}" for i in range(1, self.model.nbody)
        )
        self.root_ids = [
            self.model.body(i).name
            for i in range(1, self.model.nbody)
            if self.model.body_jntadr[i] >= 0
            and self.model.jnt_type[self.model.body_jntadr[i]] == mujoco.mjtJoint.mjJNT_FREE
        ]

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)

    def place(
        self, name: str, pose_xyzw: tuple[float, float, float, float, float, float, float]
    ) -> None:
        body_id = self.body_ids.index(name) + 1
        jnt = int(self.model.body_jntadr[body_id])
        if jnt < 0 or self.model.jnt_type[jnt] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"{name} is not an independent free body")
        qadr = int(self.model.jnt_qposadr[jnt])
        dadr = int(self.model.jnt_dofadr[jnt])
        x, y, z, qx, qy, qz, qw = pose_xyzw
        self.data.qpos[qadr : qadr + 7] = (x, y, z, qw, qx, qy, qz)
        self.data.qvel[dadr : dadr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def advance(self, steps: int) -> None:
        mujoco.mj_step(self.model, self.data, nstep=steps)
        mujoco.mj_forward(self.model, self.data)


def measurements(plant: _Plant) -> dict[str, Any]:
    model, data = plant.model, plant.data
    root = "/world/Tray/"
    base = data.geom(root + "base_contact")
    orientation = base.xmat.reshape(3, 3)

    def opening(side: str, i: int) -> float:
        lo, hi = [root + side + "_" + sign + "_contact" for sign in ("minus", "plus")]
        gap = data.geom(hi).xpos - data.geom(lo).xpos
        return float(gap @ orientation[:, i] - model.geom(hi).size[i] - model.geom(lo).size[i])

    top = "/world/Bench/top"
    height = data.geom(top).xpos[2] + model.geom(top).size[2]
    floor = "/world/Room/ground"
    tray = model.geom(root + "base_contact")
    rim = root + "lip_contact_plus"
    cap = "/world/Bottle/upper"
    spool = "/world/Spool/contact"
    return {
        "floor": float(data.geom(floor).xpos[2] + model.geom(floor).size[2]),
        "bench_height": float(height),
        "bench_size": (model.geom(top).size * 2).tolist(),
        "tray_size": [
            float(tray.size[0] * 2),
            float(tray.size[1] * 2),
            float(data.geom(rim).xpos[2] + model.geom(rim).size[2] - height),
        ],
        "base_thickness": float(tray.size[2] * 2),
        "opening": [opening("end", 0), opening("long", 1)],
        "bin_center": base.xpos[:2].tolist(),
        "yaw": float(np.arctan2(orientation[1, 0], orientation[0, 0])),
        "flask": data.geom("/world/Bottle/lower").xpos[:2].tolist(),
        "diameter": float(2 * model.geom("/world/Bottle/lower").size[0]),
        "flask_height": float(data.geom(cap).xpos[2] + model.geom(cap).size[1] - height),
        "puck": data.geom(spool).xpos[:2].tolist(),
        "puck_diameter": float(2 * model.geom(spool).size[0]),
        "puck_height": float(2 * model.geom(spool).size[1]),
    }


def pairs(plant: _Plant) -> list[list[str]]:
    return [
        list(row)
        for row in sorted(
            {
                tuple(sorted(plant.model.geom(g).name for g in c.geom))
                for c in plant.data.contact
                if c.efc_address >= 0
            }
        )
    ]


def release(plant: _Plant) -> tuple[dict[str, Any], Array]:
    start = perf_counter()
    plant.reset()
    reset_ms = 1000 * (perf_counter() - start)
    plant.advance(250)
    tray, bottle = "world/Tray", "world/Bottle"
    x, y, z = plant.data.body(plant.body_ids.index(tray) + 1).xpos
    plant.place(bottle, (x, y, z + 0.21, 0, 0, 0, 1))
    plant.advance(500)
    seated = pairs(plant)
    for body in (tray, bottle):
        frame = plant.data.body(plant.body_ids.index(body) + 1)
        px, py, pz = frame.xpos
        qw, qx, qy, qz = frame.xquat
        plant.place(body, (px, py, pz + 0.01, qx, qy, qz, qw))

    motion = []
    for _ in range(100):
        plant.advance(5)
        motion.append(plant.data.qpos.copy())
    body_xy = np.stack(
        [plant.data.body(plant.body_ids.index(k) + 1).xpos[:2] for k in (tray, bottle)]
    )
    result = {
        "reset_ms": reset_ms,
        "seated": seated,
        "released": pairs(plant),
        "drift_xy_m": np.linalg.norm(body_xy - [x, y], axis=1).tolist(),
        "final_height_m": float(
            plant.data.body(plant.body_ids.index(bottle) + 1).xpos[2]
            - plant.data.body(plant.body_ids.index(tray) + 1).xpos[2]
        ),
        "final_speed_m_s": float(
            np.linalg.norm(plant.data.body(plant.body_ids.index(bottle) + 1).cvel[3:])
        ),
    }
    return result, np.asarray(motion)


def exercise(scene: Path, truth: Path | None) -> dict[str, Any]:
    start = perf_counter()
    usd = scene_usd(scene.resolve())
    plant = _Plant(usd)
    load_ms = 1000 * (perf_counter() - start)
    metrics = measurements(plant)
    repeats, paths = zip(*(release(plant) for _ in range(5)), strict=True)
    receipt: dict[str, Any] = {
        "scene_revision": scene_revision(usd.with_hashes()),
        "load_ms": load_ms,
        "dimensions": metrics,
        "free": plant.root_ids,
        "mass_kg": {
            k: float(plant.model.body(plant.body_ids.index(k) + 1).mass[0]) for k in plant.root_ids
        },
        "friction": {
            plant.model.geom(i).name: float(plant.model.geom_friction[i, 0])
            for i in range(plant.model.ngeom)
            if plant.model.geom_contype[i]
        },
        "mass_evidence": "unverified",
        "releases": repeats,
        "max_replay_difference": float(np.max(np.abs(np.stack(paths) - paths[0]))),
        "replay_sha256": sha256(paths[0].astype("<f8").tobytes()).hexdigest(),
    }
    if truth:
        reference = json.loads(truth.read_bytes())
        receipt["error_m"] = {
            key: float(np.linalg.norm(np.asarray(value) - reference[key]))
            for key, value in metrics.items()
            if key not in {"floor", "yaw"}
        }
        receipt["error_m"]["floor"] = abs(metrics["floor"])
        angle = metrics["yaw"] - reference["yaw"]
        receipt["yaw_error_deg"] = float(abs(np.degrees(np.arctan2(np.sin(angle), np.cos(angle)))))
    return receipt


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--truth", type=Path)
    args = parser.parse_args()
    result = exercise(args.scene, args.truth)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result["dimensions"]))


if __name__ == "__main__":
    main()
