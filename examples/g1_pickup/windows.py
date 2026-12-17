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

"""Training examples from the Sim2 observer. Physics labels stay in this file."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.pickup_observation import PITCH, STRIDE, Head, observe, pinch


def read_head(info: dict[str, Any]) -> Head:
    h, l = info["head"], info["intrinsics"]
    return Head(
        np.array(h["origin_m"]),
        Rotation.from_quat(h["rotation_xyzw"]),
        np.array([l["fx"], l["fy"], l["cx"], l["cy"]]),
    )


def extract(
    path: Path, model: mj.MjModel, head: Head, surface: float, loose: str
) -> dict[str, Any]:
    """Tables in cm and angles in tenths of a radian, in odometry axes."""
    data = mj.MjData(model)
    wrist = model.body("main/left_wrist_yaw_link").id
    finger = np.array([model.joint(f"main/left_hand/finger_{i}_joint").qposadr[0] for i in [1, 2]])
    obj = model.body(loose).id
    with np.load(path) as a:
        phase = a["phase"]
        if not (phase == "lower").any():
            return {}
        frames = a["frame"]
        valid = (frames < len(phase)) & (frames >= np.flatnonzero(phase == "lower")[0])
        indices = frames[valid]
        select = np.isin(phase[indices], ["lower", "close", "lift"])
        indices = indices[select]
        z = a["z"][valid][select]
        p, q = a["measured_m"], a["measured_wxyz"]
        ref, refq = a["target_m"][:, 0], a["target_wxyz"][:, 0]
        u = a["actions"][:, :2]
        states, views, actions, obs, targets = [], [], [], [], []
        poses = a["qpos"]
        basis = Rotation.from_euler("z", np.pi)
        origin = np.r_[a["loads"][0, :2], surface]
        for tick, image in zip(indices, z, strict=True):
            data.qpos[:] = poses[tick]
            mj.mj_kinematics(model, data)
            rot = basis * Rotation.from_matrix(data.xmat[wrist].reshape(3, 3))
            center = pinch(basis.apply(data.xpos[wrist] - origin), rot)
            center[2] -= 0.093
            angle = rot.as_euler("xyz") - [0, PITCH, 0]
            jaw = 0.0229 + data.qpos[finger].mean()
            bottle = basis.apply(data.xpos[obj] - origin)
            att = Rotation.from_matrix(data.xmat[obj].reshape(3, 3))
            obj_angles = (basis * att * basis.inv()).as_euler("xyz")
            crop, prop = observe(
                head,
                image.astype("f") * 0.0001,
                p[tick],
                q[tick],
                ref[tick],
                refq[tick],
                surface,
                u[tick - 1],
            )
            views.append(crop)
            states.append(np.r_[center * 100, angle * 10, jaw * 100, bottle * 100, obj_angles * 10])
            acts = u[tick] * 100
            actions.append(acts)
            obs.append(prop)
            targets.append(
                pinch(ref[tick, 4], Rotation.from_quat(refq[tick, 4], scalar_first=True)) * 100
            )
        assert np.all(np.diff(indices) == STRIDE)
        return dict(
            state=states,
            view=views,
            action=actions,
            prop=obs,
            ref=targets,
            lower=phase[indices] == "lower",
            frame=indices,
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("traces", type=Path, nargs="+")
    args = parser.parse_args()
    root = args.root
    model = mj.MjModel.from_binary_path(str(args.model))
    info = json.loads((root / "input/head.json").read_text())
    scene = json.loads((root / "input/office.json").read_text())
    head = read_head(info)
    directory = root / "windows"
    directory.mkdir(exist_ok=True)
    for path in args.traces:
        sample = extract(
            path, model, head, scene["site"]["source"]["height"], scene["bodies"]["loose"]
        )
        if sample:
            np.savez_compressed(directory / path.name, **sample)
            print(path.stem, len(sample["frame"]), flush=True)


if __name__ == "__main__":
    main()
