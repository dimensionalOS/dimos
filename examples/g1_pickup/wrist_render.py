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

"""Render the mounted Dex1 RGB camera and generate offline supervision from the same pose.

For archived qpos, keep a single render context open across trials::

    with wrist_replay(root) as replay:
        batch = replay.render(qpos, ticks)

Only the RGB image is delivered to a pickup policy. All coordinates in this
file are simulator labels for training and inspection. UV is the pinhole
projection, including hidden points, and is intentionally not clipped.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.evals.environments.g1_packing import PackingEnvironment, PackingRun
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float
from dimos.sim2.camera import SimCamera
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import open_stage

RGB = NDArray[np.uint8]
Ticks = NDArray[np.int64]


def wrist_camera(env: PackingRun, side: str) -> CameraConfig:
    device = next(
        p
        for p in env.plant.parts
        if isinstance(p, SimCamera) and p.config.attached_to == f"{side}_wrist_camera"
    )
    return device.camera_config("pickup")


class WristView:
    """Optical site and chamber/plunger centres for one recorded grasp."""

    def __init__(
        self, env: PackingRun, lens: CameraConfig, *, hand: int = 0, chamber: str | None = None
    ) -> None:
        side = ("left", "right")[hand]
        plant = env.plant
        self.camera = lens
        self.intrinsics = np.array([lens.fx, lens.fy, lens.cx, lens.cy])
        self.backend = plant.backend
        model = self.backend.model
        # The physics backend keeps the USD prim path for an optical site.
        # The renderer names that very same site with the mounted TF alias.
        paths = world_frame_prims(open_stage(plant.world.usd, root=plant.world.asset_root))
        self.site = model.site("/" + paths[lens.frame_id]).id
        chamber = chamber or f"{env.settings.bodies.loose}/ChamberX"
        loose = chamber.rsplit("/", 1)[0]
        self.bottle = model.body(loose).id
        self.chamber = model.geom(chamber).id
        self.pump = model.geom(f"{loose}/Dispenser/Plunger").id
        self.wrist = model.body(f"main/{side}_wrist_yaw_link").id
        self.fingers = [
            model.joint(f"main/{side}_hand/finger_{i}_joint").qposadr[0] for i in (1, 2)
        ]

    def labels(self, tick: int, rgb: RGB) -> dict[str, Any]:
        data = self.backend.data
        origin = data.site_xpos[self.site].copy()
        axes = data.site_xmat[self.site].reshape(3, 3)
        centers = data.geom_xpos[[self.chamber, self.pump]]
        local = (centers - origin) @ axes
        uv = local[:, :2] / local[:, 2:] * self.intrinsics[:2] + self.intrinsics[2:]
        return dict(
            frame=tick,
            rgb=rgb,
            origin_m=origin,
            rotation_xyzw=Rotation.from_matrix(axes).as_quat(),
            base_m=data.xpos[self.bottle].copy(),
            object_m=centers[0],
            object_uv=uv[0],
            in_frame=bool(
                np.any(
                    (local[:, 2] > 0)
                    & (uv >= 0).all(axis=1)
                    & (uv < np.array([rgb.shape[1], rgb.shape[0]])).all(axis=1)
                )
            ),
            pump_m=centers[1],
            pump_uv=uv[1],
            true_m=data.xpos[self.wrist].copy(),
            true_wxyz=data.xquat[self.wrist].copy(),
            finger_m=data.qpos[self.fingers],
        )

    def arrays(self, rows: list[dict[str, Any]]) -> dict[str, Any]:
        if not rows:
            return {}
        batch = {f"wrist_{k}": np.asarray([row[k] for row in rows]) for k in rows[0]}
        return dict(batch, wrist_intrinsics=self.intrinsics)


class WristReplay:
    """Restore only the recorded pose. No integration, control or scoring."""

    def __init__(self, env: PackingRun, renderer: MujocoRenderer) -> None:
        self.env = env
        self.cameras = tuple(wrist_camera(env, side) for side in ("left", "right"))
        self.view = WristView(env, self.cameras[0])
        self.renderer = renderer
        renderer.load(env.plant.world, self.cameras)

    def select(self, hand: int, chamber: str) -> None:
        self.view = WristView(self.env, self.cameras[hand], hand=hand, chamber=chamber)

    def render(self, qpos: Float, ticks: Ticks) -> dict[str, Any]:
        backend = self.view.backend
        camera = self.view.camera.frame_id
        rows = []
        for tick in ticks:
            backend.data.qpos[:] = qpos[tick]
            backend.data.time = tick / CONTROL_RATE
            mujoco.mj_forward(backend.model, backend.data)
            rgb, _ = self.renderer.render(backend.frame(), (camera,))[camera]
            rows.append(self.view.labels(int(tick), rgb))
        return self.view.arrays(rows)


@contextmanager
def wrist_replay(root: Path) -> Iterator[WristReplay]:
    cfg = json.loads((root / "input/office.json").read_text())
    with TemporaryDirectory() as tmp, ExitStack() as stack:
        cfg.update(record_cameras=False, record_scans=False, output_root=tmp)
        scene = PackingEnvironment(**cfg)
        stack.callback(scene.stop)
        env = scene.start([])
        renderer = MujocoRenderer()
        stack.callback(renderer.close)
        yield WristReplay(env, renderer)


def main() -> None:
    p = argparse.ArgumentParser(description="Re-render a matching pickup trajectory for training.")
    p.add_argument("root", type=Path)
    p.add_argument("trace", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--stride", type=int, default=STRIDE)
    p.add_argument("--phases", nargs="+", default=["lower", "close", "set"])
    args = p.parse_args()
    with np.load(args.trace) as trace, wrist_replay(args.root) as replay:
        phase = trace["phase"]
        ticks = np.arange(0, len(phase), args.stride)
        ticks = ticks[np.isin(phase[ticks], args.phases)]
        batch = replay.render(trace["qpos"], ticks)
        np.savez_compressed(args.out, **batch, wrist_phase=phase[ticks])


if __name__ == "__main__":
    main()
