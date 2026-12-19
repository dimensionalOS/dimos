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


"""Render stopped simulated exposures and matched free-body truth from recorded Sim2 states."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import cv2
import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.evals.environments.g1_packing import PackingEnvironment
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import open_stage


def supported_load(bodies: list[int], contacts: list[tuple[int, int]]) -> bool:
    """Is the entire settled load connected to its container alone?

    Only for gravity-settled piles. A bottle touching the bench or an
    external prop still has support outside the container.
    """
    tote, *items = bodies
    load = set(bodies)
    connected = {tote}
    links: dict[int, set[int]] = {body: set() for body in bodies}
    for a, b in contacts:
        if a in load and b in load:
            links[a].add(b)
            links[b].add(a)
        elif a in items or b in items:
            return False
    pending = [tote]
    while pending:
        neighbours = links[pending.pop()] - connected
        connected.update(neighbours)
        pending.extend(neighbours)
    return connected == load


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("paths", nargs="+", type=Path)
    parser.add_argument("--arrangements", type=int, default=0)
    parser.add_argument(
        "--sideways", action="store_true", help="Drop the last object on its side beside the tote"
    )
    parser.add_argument(
        "--stacked",
        action="store_true",
        help="Drop the last object across a seated load and record physical support",
    )
    parser.add_argument("--seed", type=int, default=65391)
    args = parser.parse_args()
    prone = args.sideways or args.stacked
    rng = np.random.default_rng(args.seed)
    args.output.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(args.config.read_text())
    with TemporaryDirectory() as tmp, ExitStack() as stack:
        cfg.update(record_cameras=False, record_scans=False, output_root=tmp)
        scene = PackingEnvironment(**cfg)
        stack.callback(scene.stop)
        env = scene.start([])
        renderer = MujocoRenderer()
        stack.callback(renderer.close)
        plant = env.plant
        backend = plant.backend
        head = next(
            p for p in plant.parts if isinstance(p, SimCameraModule) and p.config.sensor.depth
        )
        cam = head.camera_config(head.config.renderer_name)
        model = backend.model
        d = backend.data
        paths = world_frame_prims(open_stage(plant.world.usd, root=plant.world.asset_root))
        optical = model.site("/" + paths[cam.frame_id]).id
        names = [env.settings.bodies.loose, *env.settings.bodies.packed]
        geometry = []
        for path in names:
            barrel = next(
                model.geom(i)
                for i in range(model.ngeom)
                if model.geom(i).name in (path + "/ChamberX", path + "/Barrel")
            )
            tip = model.geom(path + "/Dispenser/PaddleTip")
            geometry.append(
                dict(
                    width=float(2 * barrel.size[0]),
                    grasp_m=float(barrel.pos[2]),
                    round=barrel.name.endswith("Barrel"),
                    tip=tip.pos.tolist(),
                )
            )
        (args.output / "geometry.json").write_text(json.dumps(geometry, indent=2))
        renderer.load(plant.world, (cam,))
        v, u = np.mgrid[0 : cam.height : 2, 0 : cam.width : 2]
        rays = np.dstack(((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, np.ones_like(u))).astype(
            "f"
        )

        def render(
            dest: Path, site: dict[str, Any], truth: NDArray[np.float32] | NDArray[np.float64]
        ) -> None:
            rgb, depth = renderer.render(backend.frame(), (cam.frame_id,))[cam.frame_id]
            z = cv2.bilateralFilter(depth, 5, 0.008, 2)[::2, ::2]
            pose = d.site(optical)
            points = (rays * z[..., None]) @ pose.xmat.reshape(3, 3).T.astype(
                "f"
            ) + pose.xpos.astype("f")
            origin = np.array([site["x"][0], site["y"][0], site["height"]], dtype="f")
            limits = np.array([site["x"][1], site["y"][1]])
            keep = (
                (points[..., 0] >= origin[0])
                & (points[..., 1] >= origin[1])
                & (points[..., 0] < limits[0])
                & (points[..., 1] < limits[1])
            )
            labels = {}
            if args.stacked:
                contacts = [tuple(model.geom_bodyid[c.geom]) for c in d.contact if c.dist <= 0]
                labels["supported"] = supported_load(bodies, contacts)
            np.savez(
                dest,
                xyz=points[keep],
                rgb=rgb[::2, ::2][keep],
                origin=origin,
                limits=limits,
                loads=truth,
                size=env.settings.site.tote_m,
                **labels,
            )

        bodies = [model.body(x).id for x in [env.settings.bodies.tote, *names]]
        poses = [int(model.jnt_qposadr[model.body_jntadr[b]]) for b in bodies]
        velocities = [int(model.jnt_dofadr[model.body_jntadr[b]]) for b in bodies]
        cameras = []
        receivers = []
        first = None
        for path in args.paths:
            name = "-".join(path.parts[-4:-1])
            with np.load(path) as a:
                q = a["qpos"]
                ph = a["phase"]
                loads = a["loads"]
            stops = (
                np.isin(ph, ("settle", "align", "retract", "rest", "return"))
                & np.r_[ph[1:] != ph[:-1], True]
            )
            if args.arrangements:
                if first is None:
                    first = loads[0].copy()
                for end in np.where(stops)[0]:
                    if ph[end] == "rest":
                        receivers.append((q[end], loads[end, 0]))
                    elif ph[end] in ("retract", "settle", "align"):
                        cameras.append((q[end], loads[end, 0]))
                continue
            n = 0
            for end in np.where(stops)[0]:
                for delay in (1, 19):
                    i = end - delay
                    if i < 0 or ph[i] != ph[end]:
                        continue
                    dest = args.output / f"{name}-{ph[i]}-{i}.npz"
                    if dest.exists():
                        continue
                    d.qpos[:] = q[i]
                    d.time = i / 50
                    mujoco.mj_forward(model, d)
                    site = cfg["site"]["destination" if ph[i] == "rest" else "source"]
                    render(dest, site, loads[i])
                    n += 1
            print(name, n, flush=True)
        if args.arrangements:
            assert first is not None
            # Reuse recorded viewing poses. Only the free objects are dynamic.
            # Randomize the assignment, yaw and seating, then let gravity and
            # contacts resolve the pile. No supervisor pixels enter the model.
            print("viewpoints", len(cameras), len(receivers), poses, flush=True)
            slots = np.array([[x, y] for x in (-0.0387, 0.0387) for y in (-0.084, 0, 0.084)])
            for j in range(args.arrangements):
                receiving = not prone and bool(receivers) and j % 5 == 0
                views = receivers if receiving else cameras
                q0, tote = views[rng.integers(len(views))]
                site = cfg["site"]["destination" if receiving else "source"]
                d.qpos[:] = q0
                d.qvel[:] = 0
                d.qacc_warmstart[:] = 0
                d.time = 0
                d.qpos[:2] += rng.normal(0, 0.026, 2)
                d.qpos[3:7] = (
                    Rotation.from_euler("z", rng.normal(0, 0.07))
                    * Rotation.from_quat(q0[3:7], scalar_first=True)
                ).as_quat(scalar_first=True)
                xy = tote[:2] + rng.uniform(-0.015, 0.015, 2)
                angle = rng.normal(0, 0.10)
                turn = Rotation.from_euler("z", angle)
                ptr = poses[0]
                d.qpos[ptr : ptr + 3] = [*xy, site["height"] + 0.001]
                d.qpos[ptr + 3 : ptr + 7] = Rotation.from_euler("z", np.pi / 2 + angle).as_quat(
                    scalar_first=True
                )
                order = rng.permutation(len(names))
                num = len(names) - 1 if prone else int(rng.choice([4, 5, 5, 6, 6, 6, 6, 6]))
                pockets = rng.permutation(slots) @ turn.as_matrix()[:2, :2].T
                for ii, idx in enumerate(order):
                    ptr = poses[1 + idx]
                    if ii < num:
                        target = xy + pockets[ii] + rng.normal(0, 0.006, 2)
                        z = 0.016 + 0.008 * ii
                        if ii == num - 1 and j % 3 == 0:
                            z += 0.115
                            target += rng.normal(0, 0.045, 2)
                        tilt = rng.normal(0, 0.09 if z < 0.1 else 0.58, 2)
                    else:
                        target = first[idx + 1, :2] + rng.normal(0, 0.012, 2)
                        z = 0.003
                        tilt = np.zeros(2)
                    if prone and ii == num:
                        # Point the barrel in either direction and let it
                        # settle against neighbours, the lip or the table.
                        yaw = rng.uniform(-np.pi, np.pi)
                        face = rng.integers(4) * np.pi / 2
                        orient = Rotation.from_euler("ZYZ", [yaw, np.pi / 2, face])
                        target = xy + np.array(
                            [
                                rng.uniform(-0.15, 0.13),
                                rng.choice([-1, 1]) * rng.uniform(0.17, 0.34),
                            ]
                        )
                        if args.stacked:
                            target = xy + rng.normal(0, 0.055, 2)
                        target -= orient.apply([0.0, 0.0, geometry[idx]["grasp_m"]])[:2]
                        d.qpos[ptr : ptr + 3] = [
                            *target,
                            site["height"]
                            + (0.32 if args.stacked else geometry[idx]["width"] / 2 + 0.005),
                        ]
                        d.qpos[ptr + 3 : ptr + 7] = orient.as_quat(scalar_first=True)
                        continue
                    d.qpos[ptr : ptr + 3] = [
                        *target,
                        (site["height"] if ii < num else cfg["site"]["source"]["height"]) + z,
                    ]
                    yaw = rng.uniform(-np.pi, np.pi) if ii < num else rng.normal(0, 0.15)
                    d.qpos[ptr + 3 : ptr + 7] = Rotation.from_euler("xyz", [*tilt, yaw]).as_quat(
                        scalar_first=True
                    )
                static = d.qpos[: min(poses)].copy()
                for _ in range(round((1.0 if args.stacked else 0.6) / model.opt.timestep)):
                    d.qpos[: len(static)] = static
                    d.qvel[: min(velocities)] = 0
                    mujoco.mj_step(model, d)
                mujoco.mj_forward(model, d)
                truth = np.column_stack([d.xpos[bodies], d.xquat[bodies]])
                render(args.output / f"draw-{j:04d}.npz", site, truth)
                if j % 50 == 0:
                    print("rendered", j, flush=True)


if __name__ == "__main__":
    main()
