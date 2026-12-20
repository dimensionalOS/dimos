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

"""Make supervised camera examples from independent opening layouts and recorded physics.

No simulation is advanced or graded here. Opening images vary the camera pose
and staging offsets. All later images come from actual recorded configurations.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from contextlib import ExitStack
import json
from pathlib import Path
from typing import Any

import cv2
from delivery import inside_tote
from delivery_motion import Array, Segment
from delivery_teacher import Teacher, pivots
from delivery_vision import CENTER, GRID, Camera
from metric_landmarks import Pixels
import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from run_camera import Cameras
from scipy.spatial.transform import Rotation
from sonic_branch import Loop

from dimos.evals.environments.g1_packing import PackingConfig, _stage
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import open_stage


def schedule(s: Segment) -> Iterator[tuple[int, Camera]]:
    """Include both losses and successes throughout the physical traverse."""
    e = s.ticks
    if s.hand is None:
        for delta in (-292, -221, -166, -113, -76, -41, 7, 39, 89):
            yield e["tote_lower"] + delta, "head"
    else:
        moving = e["move"]
        for tick in (
            e["over"] + 15,
            e["lower"] - 100,
            e["lower"] - 35,
            moving + 20,
            moving + 88,
            e["set"] - 24,
            e["set"] + 40,
            e["done"] - 15,
        ):
            yield tick, "head"
        for tick in (*range(moving - 12, e["release"] - 25, 22), e["release"] - 32):
            yield tick, "left" if s.hand == 0 else "right"


def exposures(s: Segment, reference: NDArray[np.int64]) -> Iterator[tuple[int, int, Camera]]:
    """Map each exposure to a recorded pose, including reattempts after a missed grasp."""
    for tick, camera in schedule(s):
        hits = np.flatnonzero(reference == tick)
        # If the arm paused at this request, use the last settled pose.
        for index in hits[np.diff(hits, append=len(reference) + 1) > 1]:
            yield int(index), tick, camera


def wider(cfg: PackingConfig, fields: dict[str, Any], rng: np.random.Generator) -> dict[str, Any]:
    """Additional spatial variation for rendered training frames only."""
    return dict(
        fields,
        tote_xy_m=(np.array(fields["tote_xy_m"]) + rng.uniform(-0.011, 0.011, 2)).tolist(),
        tote_yaw_error_rad=rng.uniform(-0.075, 0.075),
        loose_xy_m=(np.array(fields["loose_xy_m"]) + rng.uniform(-0.017, 0.017, 2)).tolist(),
        additional_loose_xy_m={
            k: (np.array(v) + rng.uniform(-0.016, 0.016, 2)).tolist()
            for k, v in fields["additional_loose_xy_m"].items()
        },
        packed_yaw_rad=(
            np.array(cfg.packed_yaw_rad) + rng.uniform(-0.115, 0.115, len(cfg.packed_yaw_rad))
        ).tolist(),
        bottle_yaw_rad=rng.uniform(-0.115, 0.115),
    )


def lip(xy: Array, rotation: Array, size: Array) -> Array:
    """Ordered corners of the level lip, expressed in world XY."""
    axis = rotation[:2, 0]
    axis = axis / np.linalg.norm(axis)
    along = axis * size[0] / 2
    across = np.array([-axis[1], axis[0]]) * size[1] / 2
    return np.array(
        [xy - along - across, xy + along - across, xy + along + across, xy - along + across]
    )


def locations(local: Array, heights: Array, pixels: Array, size: Array) -> NDArray[np.int64]:
    """Loosely on the table (0), in the tote (1) or without a surface label (2).

    Only supervise tabletop locations within the head crop. A held base
    above the tote is tracked with the wrist model instead.
    """
    on_grid = ((pixels > 0) & (pixels < GRID.shape[::-1])).all(axis=-1)
    inside = inside_tote(local, size)
    return np.where(on_grid & (inside | (heights <= size[2])), inside.astype(np.int64), 2)


class Render:
    def __init__(self, resources: ExitStack, root: Path, seed: int) -> None:
        self.loop = Loop(resources, root)
        self.teacher = Teacher(self.loop, root)
        self.cameras = Cameras(resources, self.loop)
        self.rng = np.random.default_rng(seed)
        m = self.loop.m
        world = self.loop.env.plant.world
        paths = world_frame_prims(open_stage(world.usd, root=world.asset_root))
        self.site = m.site("/" + paths[self.cameras.ids["head"]]).id
        self.fingers = [
            [m.body(f"main/{side}_hand/finger_{j}").id for j in (1, 2)]
            for side in ("left", "right")
        ]
        self.table = self.loop.env.settings.site.source.height
        self.size = np.array(self.loop.env.settings.site.tote_m)

    def expose(self, pose: Array, tick: int, camera: Camera) -> tuple[Pixels, Any]:
        d = self.loop.d
        d.qpos[:] = pose
        d.time = tick / 50
        mj.mj_forward(self.loop.m, d)
        device = self.cameras.ids[camera]
        return self.cameras.renderer.render(self.loop.backend.frame(), (device,))[device]

    def head(
        self, pose: Array, tick: int, center: Array, height: float, yaw: float = 0.0
    ) -> tuple[Pixels, Array]:
        rgb, depth = self.expose(pose, tick, "head")
        d = self.loop.d
        t = self.teacher.tote
        # Jitter the observed heading and rotate the labels in the same frame.
        # The recorded physics and camera extrinsics at exposure stay unchanged.
        rotation = Rotation.from_euler("z", yaw).as_matrix()
        origin = pose[:3]
        frame = GRID.project(
            rgb,
            depth,
            origin + rotation @ (d.site_xpos[self.site] - origin),
            rotation @ d.site_xmat[self.site].reshape(3, 3),
            self.cameras.intrinsics,
            center,
            height,
        )
        corners = lip(d.xpos[t, :2], d.xmat[t].reshape(3, 3), self.size)
        xy = np.vstack([d.xpos[self.teacher.bottles, :2], corners])
        return frame, GRID.pixels(origin[:2] + (xy - origin[:2]) @ rotation[:2, :2].T, center)

    def opening(
        self, reference: Path, split: Path, output: Path, count: int, views: int, spread: bool
    ) -> None:
        cfg = self.loop.env.settings
        with np.load(reference / "trace.npz") as tape:
            positions = tape["qpos"]
        rows = json.loads(split.read_bytes())
        rng = self.rng
        base = int(self.loop.m.jnt_qposadr[self.loop.m.body_jntadr[self.teacher.tote]])
        for name, options in list(rows.items())[:count]:
            fields = wider(cfg, options, rng) if spread else options
            _stage(self.loop.env.plant, PackingConfig.model_validate(cfg.model_dump() | fields))
            layout = self.loop.d.qpos.copy()
            images = []
            labels = []
            ticks = []
            for _ in range(views):
                tick = int(rng.integers(126, 354))
                q = layout.copy()
                q[:base] = positions[tick, :base]
                q[:2] += (
                    np.array(fields["robot_error_m"])
                    - cfg.robot_error_m
                    + rng.uniform(-0.035, 0.035, 2)
                )
                yaw = fields["start_yaw_error_rad"] - cfg.start_yaw_error_rad
                turn = Rotation.from_euler(
                    "ZYX",
                    [
                        yaw + rng.uniform(-0.08, 0.08),
                        rng.uniform(-0.09, 0.09),
                        rng.uniform(-0.06, 0.06),
                    ],
                )
                q[3:7] = (turn * Rotation.from_quat(q[3:7], scalar_first=True)).as_quat(
                    scalar_first=True
                )
                center = q[:2] + CENTER + rng.uniform(-0.02, 0.02, 2)
                frame, label = self.head(q, tick, center, self.table + rng.normal(0, 0.001))
                images.append(frame)
                labels.append(label)
                ticks.append(tick)
            np.savez_compressed(output / f"{name}.npz", imgs=images, labels=labels, frames=ticks)

    def recorded(self, path: Path, output: Path, jitter: bool, yaw_range: float = 0.0) -> None:
        """Wrist supervision is relative to the grip pivot, expressed in wrist axes."""
        with np.load(path) as trace:
            q = trace["q"]
            start = int(trace["start"]) if "start" in trace else 0
            ref = trace["ref"] if "ref" in trace else np.arange(start, start + len(q))
        d = self.loop.d
        heads, labels, times, membership = [], [], [], []
        wrists, pose, when, gravity, contacts = [], [], [], [], []
        for s in self.teacher.segments:
            for index, tick, camera in exposures(s, ref):
                a = q[index]
                if camera == "head":
                    center = a[:2] + CENTER
                    height = self.table
                    if jitter:
                        center += self.rng.normal(0, 0.01, 2)
                        height += self.rng.normal(0, 0.001)
                    yaw = self.rng.uniform(-yaw_range, yaw_range) if yaw_range else 0.0
                    image, label = self.head(a, start + index, center, height, yaw)
                    heads.append(image)
                    labels.append(label)
                    times.append((s.index, tick))
                    tote = self.teacher.tote
                    xyz = d.xpos[self.teacher.bottles]
                    local = (xyz - d.xpos[tote]) @ d.xmat[tote].reshape(3, 3)
                    membership.append(
                        locations(local, xyz[:, 2] - self.table, label[:-4], self.size)
                    )
                    continue
                h = s.hand
                assert h is not None
                rgb, _ = self.expose(a, start + index, camera)
                W = d.xmat[self.teacher.wrists[h]].reshape(3, 3)
                pivot = pivots(d, self.teacher.wrists)[h]
                bottle = self.teacher.bottles[s.index]
                base = d.xpos[bottle]
                axis = d.xmat[bottle].reshape(3, 3)[:, 2]
                pose.append(np.r_[1000 * ((base - pivot) @ W), axis @ W, base[2] - self.table])
                wrists.append(cv2.resize(rgb, (128, 96), interpolation=cv2.INTER_AREA))
                when.append((s.index, tick))
                gravity.append(W[2].copy())
                pairs = self.loop.m.geom_bodyid[d.contact.geom[d.contact.efc_address >= 0]]
                bodies = np.r_[pairs[pairs[:, 0] == bottle, 1], pairs[pairs[:, 1] == bottle, 0]]
                contacts.append(np.isin(self.fingers[h], bodies))
        if heads:
            np.savez_compressed(
                output / path.name, imgs=heads, labels=labels, ticks=times, membership=membership
            )
        if wrists:
            np.savez_compressed(
                output / "wrist" / path.name, imgs=wrists, labels=pose, ticks=when, gravity=gravity
            )
            np.savez(output / "contact" / path.name, contact=contacts)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=202612201)
    commands = parser.add_subparsers(dest="command", required=True)
    opening = commands.add_parser("opening")
    opening.add_argument("split", type=Path)
    opening.add_argument("--count", type=int, required=True)
    opening.add_argument("--views", type=int, default=8)
    opening.add_argument("--spread", action="store_true")
    recorded = commands.add_parser("recorded")
    recorded.add_argument("traces", type=Path, nargs="+")
    recorded.add_argument("--jitter", action="store_true")
    recorded.add_argument(
        "--yaw-range",
        type=float,
        default=0.0,
        help="Random heading error in the projected training grid, ± radians.",
    )
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    with ExitStack() as stack:
        task = Render(stack, args.reference, args.seed)
        if args.command == "opening":
            task.opening(
                args.reference, args.split, args.output, args.count, args.views, args.spread
            )
        else:
            for child in ("wrist", "contact"):
                (args.output / child).mkdir(exist_ok=True)
            for path in args.traces:
                task.recorded(path, args.output, args.jitter, args.yaw_range)
                print(path, flush=True)


if __name__ == "__main__":
    main()
