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

"""Privileged supervision and shooting for a single Office 2 reference motion."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
import json
from pathlib import Path
from typing import Any

from branch_search import Progress
from delivery_motion import POCKETS, Array, Pinch, Reach, Segment, View
import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from sonic_branch import Loop

from dimos.evals.environments.lib.packing_score import _Force
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M

Indices = NDArray[np.intp]
Choice = Reach | Pinch


def phases(path: Path) -> list[dict[str, Any]]:
    """One block per reach, then a bimanual carry. The opening includes the initial settle."""
    blocks: list[dict[str, Any]] = []
    for line in (path / "stages.jsonl").read_text().splitlines():
        stage = json.loads(line)
        name = stage["phase"]
        if name in ("over", "tote_over"):
            blocks.append(dict(arm=stage["arm"], bottle=stage["bottle"], ticks={}))
        if blocks:
            blocks[-1]["ticks"][name] = round(stage["t"] * 50)
    return blocks


def pivots(data: mj.MjData, wrists: Indices) -> Array:
    return np.asarray(
        data.xpos[wrists] + GRIP_PIVOT_M * data.xmat[wrists].reshape(2, 3, 3)[:, :, 0]
    )


class Teacher:
    """Only this adapter has access to body identities and solved contacts."""

    def __init__(self, loop: Loop, reference: Path) -> None:
        self.loop = loop
        model = loop.m
        names = loop.env.settings.bodies
        self.floor = model.geom(names.bottom).id
        self.desk = model.geom(names.destination).id
        self.pelvis = model.body("main/pelvis").id
        self.wrists = np.array(
            [model.body(f"main/{s}_wrist_yaw_link").id for s in ("left", "right")]
        )
        self.tote = model.body(names.tote).id
        objects = np.array([model.body(n).id for n in names.loads[1:]])
        # Associate the operator's recorded choices using only the retired demonstration.
        blocks = phases(reference)
        with np.load(reference / "trace.npz") as archive:
            positions = archive["qpos"]
            self.phase = archive["phase"]
        data = mj.MjData(model)
        data.qpos[:] = positions[0]
        mj.mj_kinematics(model, data)
        order = [
            np.linalg.norm(data.xpos[objects] - b["bottle"], axis=1).argmin() for b in blocks[:-1]
        ]
        if sorted(order) != list(range(len(POCKETS))) or blocks[-1]["arm"] is not None:
            raise ValueError("This example requires a complete six-pick recording and a carry")
        self.bottles = objects[order]
        starts = [0] + [min(b["ticks"].values()) for b in blocks[1:]] + [len(positions)]
        self.segments: list[Segment] = []
        for k, block in enumerate(blocks):
            a, b = starts[k : k + 2]
            grips = np.empty((b - a, 2, 3))
            placed = np.zeros((b - a, 3))
            for j, q in enumerate(positions[a:b]):
                data.qpos[:] = q
                mj.mj_kinematics(model, data)
                g = pivots(data, self.wrists)
                tray = data.xpos[self.tote]
                basis = data.xmat[self.tote].reshape(3, 3)
                if block["arm"] is None:
                    grips[j] = (g - tray) @ basis
                else:
                    bottle = data.xpos[self.bottles[k]]
                    grips[j] = g - bottle
                    placed[j] = (bottle - tray) @ basis
            self.segments.append(Segment(k, a, b, block["arm"], block["ticks"], grips, placed))

    def observe(self, segment: Segment) -> View:
        data = self.loop.d
        tray = data.xpos[self.tote]
        load = tray if segment.hand is None else data.xpos[self.bottles[segment.index]]
        return View(
            data.xmat[self.pelvis].reshape(3, 3),
            pivots(data, self.wrists) - load,
            load - tray,
            data.xmat[self.tote].reshape(3, 3),
        )

    def touching(self, geom: int) -> Indices:
        pairs = self.loop.d.contact.geom
        g = np.r_[pairs[pairs[:, 0] == geom, 1], pairs[pairs[:, 1] == geom, 0]]
        return np.asarray(self.loop.m.geom_bodyid[g], dtype=np.intp)

    def evaluate(self, segment: Segment) -> tuple[Progress, Array]:
        """Rank intermediate states during planning. Delivery is scored on a separate execution."""
        site = self.loop.env.settings.site
        d = self.loop.d
        n = segment.index
        tote = d.xpos[self.tote]
        rotation = d.xmat[self.tote].reshape(3, 3)
        local = (d.xpos[self.bottles] - tote) @ rotation
        inside = (np.abs(local[:, :2]) < np.array(site.tote_m[:2]) / 2 - 0.005).all(axis=1)
        inside &= (local[:, 2] > -0.003) & (local[:, 2] < site.tote_m[2])
        count = int(inside[: n + 1].sum())
        if segment.hand is None:
            desk = site.destination
            over = desk.x[0] <= tote[0] <= desk.x[1] and desk.y[0] <= tote[1] <= desk.y[1]
            landed = bool(over and self.tote in self.touching(self.desk))
            a, b = d.contact.geom[d.contact.efc_address >= 0].T
            free = not self.loop.env.audit._mapping[a, b, _Force.ROBOT_LOAD].any()
            done = landed and free and count == len(self.bottles)
            return Progress(float(count + landed * (7 + int(free))), done, done), local

        # A bottle on another pump is legal but leaves less room for the next hand.
        # Rank a base embedded below the floor's centre lower than a normal contact.
        floor = self.loop.m.geom_pos[self.floor, 2]
        top = floor + self.loop.m.geom_size[self.floor, 2]
        seated = np.isin(self.bottles, self.touching(self.floor)) & (local[:, 2] > floor)
        upright = d.xmat[self.bottles].reshape(-1, 3, 3)[:, :, 2] @ rotation[:, 2]
        distance = np.linalg.norm(local[:, :2] - POCKETS[:, :2], axis=1)
        cost = distance + 3 * np.abs(local[:, 2] - top) + 0.07 * (1 - upright)
        value = count + (0.04 * seated - 0.15 * cost)[: n + 1].sum()
        retained = count == n + 1
        return Progress(float(value), retained, bool(retained and seated[: n + 1].all())), local


def options() -> Sequence[Sequence[Choice]]:
    """Nominal controllers first. Alternatives vary reach depth, smoothing and pocket alignment."""
    replay = Reach()
    smoothed = Reach(
        forward_m=0.01, smooth_ticks=9, gain=0.42, vertical=0.38, pocket=1.0, insertion=0.21
    )
    amber = replace(
        smoothed, vertical=0.0, pitch_deg=-4.0, pocket=0.8, insertion=0.25, close_lead=168
    )
    chestnut = replace(smoothed, depth_m=0.076)
    left = replace(
        smoothed, forward_m=0.012, depth_m=0.084, pitch_deg=-6.0, pocket=0.80, close_lead=33
    )
    deep = Reach(
        forward_m=0.01, pitch_deg=-16.0, lean_rad=0.18, vertical=0.45, pocket=0.88, insertion=0.2
    )
    flat = replace(
        smoothed, pitch_deg=-14.0, lean_rad=0.16, depth_m=0.098, pocket=0.88, insertion=0.2
    )
    low = replace(flat, pitch_deg=-16.0, lean_rad=0.18, depth_m=0.10, pocket=0.85, insertion=0.15)
    return [
        [replay, amber, Reach(step_mps=0.25, step_ticks=30)],
        [replay, amber, replace(amber, vertical=0.15, pitch_deg=0.0, pocket=0.95, close_lead=125)],
        [
            chestnut,
            replay,
            replace(
                chestnut,
                forward_m=0.011,
                pitch_deg=2.0,
                depth_m=0.078,
                pocket=0.9,
                insertion=0.35,
                close_lead=28,
            ),
            replace(
                chestnut, pitch_deg=-6.0, lean_rad=0.10, depth_m=0.084, pocket=0.85, close_lead=33
            ),
        ],
        [
            left,
            replace(smoothed, forward_m=0.015, depth_m=0.080, pocket=0.75, close_lead=28),
            replace(
                left,
                forward_m=0.009,
                pitch_deg=-4.0,
                lean_rad=0.145,
                depth_m=0.080,
                pocket=0.6,
                close_lead=35,
                smooth_ticks=13,
            ),
            replace(smoothed, depth_m=0.080),
            replay,
        ],
        [
            deep,
            low,
            flat,
            replace(
                deep,
                pitch_deg=-9.0,
                lean_rad=0.21,
                forward_m=0.006,
                pocket=1.0,
                vertical=0.4,
                insertion=0.4,
            ),
            replay,
        ],
        [
            deep,
            replace(flat, depth_m=0.097),
            replay,
            low,
            replace(
                deep,
                pitch_deg=-23.0,
                lean_rad=0.17,
                forward_m=0.012,
                pocket=1.0,
                vertical=0.75,
                insertion=0.25,
            ),
        ],
        [
            Pinch(),
            Pinch(vertical=0.0),
            Pinch(vertical=0.42, gain=0.29),
            Pinch(vertical=0.16, gain=0.58),
        ],
    ]
