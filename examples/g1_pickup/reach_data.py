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

"""Training events from recorded policy observations and post-trial solver labels."""

from __future__ import annotations

from collections.abc import Iterator
from itertools import groupby
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.evals.agents.g1_packing import _Pilot
from dimos.robot.unitree.g1.kitchen_workspace import TaskFrame
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.packing import _APPROACH, Stock
from dimos.robot.unitree.g1.pickup_observation import pinch

Row = dict[str, Any]


class ReachPilot(_Pilot):
    """Keep the original inventory and each retry distinct in the reference stream."""

    def reference(self) -> Row:
        row = super().reference()
        if self.feedback._counts:
            captured, view = self.feedback._counts[-1]
            row["inventory"] = (captured, len(view.packed), len(view.loose))
        program = self.program
        if program is not None and program.loading:
            assert self.motion.execution is not None
            row.update(
                reach_attempt=(self.motion.execution.execution_id, program.attempt),
                stock=program.stock,
                wrist_led=program.wrist_led,
            )
        return row


def _pose(row: Row) -> KeypointPoses:
    return KeypointPoses(row["measured_m"], row["measured_wxyz"])


def _tip(pose: KeypointPoses, hand: int) -> FloatArray:
    wrist = 4 + hand
    turn = Rotation.from_quat(pose.orientations[wrist], scalar_first=True)
    return pinch(pose.positions[wrist], turn)


def _label_tip(row: Row, root: FloatArray, hand: int) -> FloatArray:
    """Rebase the encoder pinch on the simulated pelvis only for the achieved label."""
    measured = _pose(row)
    pelvis = Rotation.from_quat(measured.orientations[0], scalar_first=True)
    local = pelvis.inv().apply(_tip(measured, hand) - measured.positions[0])
    return np.asarray(
        root[:3] + Rotation.from_quat(root[3:7], scalar_first=True).apply(local), dtype=np.float64
    )


def events(
    trial: str,
    frame: TaskFrame,
    trace: list[Row],
    qpos: FloatArray,
    loads: FloatArray,
) -> Iterator[Row]:
    """One approach outcome per observed attempt, plus completed descent and release labels.

    Inputs share the control tick. Measured keypoints use odometry, stock uses
    the survey. Solver poses identify the same free bottle across the whole lift.
    """
    half = _APPROACH.stance_width / 2
    for attempt, ticks in groupby(range(len(trace)), lambda i: trace[i].get("reach_attempt")):
        if attempt is None:
            continue
        indices = list(ticks)
        first, end = indices[0], indices[-1]
        phases = [trace[i]["phase"] for i in indices]
        lifted = int("move" in phases)
        initial: Stock | None = trace[first]["stock"]
        # A rim-only step has no bottle or insertion target at decision time.
        if initial is not None and initial.bottle is not None:
            base = frame.task(_pose(trace[first])).positions[0]
            shoulder = base[:2] + np.array([0.0, (2 * initial.hand - 1) * half])
            yield dict(
                trial=trial,
                event="approach",
                distance=float(np.linalg.norm(initial.bottle[:2] - shoulder)),
                transfer=float(np.linalg.norm(initial.insertion[:2] - shoulder)),
                stepped=int("align" in phases),
                lifted=lifted,
            )

        if "close" not in phases:
            continue
        start = first + phases.index("lower")
        last = first + phases.index("close") - 1
        stock: Stock = trace[start]["stock"]
        assert stock.bottle is not None
        hand = stock.hand
        goal = stock.bottle
        # The first load is the tote. Bind once, before the free bodies move.
        obj = 1 + int(np.linalg.norm(loads[start, 1:, :2] - goal[:2], axis=1).argmin())
        if trace[start]["wrist_led"]:
            measured = frame.task(_pose(trace[start]))
            base = measured.positions[0]
            relative = []
            for fraction in (0.4, 0.7, 1.0):
                tick = start + round(fraction * (last - start))
                relative.append(_label_tip(trace[tick], qpos[tick], hand) - loads[start, obj, :3])
            paddle, barrel, bottom = relative
            yield dict(
                trial=trial,
                event="grasp",
                hand=hand,
                forward=float(base[0] - goal[0]),
                lateral=float((2 * hand - 1) * (goal[1] - base[1]) - half),
                tip=(_tip(measured, hand) - goal).tolist(),
                paddle_y=float(paddle[1]),
                achieved=((barrel + bottom) / 2).tolist(),
                lifted=lifted,
            )
        if "clear" in phases and "release" in phases and stock.pocket is not None:
            tote = loads[end, 0]
            turn = Rotation.from_quat(tote[3:], scalar_first=True)
            local = turn.inv().apply(loads[end, obj, :3] - tote[:3])
            # Tote local +X follows the long rail, +Y points away from the work edge.
            error = np.array([-local[1], local[0]]) - stock.pocket_center[:2]
            yield dict(
                trial=trial, event="release", hand=hand, pocket=stock.pocket, error=error.tolist()
            )
