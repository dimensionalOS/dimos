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

"""Factor the privileged rehearsal at the measured transition from pickup to placement.

One physical lift provides a common state for alternative insertions. The
teacher ranks progress from contact and object poses. Re-execution uses
the chosen controller for each leg, with live feedback at every control tick.
"""

from __future__ import annotations

from collections.abc import Sequence
from copy import copy
from dataclasses import replace

from branch_search import Progress
from delivery_motion import Array, Follower, Segment, View
from delivery_teacher import Choice, Teacher, pivots
from insertion import Insertion
import numpy as np
from placement import InHand, Seat, place_from, seats

from dimos.robot.unitree.g1.body_reference import BodyTarget

Placement = Insertion | Seat | None

# Each menu row refers to indices in delivery_teacher.options(). Select an
# approach and grasp before considering insertion, then try the two-hand lift.
APPROACH = (
    (0, 1, 2),
    (2, 0, 1),
    (0, 2, 1, 3),
    (0, 1, 2, 3, 4),
    (0, 1, 2, 3, 4),
    (0, 3, 1, 4, 2),
    (0, 1, 2, 3),
)


def placements(k: int) -> tuple[Placement, ...]:
    straight, turned = seats(k)
    if k < 2:
        return None, straight
    low = (Insertion(0.050, 0), Insertion(0.056, 5, 0.011), Insertion(0.069, -12))[min(k - 2, 2)]
    if k == 2:
        return low, straight, turned, None
    if k == 3:
        return straight, low, None, turned
    return straight, None, turned, low


def partition(source: Sequence[Segment]) -> list[Segment]:
    """Subdivide the execution interval while keeping the parent motion and its clock."""
    steps = []
    for s in source:
        if s.hand is None:
            steps.append(s)
        else:
            at = s.ticks["move"] + 65
            steps.extend((replace(s, stop=at), replace(s, start=at)))
    return steps


def storage_score(height: Array, alignment: Array, loose_vertical: Array, floor: float) -> float:
    """Reward settled bottles and account for unattempted ones knocked over.

    An upright bottle on the bottom contributes one unit. A loose one
    knocked flat costs one unit of future progress. This only ranks
    rehearsal snapshots. A tilted bottle is allowed in the delivery.
    """
    seating = floor / (floor + np.abs(height - floor))
    return float((0.85 * seating + 0.15 * alignment).sum() - (1 - loose_vertical).sum())


def insertion_from(pickup: Follower, targets: list[BodyTarget | None], index: int) -> Follower:
    """Fork both residuals. The replay action can continue the pickup servo directly."""
    base = copy(pickup)
    base.correction = base.correction.copy()
    base.aim = base.aim.copy()
    return place_from(base, targets, placements(base.segment.index)[index])


class Staged:
    def __init__(self, teacher: Teacher, menu: Sequence[Sequence[Choice]]) -> None:
        self.teacher = teacher
        self.menu = menu
        self.steps = partition(teacher.segments)
        self.handoffs: dict[tuple[int, ...], Follower] = {}
        self.choices = [
            range(len(placements(s.index)) if i % 2 else len(APPROACH[s.index]))
            for i, s in enumerate(self.steps)
        ]
        self.pads = np.array(
            [
                [teacher.loop.m.body(f"main/{side}_hand/finger_{j}").id for j in (1, 2)]
                for side in ("left", "right")
            ]
        )

    def control(self, path: tuple[int, ...]) -> Follower:
        step = len(path) - 1
        k = self.steps[step].index
        targets = self.teacher.loop.targets
        if step % 2:
            return insertion_from(self.handoffs[path[:-1]], targets, path[-1])
        s = self.teacher.segments[k]
        command = Follower(s, targets, self.menu[k][APPROACH[k][path[-1]]])
        if s.hand is not None:
            self.handoffs[path] = command
        return command

    def observe(self, step: Segment) -> View:
        t = self.teacher
        view = t.observe(step)
        h = step.hand
        if h is None or step.start == t.segments[step.index].start:
            return view
        d = t.loop.d
        return InHand(
            view.pelvis,
            view.wrists_from_load,
            view.bottle_from_tote,
            view.tote_rotation,
            pivots(d, t.wrists)[h] - d.xpos[t.pelvis],
            d.xmat[t.wrists[h]].reshape(3, 3),
            d.xmat[t.bottles[step.index]].reshape(3, 3)[:, 2],
        )

    def priority(self, index: int, outcome: Progress) -> Progress:
        step = self.steps[index]
        if step.hand is None:
            return outcome
        t = self.teacher
        data, model = t.loop.d, t.loop.m
        placed = t.bottles[: (index + 1) // 2]
        waiting = t.bottles[step.index + 1 :]
        normal = data.xmat[t.tote].reshape(3, 3)[:, 2]
        floor = model.geom_pos[t.floor, 2] + model.geom_size[t.floor, 2]
        value = storage_score(
            (data.xpos[placed] - data.xpos[t.tote]) @ normal,
            data.xmat[placed].reshape(-1, 3, 3)[:, :, 2] @ normal,
            data.xmat[waiting, 8],
            floor,
        )
        if index % 2 == 0:
            # A two-pad upright pickup earns half a placement.
            value += outcome.score / 6
        return outcome._replace(score=value)

    def grade(self, index: int) -> tuple[Progress, Array | None]:
        step = self.steps[index]
        t = self.teacher
        if step.hand is None:
            return t.evaluate(step)
        loop = t.loop
        bottle = t.bottles[step.index]
        if index % 2:
            outcome, relative = t.evaluate(step)
            floor = loop.m.geom_pos[t.floor, 2]
            seated = bottle in t.touching(t.floor) and relative[step.index, 2] > floor
            return Progress(
                outcome.score, outcome.viable, bool(outcome.viable and seated)
            ), relative
        c = loop.d.contact
        pairs = loop.m.geom_bodyid[c.geom[c.efc_address >= 0]]
        other = np.r_[pairs[pairs[:, 0] == bottle, 1], pairs[pairs[:, 1] == bottle, 0]]
        grip = np.isin(self.pads[step.hand], other)
        value = float(grip.sum() + loop.d.xmat[bottle, 8])
        return Progress(value, bool(grip.any()), bool(grip.all())), None
