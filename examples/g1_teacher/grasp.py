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

"""Privileged correction of a recorded right-hand pickup over frozen SONIC."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np
from numpy.typing import NDArray
from sonic_branch import Loop

from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M

# Indices are in the 50 Hz reference. Only this fixture defines the contact and scoring windows.
START = 450
END = 650
PROBE = 1100
MOVE = 1186
FINISH = 1300
WITHDRAW = 1980
STRIDE = 5
SCALE = 0.090
RATE = 0.13
GOALS_MM = ((0, 0), (-9, 0), (9, 0), (0, 7), (0, -7))
Array = NDArray[Any]
Policy = Callable[[Array], Array]
Tape = dict[str, Array]


def grip(data: mj.MjData, wrist: int) -> Array:
    return np.asarray(data.xpos[wrist] + GRIP_PIVOT_M * data.xmat[wrist].reshape(3, 3)[:, 0])


class Grasp:
    """Track the nominal pivot relative to the designated bottle in workspace XY."""

    previous: Array | None
    initial: Array
    filtered: Array

    def __init__(self, loop: Loop, reference: Path) -> None:
        self.loop = loop
        model = loop.m
        names = loop.env.settings.bodies
        self.wrist = model.body("main/right_wrist_yaw_link").id
        self.bottle = model.body(names.packed[0]).id
        self.pelvis = model.body("main/pelvis").id
        self.fingers = [model.body(f"main/right_hand/finger_{i}").id for i in [1, 2]]
        self.tote = model.body(names.tote).id
        self.loads = [model.body(n).id for n in names.loads]
        with np.load(reference / "trace.npz") as data:
            nominal = data["qpos"]
        pose = mj.MjData(model)
        self.ref = {}
        for tick in range(START, END + 1, STRIDE):
            pose.qpos[:] = nominal[tick]
            mj.mj_kinematics(model, pose)
            self.ref[tick] = grip(pose, self.wrist) - pose.xpos[self.bottle]

    def features(self) -> NDArray[np.float32]:
        loop = self.loop
        data = loop.d
        diff = grip(data, self.wrist) - data.xpos[self.bottle] - self.ref[loop.tick]
        change = diff[:2] - self.previous if self.previous is not None else np.zeros(2)
        self.previous = diff[:2]
        return np.asarray(
            np.r_[
                diff[:2] / 0.05,
                change / 0.03,
                data.xmat[self.bottle].reshape(3, 3)[:2, 2],
                (data.xpos[self.bottle, :2] - self.initial) / 0.05,
                (loop.tick - START) / 100,
                self.filtered,
            ],
            dtype=np.float32,
        )

    def measured(self) -> Array:
        data, model = self.loop.d, self.loop.m
        force = np.zeros(2)
        bodies = model.geom_bodyid[data.contact.geom]
        for j in np.flatnonzero((bodies == self.bottle).any(axis=1)):
            for idx, finger in enumerate(self.fingers):
                if finger in bodies[j]:
                    wrench = np.zeros(6)
                    mj.mj_contactForce(model, data, j, wrench)
                    force[idx] += wrench[0]
        return np.asarray(
            np.r_[data.xpos[self.bottle], data.xmat[self.bottle, 8], force, data.xpos[self.wrist]]
        )

    def released(self) -> bool:
        model, data = self.loop.m, self.loop.d
        bodies = model.geom_bodyid[data.contact.geom]
        robot = (model.body_rootid[bodies] == self.pelvis).any(1)
        loads = np.isin(bodies, self.loads).any(1)
        for j in np.flatnonzero(robot & loads):
            wrench = np.zeros(6)
            mj.mj_contactForce(model, data, j, wrench)
            if wrench[0] > 0:
                return False
        return True

    def trial(self, policy: Policy, stop: int) -> Tape:
        loop = self.loop
        self.previous = None
        self.initial = loop.d.xpos[self.bottle, :2].copy()
        self.filtered = np.zeros(2)
        states = [self.features()]
        actions, poses, measured, motors = [], [], [], []
        while loop.tick < stop:
            target = loop.targets[loop.tick]
            if loop.tick < END:
                if loop.tick % STRIDE == 0:
                    action = np.asarray(policy(states[-1]), dtype=float)
                    actions.append(action)
                self.filtered += RATE * (action - self.filtered)
            if np.any(self.filtered):
                assert target is not None and target.wrists is not None
                wrists = target.wrists.copy()
                wrists[1] += (
                    loop.d.xmat[self.pelvis].reshape(3, 3).T @ np.r_[SCALE * self.filtered, 0.0]
                )
                target = replace(target, wrists=wrists)
            loop.step(target)
            if loop.tick <= END and loop.tick % STRIDE == 0:
                states.append(self.features())
            measured.append(self.measured())
            poses.append(loop.d.qpos.copy())
            motors.append(loop.d.ctrl.copy())
        tape = dict(
            states=np.array(states),
            actions=np.array(actions),
            poses=np.array(poses),
            measured=np.array(measured),
            motors=np.array(motors),
        )
        if stop == WITHDRAW:
            tape.update(
                tote=np.r_[loop.d.xpos[self.tote], loop.d.xquat[self.tote]],
                free=np.asarray(self.released()),
            )
        return tape


def unchanged(_: Array) -> Array:
    return np.zeros(2)


def proportional(state: Array) -> Array:
    return np.clip(state[-2:] - 0.25 * state[:2], -1, 1)


def feedback(dx: int, dy: int) -> Policy:
    goal = np.array([dx, dy], dtype=np.float32) / 50

    def policy(state: Array) -> Array:
        return np.clip(state[-2:] - 0.25 * (state[:2] - goal), -1, 1)

    return policy


def objective(row: Tape) -> float:
    """Rank the final half second of the lift probe before any transport observations."""
    sample = row["measured"][-25:]
    return float(np.mean(sample[:, 2] + 0.1 * (sample[:, 4:6].min(1) > 0)))


def training(n: int) -> Iterator[tuple[str, Policy]]:
    """Excite independent directions and small deviations around closed-loop control."""
    rng = np.random.default_rng(814190 + n)
    draw = rng.uniform(-0.85, 0.85, (5, 2))
    yield "zero", unchanged
    yield "prop", proportional
    yield "excite", lambda s: draw[min(4, int(s[-3] * 2.5))]
    bias = rng.normal(0, 0.15, (5, 2))
    yield "jitter", lambda s: np.clip(proportional(s) + bias[min(4, int(s[-3] * 2.5))], -1, 1)
    gain = rng.uniform(0.25, 0.95)
    yield (
        "sweep",
        lambda s: np.clip(s[-2:] - gain * s[:2] + draw[min(4, int(s[-3] * 2.5))] * 0.18, -1, 1),
    )
