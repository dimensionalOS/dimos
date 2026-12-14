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

"""Exercise the kitchen through the deployed twist and action entry points with a stepped clock."""

from collections import deque
from collections.abc import Callable
from concurrent.futures import wait
from contextlib import ExitStack
from dataclasses import dataclass, field
import json
from pathlib import Path
import time
from typing import Literal
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.agents.lib.g1_coordinator import SteppedG1, body_command
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_kitchen import (
    HZ,
    POLICY,
    RELEASE,
    SETTLE,
    SOLVES,
    KitchenEnvironment,
    KitchenRun,
    KitchenSample,
    kitchen_metrics,
)
from dimos.evals.environments.lib.gait import GaitObserver, GaitSample
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.orchestration.action_routine import Routine
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.sim import WorldMirror
from dimos.spec.actions import Action, ActionProvider, ActionResult

_CLEAR_TABLE = Routine(
    name="Clear table",
    version=2,
    for_each="tins_on_table",
    steps=(
        Action(verb="approach", target="item"),
        Action(verb="pick", target="item"),
        Action(verb="navigate", target="counter"),
        Action(verb="place", target="counter"),
    ),
)


_DELIVER_TOTE = Routine(
    name="Deliver tote",
    steps=(
        Action(verb="pick", target="tote_sand"),
        Action(verb="carry", target="counter"),
        Action(verb="place", target="counter"),
    ),
)


@dataclass
class _Dispatch:
    """Bind the same reviewed targets once, then require each receipt before advancing."""

    routine: Routine = _CLEAR_TABLE
    revisit: Action | None = None
    pending: deque[Action] = field(default_factory=deque)
    current: ActionResult | None = None
    next_tick: int = SETTLE

    def send(self, provider: ActionProvider) -> None:
        context = provider.action_context()
        if self.current is None:
            selection = self.routine.expand(context)
            selection.compile(context)
            self.pending.extend(selection.steps)
        elif not self.pending and self.revisit:
            # Resolve the current approach from the new observation. The
            # old table approach is no longer a valid way to this object.
            pick = self.revisit
            offer = next(
                (o for o in context.offers if o.verb == pick.verb and o.target == pick.target), None
            )
            if not offer or not offer.via:
                raise ValueError(f"No measured approach to {pick.target} after delivery")
            self.pending.extend((offer.via, pick))
            self.revisit = None
        action = self.pending.popleft()
        context.resolve(action, context.revision)
        self.current = provider.start_action(action, context.revision)
        if self.current.action != action:
            raise ValueError(f"Unexpected receipt for {action}")

    def check(self, tick: int, result: ActionResult | None) -> bool:
        if self.current is None or tick < self.next_tick:
            return False
        if result is None or result.id != self.current.id or result.action != self.current.action:
            raise ValueError(f"Lost action receipt for {self.current.action}")
        if result.state == "running":
            return False
        if result.state != "succeeded":
            raise ValueError(
                f"{result.action.verb} {result.action.target} {result.state} • {result.detail}"
            )
        self.current = result
        self.next_tick = tick + HZ // 10
        return not self.pending and self.revisit is None


class KitchenSubjectConfig(SubjectConfig):
    locomotion: Literal["procedural", "sonic"] = "procedural"


class KitchenSubject(EvalSubject):
    config: KitchenSubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, KitchenEnvironment) or self.config.modules:
            raise ValueError("KitchenSubject requires isolated KitchenEnvironment")
        environment.locomotion = self.config.locomotion

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, KitchenRun):
            raise TypeError("KitchenSubject requires KitchenRun")
        clock = time.monotonic
        deadline = clock() + timeout_s
        samples: list[KitchenSample] = []
        with ExitStack() as stack:
            failure = self._trial(env, stack, samples, lambda: clock() >= deadline)
        # Metrics are re-derived independently from the recording when grading.
        metrics = kitchen_metrics(env.settings, samples)
        metrics["failure"] = failure
        env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
        result = TrajectoryBuilder(inputs, name="KitchenSubject")
        result.step(
            message=json.dumps(metrics),
            request=env.artifacts["manifest"],
            response=env.artifacts["metrics"],
        )
        return result.build("timeout" if failure == "evaluation wall-clock deadline" else "answer")

    def _trial(
        self,
        env: KitchenRun,
        stack: ExitStack,
        samples: list[KitchenSample],
        expired: Callable[[], bool],
    ) -> str | None:
        settings, plant = env.settings, env.plant
        backend = plant.backend
        model, data = backend.model, backend.data
        root, torso = plant.body_ids[:2]
        controller = plant.control.module(**plant.control.kwargs)
        if not isinstance(controller, G1Dex1MotorCoordinator):
            raise TypeError("Expected the paired G1 coordinator")
        io = SteppedG1(stack, backend, controller)
        stack.enter_context(patch("time.time", io.seconds))
        backend.world.start_ns = round(io.stamp * 1e9)
        scene = plant.scene
        for port in ("object_contacts", "world_observations"):
            scene.set_transport(port, LocalTransport())
        stack.callback(
            scene.object_contacts.subscribe(controller.object_contacts.transport.publish)
        )
        world = WorldMirror()
        world.subscribe(scene.world_observations, backend.snapshot)
        scene.observe_contacts(world)
        task = controller.get_task(POLICY)
        if not isinstance(task, G1HolosomaTask) or task.kitchen is None:
            raise TypeError("Expected the kitchen-enabled global tracker")
        tins, totes = task.kitchen.tins, task.kitchen.totes
        repick = settings.scenario == "repick"
        data.qpos[plant.joint_q] = task.default_q
        data.qvel[:] = 0
        mujoco.mj_forward(model, data)

        # Use the observer's left/right order for every per-foot signal.
        # Holosoma's keypoints list the right ankle first.
        ankles = ("main/left_ankle_roll_link", "main/right_ankle_roll_link")
        left_ankle, right_ankle = (model.body(name).id for name in ankles)
        observer = GaitObserver(model, ankles, floor_z=0)
        trace = env.store.stream("kitchen", KitchenSample, codec="pickle")
        poses = env.store.stream("poses", dict, codec="pickle")
        feet: list[GaitSample] = []
        loaded = False
        fixture_load = 0.0

        # The G1 ankle links point along the sole. Each row-major
        # rotation's [2, 0] is the vertical component of that axis.
        def pitch_deg(body: int) -> float:
            return float(np.degrees(np.arcsin(np.clip(-data.xmat[body, 6], -1, 1))))

        # Solver contacts with the static worktops include the torso,
        # hips and hands. Exclude sole contacts on the floor and the load.
        robot = np.array([model.body(i).name.startswith("main/") for i in range(model.nbody)])
        wrench = np.zeros(6)

        def observe(start: float, state: mujoco.MjData) -> None:
            nonlocal fixture_load
            feet.append(observer.sample(state, loaded=loaded, solve_start=start))
            if repick:
                for index in np.flatnonzero(state.contact.pos[:, 2] > 0.3):
                    a, b = model.geom_bodyid[state.contact.geom[index]]
                    if (a == 0 and robot[b]) or (b == 0 and robot[a]):
                        mujoco.mj_contactForce(model, state, int(index), wrench)
                        fixture_load = max(fixture_load, float(wrench[0]))

        dispatch = _Dispatch() if settings.scenario == "clear_table" else None
        if repick:
            dispatch = _Dispatch(_DELIVER_TOTE, revisit=_DELIVER_TOTE.steps[0])
        release = None if dispatch else SETTLE + settings.ticks
        origin = io.stamp
        for tick in range(SETTLE + settings.ticks + RELEASE):
            if expired():
                return "evaluation wall-clock deadline"
            if release is not None and tick >= release + RELEASE:
                return None
            stamp = origin + tick / HZ
            state = read_state(model, data, plant.joint_q, plant.joint_v, root)
            rot = Rotation.from_quat(state.quat, scalar_first=True)
            odometry = plant.body.odometry(
                np.r_[state.position, state.quat[[1, 2, 3, 0]]],
                np.r_[state.velocity, rot.apply(state.gyro)],
                stamp,
            )
            io.feedback(state, odometry)
            frame = backend.frame()
            scene.world_observations.transport.publish(frame)
            io.hands(frame)
            if tick < HZ:
                controller.left_gripper_command.transport.publish(Float32(data=1.0))
                controller.right_gripper_command.transport.publish(Float32(data=1.0))
            if dispatch is not None:
                if tick == dispatch.next_tick and release is None:
                    try:
                        dispatch.send(controller)
                    except ValueError as exc:
                        return str(exc)
            elif tick >= SETTLE:
                stick = settings.stick_sample(tick - SETTLE)
                if stick is not None:
                    x, y, yaw = stick
                    controller.twist_command.transport.publish(
                        Twist(linear=[x, y, 0.0], angular=[0.0, 0.0, yaw])
                    )
            command = io.tick()
            if task.fault_reason or command is None:
                return task.fault_reason or "no body command"
            # Virtual time has no relationship to inference wall time. Make
            # each prediction available on the following virtual tick, while
            # keeping the production 50 Hz control path fully asynchronous.
            if task.learned_active and task.learned and (pending := task.learned.future):
                if not wait([pending], timeout=1.0).done:
                    return "reference planner inference timeout"
            receipt = totes.current if repick else tins.current
            if (
                dispatch
                and dispatch.current
                and (receipt is None or receipt.id != dispatch.current.id)
            ):
                receipt = controller.action_context().current
            issue = None
            if dispatch and release is None:
                try:
                    if dispatch.check(tick, receipt):
                        release = tick + 1
                except ValueError as exc:
                    issue = str(exc)
            objects = {name: m.observation for name, m in tins.latest.items()}
            if repick and totes.latest:
                objects[totes.site.tote] = totes.latest.observation
            loaded = any(
                max(o.finger_forces) >= 3 and o.support_force < 0.5 for o in objects.values()
            )
            pelvis = tuple(state.position.tolist())
            chest = tuple(data.xpos[torso].tolist())
            foot_pitch = pitch_deg(left_ankle), pitch_deg(right_ankle)
            poses.append(
                {
                    "frame": tick,
                    "sim_time": float(data.time),
                    "qpos": data.qpos.copy(),
                    "qvel": data.qvel.copy(),
                    "pose": pelvis,
                    "reference_mode": task.mode,
                    "drive_input": task.command.copy(),
                    "status": (
                        f"{receipt.action.verb} {receipt.action.target} / {receipt.phase} / {receipt.state}"
                        if receipt
                        else settings.scenario
                    ),
                },
                ts=stamp,
            )
            fixture_load = 0.0
            feet.clear()
            delay = settings.delay_steps
            if delay:
                backend.advance(delay, on_substep=observe)
            io.write_hands(required=any(task.can_command_gripper(g.name) for g in task.grippers))
            backend.advance(SOLVES - delay, [body_command(command)], on_substep=observe)
            sample = KitchenSample(
                stamp,
                pelvis,
                float(rot.as_euler("xyz")[2]),
                chest,
                tuple(feet),
                objects,
                receipt,
                totes.possession if repick else tins.possession,
                foot_pitch,
                fixture_load,
            )
            trace.append(sample, ts=stamp)
            samples.append(sample)
            if issue:
                return issue
            if state.position[2] < 0.65:
                return "pelvis below 65 cm"
        return (
            None
            if release is not None and release <= SETTLE + settings.ticks
            else "routine exceeded simulated time"
        )
