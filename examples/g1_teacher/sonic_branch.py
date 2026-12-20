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

"""Branch the headless G1 evaluator at a 50 Hz SONIC control boundary.

One isolated process owns the stepped clock. The reference tape replaces
perception and skill decisions. The coordinator, IK, ONNX policies, Dex1
drivers and ten 2 ms Sim2 solves per control tick stay in the loop.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from contextlib import ExitStack
from copy import copy, deepcopy
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from typing import Any
from unittest.mock import patch

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.control.tasks.g1_sonic_wbc_task.dex1 import SonicDex1Task
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback, SteppedG1, body_command
from dimos.evals.environments.g1_packing import PackingConfig, PackingEnvironment, _stage
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.body_reference import BodyTarget
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.projection import wall_stamp


def load(path: Path) -> list[BodyTarget | None]:
    """Keep empty ticks so the first task command lands on its original frame."""
    rows = json.loads((path / "targets.json").read_bytes())
    targets: list[BodyTarget | None] = []
    for row in rows:
        if row is None:
            targets.append(None)
            continue
        for key in ("drive", "wrists", "wrist_quat"):
            if row[key] is not None:
                row[key] = np.asarray(row[key])
        row["openings"] = tuple(row["openings"])
        targets.append(BodyTarget(**row))
    return targets


class Loop:
    """Replay references or substitute a new BodyTarget on any control tick."""

    def __init__(self, resources: ExitStack, path: Path, *, recording: Path | None = None) -> None:
        cfg = json.loads((path / "reset.json").read_bytes())["config"]
        cfg["output_root"] = resources.enter_context(TemporaryDirectory())
        scene = PackingEnvironment(**cfg)
        resources.callback(scene.stop)
        self.env = scene.start([])
        self._settings = self.env.settings
        plant = self.env.plant
        self.backend = plant.backend
        self.m = self.backend.model
        self.d = self.backend.data

        params = dict(plant.control.kwargs, feedback_clock=None, feedback_decimation=1)
        self.controller = G1Dex1MotorCoordinator(**params)
        self.io = SteppedG1(resources, self.backend, self.controller)
        resources.enter_context(patch("time.time", self.io.seconds))
        self.backend.wall_origin_ns = round(self.io.stamp * 1e9)
        task = self.controller.get_task(params["tasks"][0].name)
        assert isinstance(task, SonicDex1Task)
        self.task = task
        body = next(part for part in plant.parts if isinstance(part, G1BodySim))
        self.low = BodyFeedback(resources, body, self.backend)
        self.targets = load(recording if recording is not None else path)
        self.tick = 0
        self.timing = np.zeros(4)
        task.arm()
        self.env.initialize(task.default_q, "single-grasp")
        self._initial = self.mark()

    def reset(self, options: Mapping[str, Any]) -> None:
        """Replay a new spatial configuration on the same compiled plant."""
        self._initial()
        settings = PackingConfig.model_validate(self._settings.model_dump() | dict(options))
        self.env = replace(self.env, settings=settings)
        _stage(self.env.plant, settings)
        self.env.initialize(self.task.default_q, "single-grasp")

    def step(
        self,
        target: BodyTarget | None,
        *,
        on_substep: Callable[[float, mujoco.MjData], None] | None = None,
    ) -> None:
        """Publish the new reference after the current command, as in the sensor pilot."""
        # SteppedG1 overrides monotonic and perf_counter, leaving the ns timer on wall time.
        start = time.perf_counter_ns()
        frame = self.backend.frame()
        stamp = wall_stamp(frame)
        assert stamp is not None
        self.io.stamp = stamp
        self.io.publish_sensors(*self.low.read(frame, stamp), None)
        self.io.hands(frame, measured=True)
        if self.tick < 50:
            # Match the pilot's initial hand commands and their generation changes.
            for port in (
                self.controller.left_gripper_command,
                self.controller.right_gripper_command,
            ):
                port.transport.publish(Float32(data=1.0))
        sense = time.perf_counter_ns()
        self.task._policy.wait_for_planner()
        waiting = time.perf_counter_ns()
        command = self.io.tick()
        if command is None:
            raise RuntimeError(self.tick, self.task.fault_reason)
        if target is not None:
            self.controller.body_target.transport.publish(target)
        self.io.write_hands()
        applied = time.perf_counter_ns()
        self.backend.advance(10, [body_command(command)], on_substep=on_substep)
        self.tick += 1
        self.timing += (
            np.array(
                [
                    sense - start,
                    waiting - sense,
                    applied - waiting,
                    time.perf_counter_ns() - applied,
                ]
            )
            * 1e-9
        )

    def advance(self, end: int, save: bool = False) -> NDArray[np.float64]:
        """Match the pilot trace, with pre-step qpos and qvel and post-step actuator commands."""
        rows = []
        while self.tick < end:
            if save:
                q, v = self.d.qpos.copy(), self.d.qvel.copy()
            self.step(self.targets[self.tick])
            if save:
                rows.append(np.r_[q, v, self.d.ctrl])
        return np.array(rows)

    def mark(self) -> Callable[[], None]:
        """Save a branch in this process and return a reusable restore operation.

        Retain model sessions, transport bindings and the monotonic frame sequence.
        Sensor values are overwritten at each acquisition. Restore both the physics
        warm start and command histories, including the pending planner result.
        """
        policy = self.task._policy
        policy.wait_for_planner()
        future = policy._planner_future
        data = copy(self.d)
        gains = self.m.actuator_gainprm.copy()
        biases = self.m.actuator_biasprm.copy()

        saved: list[tuple[Any, dict[str, Any]]] = []

        def capture(owner: Any, *fields: str) -> None:
            saved.append((owner, deepcopy({field: getattr(owner, field) for field in fields})))

        shared = {"_encoder", "_decoder", "_planner", "_planner_executor", "_planner_future"}
        capture(policy, *(vars(policy).keys() - shared))
        capture(
            self.task,
            "_generation",
            "_state_seen",
            "_arm_pending",
            "_control_state",
            "_initialization_start_t",
            "_ramp_start",
            "_target",
            "_pending",
            "_tick_count",
            "_last_targets",
            "_hold_targets",
            "_cmd",
            "_last_cmd_time",
            "wire",
            "_reference_height",
            "_motor_fields",
            "_last_policy_started_at",
            "_cached_q_29",
            "_cached_dq_29",
        )
        capture(self.task.ik, "previous")
        for hand in self.io._hands:
            capture(hand, "_target")
        for grip in self.task.grippers:
            capture(grip, "opening", "commanded_m", "manual_opening")
        capture(
            self.controller._tick_loop, "_tick_count", "_last_tick_time", "_last_frame_pose_time"
        )
        capture(self.backend._mounts, "held", "_contact_next", "_contacts")
        capture(self.io, "stamp")
        capture(self, "tick")

        def restore() -> None:
            policy.wait_for_planner()
            mujoco.mj_copyData(self.d, self.m, data)
            self.m.actuator_gainprm[:] = gains
            self.m.actuator_biasprm[:] = biases
            for owner, fields in saved:
                vars(owner).update(deepcopy(fields))
            policy._planner_future = future

        return restore


def benchmark(loop: Loop, path: Path, *, branch_tick: int | None = None) -> dict[str, Any]:
    """Compare the first lift, or the entire recording with a chosen restore point."""
    with np.load(path / "trace.npz") as data:
        expected = np.column_stack([data[k] for k in ("qpos", "qvel", "ctrl")])
    branch, end = (685, 1290) if branch_tick is None else (branch_tick, len(expected))
    loop.reset({})
    timing = loop.timing.copy()
    start = time.perf_counter_ns()
    head = loop.advance(branch, save=True)
    resume = loop.mark()
    tail = loop.advance(end, save=True)
    observed = np.vstack((head, tail))
    np.testing.assert_array_equal(observed, expected[:end])
    restarted = time.perf_counter_ns()
    resume()
    repeated = loop.advance(end, save=True)
    np.testing.assert_array_equal(repeated, tail)
    finished = time.perf_counter_ns()
    return {
        "pilot_ticks_exact": end,
        "branch_tick": branch,
        "restored_ticks_exact": end - branch,
        "pilot_replay_s": (restarted - start) * 1e-9,
        "branch_replay_s": (finished - restarted) * 1e-9,
        "timing_s": dict(
            zip(
                ("sensors", "planner_wait", "control", "physics"),
                (loop.timing - timing).tolist(),
                strict=True,
            )
        ),
    }
