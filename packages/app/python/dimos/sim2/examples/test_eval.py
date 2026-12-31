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

"""The existing EvalRunner grades real physical outcomes on a private test world."""

from collections.abc import Callable, Sequence
import math
from pathlib import Path
import threading
from time import monotonic
from typing import TYPE_CHECKING, Any, cast
import uuid
import zlib

import numpy as np
import pytest

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, Outcome, RunningEnvironment, Trajectory
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel

# The sim2 conftest.py fixtures, which a test of another package does not see.
from dimos.sim2.conftest import mujoco_usd, world  # noqa: F401
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.modules.sim import SimConfig, SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.state import entity_paths, measured_ns

if TYPE_CHECKING:
    from dimos.core.rpc_client import ModuleProxy

pytestmark = pytest.mark.self_hosted

# The physics step; an observation's sequence counts these, so it is the observation's sim time.
_PHYSICS_STEP_NS = SimConfig.model_fields["dt_ns"].default
# Every action and every settling observation advances simulated time by this much.
_STEP_NS = 100_000_000
# A day, so no host stall expires a push target; the simulator's command horizon is raised to match.
_TARGET_LIFETIME_NS = 24 * 60 * 60 * NS_PER_SECOND
# The test world's pusher: its slide joint, held by a stiff position servo, stepped forward one push step an action up to its reach (m).
_SLIDE = "world/world/left_mount/cartesian_pusher/joints/slide_x"
_SLIDE_KP = 200
_SLIDE_KD = 20
_PUSH_ACTIONS = 40
_PUSH_STEP_M = 0.02
_PUSH_REACH_M = 0.65
# The test world's +X goal region (m): x between its two bounds, |y| under its half width, z between its bounds (the box resting on the floor).
_GOAL_X = (0.15, 0.8)
_GOAL_HALF_WIDTH_Y = 0.2
_GOAL_Z = (0.03, 0.08)
# The last stretch of simulated time the box must stay in the goal (s).
_SETTLED_WINDOW_S = 0.5
# The most simulated time settle() watches after the pushes (s): long enough for the box to come to rest, then stay put for _SETTLED_WINDOW_S.
_SETTLE_WATCH_S = 1.0


class PushEvalConfig(EnvironmentConfig):
    oracle_path: Path


def _remaining(deadline: float) -> float | None:
    """Seconds left before the monotonic ``deadline``; None (no limit) for an infinite one."""
    if math.isinf(deadline):
        return None
    remaining = deadline - monotonic()
    if remaining <= 0:
        raise TimeoutError("simulation observation budget exhausted")
    return remaining


class PushEnvironment(Environment):
    config: PushEvalConfig

    def __init__(self, world: UsdModel, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._world = world
        self._sim: ModuleProxy | None = None
        self._rows: list[list[float]] = []
        # The newest published observation, and its arrival.
        self._observation: WorldState | None = None
        self._observed = threading.Condition()

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        if modules or requires_mcp:
            raise ValueError("this evaluation uses a scripted subject and its simulation blueprint")
        blueprint = SimModule.blueprint(
            scene=self._world,
            backend=MujocoBackend,
            dt_ns=_PHYSICS_STEP_NS,
            max_command_horizon_ns=_TARGET_LIFETIME_NS,
        ).global_config(
            viewer="none",
            transport="zenoh",
            n_workers=1,
            zenoh_domain="sim2-eval-" + uuid.uuid4().hex,
        )
        deployment = ModuleCoordinator.build(blueprint)
        self._resources.callback(deployment.stop)
        self._sim = deployment.get_instance(SimModule)
        self._rows.clear()
        self._observation = None
        transport = deployment.transports[("observations", WorldState)]
        self._resources.callback(transport.stop)
        self._resources.callback(transport.subscribe(self._receive))
        self._resources.callback(self._record)
        return RunningEnvironment(
            mcp_url="", streams=(), artifacts={"oracle": self.config.oracle_path}
        )

    def act(self, position: float, *, deadline: float) -> None:
        """Public robot action, then advance 100 ms, by the monotonic ``deadline``. Does not return private scene truth."""
        if self._sim is None:
            raise RuntimeError("environment not started")
        sim = self._sim
        state = sim.inspect.call_with_timeout(_remaining(deadline))
        slide = {path: entity for entity, path in entity_paths(state).items()}[_SLIDE]
        # Commands are stamped on the wall clock; how far physics got is counted in steps.
        end_step = state.sequence + _STEP_NS // _PHYSICS_STEP_NS
        sim.submit.call_with_timeout(
            _remaining(deadline),
            SimActions(
                timestamp=state.timestamp,
                source_id=zlib.crc32(b"eval"),
                apply_at_ns=measured_ns(state),
                duration_ns=_TARGET_LIFETIME_NS,
                joint_commands_length=1,
                joint_commands=[
                    JointCommand(
                        joint_id=slide,
                        position=position,
                        velocity=0,
                        effort=0,
                        kp=_SLIDE_KP,
                        kd=_SLIDE_KD,
                    )
                ],
            ),
        )
        self._observe_until(sim, end_step, deadline=deadline)

    def _receive(self, observation: WorldState) -> None:
        with self._observed:
            self._observation = observation
            self._observed.notify_all()

    def _observe_until(self, sim: "ModuleProxy", end_step: int, *, deadline: float) -> None:
        """Record the box from the first observation at or after physics step ``end_step``."""
        status = sim.status.call_with_timeout(_remaining(deadline))
        if status.get("status") == "fault":
            reason = status.get("error") or status.get("publication_error")
            raise RuntimeError(f"simulation failed during evaluation: {reason}")
        with self._observed:
            if not self._observed.wait_for(
                lambda: (self._observation is not None and self._observation.sequence >= end_step),
                timeout=_remaining(deadline),
            ):
                raise TimeoutError("simulation observation budget exhausted")
            observation = cast("WorldState", self._observation)
        pose = poses_by_id(observation)["world/world/box_mount/box/box"].position
        sim_time = observation.sequence * _PHYSICS_STEP_NS / NS_PER_SECOND
        self._rows.append([sim_time, pose.x, pose.y, pose.z])

    def settle(self, budget_s: float) -> None:
        if budget_s <= 0:
            return
        if self._sim is None:
            raise RuntimeError("environment not started")
        # Observe only: the subject's last target is never renewed.
        sim = self._sim
        # One wall deadline bounds the wait even if physics stalls; an infinite budget waits for the target sim time.
        deadline = math.inf if math.isinf(budget_s) else monotonic() + budget_s
        duration = round(min(budget_s, _SETTLE_WATCH_S) * NS_PER_SECOND)
        observed = len(self._rows)
        try:
            start = sim.inspect.call_with_timeout(_remaining(deadline)).sequence
            for elapsed in range(0, duration, _STEP_NS):
                end = start + min(elapsed + _STEP_NS, duration) // _PHYSICS_STEP_NS
                self._observe_until(sim, end, deadline=deadline)
        except TimeoutError:
            # The budget ends the observation; a case that never saw the world settle has no outcome to grade.
            if monotonic() < deadline or len(self._rows) == observed:
                raise

    def _record(self) -> None:
        self.config.oracle_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(self.config.oracle_path, box=np.asarray(self._rows))
        self._sim = None


def box_in_goal(outcome: Outcome) -> float:
    """Require the box to stay on the floor inside the target for the last _SETTLED_WINDOW_S simulated seconds, seen every step of it."""
    with np.load(outcome.artifacts["oracle"]) as data:
        rows = data["box"]
        if not len(rows):
            return 0.0
        times = rows[:, 0]
        window_start = times[-1] - _SETTLED_WINDOW_S
        if times[0] > window_start:
            return 0.0
        # From the last reading at or before the window's start, so the readings span all of it.
        tail = rows[np.searchsorted(times, window_start, side="right") - 1 :]
        # Times are sim time: a reading lands up to one step late, so a gap of two steps means a step went unseen.
        if np.diff(tail[:, 0]).max() >= 2 * _STEP_NS / NS_PER_SECOND:
            return 0.0
        return float(
            np.all(
                (tail[:, 1] > _GOAL_X[0])
                & (tail[:, 1] < _GOAL_X[1])
                & (np.abs(tail[:, 2]) < _GOAL_HALF_WIDTH_Y)
                & (tail[:, 3] > _GOAL_Z[0])
                & (tail[:, 3] < _GOAL_Z[1])
            )
        )


class ScriptedPusher(EvalSubject):
    def __init__(self, action: Callable[..., None], push: bool) -> None:
        super().__init__()
        self._action = action
        self._push = push

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        # The whole script shares the case's time limit.
        deadline = monotonic() + timeout_s
        for step in range(_PUSH_ACTIONS):
            self._action(
                min(_PUSH_REACH_M, step * _PUSH_STEP_M) if self._push else 0.0, deadline=deadline
            )
        trajectory = TrajectoryBuilder(inputs, name="scripted-pusher", model="none")
        return trajectory.build("answer")


def test_goal_needs_readings_across_the_whole_window(tmp_path):
    oracle = tmp_path / "oracle.npz"
    outcome = Outcome(
        trajectory=TrajectoryBuilder("", name="none", model="none").build(""),
        artifacts={"oracle": oracle},
    )
    in_goal = [0.5, 0.0, 0.05]
    spread = [[step / 10, *in_goal] for step in range(10)]
    np.savez(oracle, box=np.asarray(spread))
    assert box_in_goal(outcome) == 1.0
    # Readings bunched after a stall leave most of the window unseen.
    bunched = [[0.0, *in_goal]] + [[0.9 + step / 100, *in_goal] for step in range(5)]
    np.savez(oracle, box=np.asarray(bunched))
    assert box_in_goal(outcome) == 0.0


def test_actual_physical_outcome_grades_push_and_noop_differently(
    mujoco_usd, tmp_path, world, monkeypatch
):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    scores = []
    for name, push in (("push", True), ("do_nothing", False)):
        environment = PushEnvironment(world, oracle_path=tmp_path / name / "oracle.npz")
        case = EvalCase(
            id=name,
            inputs="Push the orange box into the +X goal region.",
            environment=environment,
            grade=box_in_goal,
            # Graded on sim time, so the case has no wall-clock budget.
            timeout_s=math.inf,
        )
        runner = EvalRunner(out_dir=tmp_path / name)
        result = runner.run([case], ScriptedPusher(environment.act, push))[0]
        assert not result.error
        scores.append(result.score)
    assert scores == [1.0, 0.0]
