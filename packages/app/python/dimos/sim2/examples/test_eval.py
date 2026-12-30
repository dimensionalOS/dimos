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

import numpy as np
import pytest

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, Outcome, RunningEnvironment, Trajectory
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.modules.sim import SimConfig, SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.state import entity_ids, hashed_id
from dimos.utils.usd_utils.pxr import load_pxr

if TYPE_CHECKING:
    from dimos.core.rpc_client import ModuleProxy

pytestmark = pytest.mark.self_hosted

# The physics step; an observation's header sequence counts these, so it is the observation's sim time.
_PHYSICS_STEP_NS = 2_000_000
# Every action and every settling observation advances simulated time by this much.
_STEP_NS = 100_000_000
# A push target lasts as long as the simulator accepts, so no host stall can expire it before its physics steps run; the next action replaces it.
_TARGET_LIFETIME_NS = SimConfig.model_fields["max_command_horizon_ns"].default


# The two fixtures of the sim2 conftest.py, which a test of another package does not see.
@pytest.fixture(scope="session")
def mujoco_usd() -> None:
    """Only native scene compilation needs this optional MuJoCo extension, loaded through load_pxr (after Drake)."""
    pytest.importorskip("pxr")
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)


@pytest.fixture
def world() -> UsdModel:
    fixtures = Path(dimos.sim2.description.__file__).parent / "fixtures"
    return UsdModel.from_file(fixtures / "pushers.usda")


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
        sample = state.header
        slide = entity_ids(state)["world/world/left_mount/cartesian_pusher/joints/slide_x"]
        # Commands are stamped on the wall clock; how far physics got is counted in steps.
        end_step = sample.sequence + _STEP_NS // _PHYSICS_STEP_NS
        sim.submit.call_with_timeout(
            _remaining(deadline),
            SimActions(
                header=SampleHeader(
                    time_ns=sample.time_ns,
                    source_id=hashed_id("eval"),
                    sequence=sample.sequence,
                ),
                apply_at_ns=sample.time_ns,
                duration_ns=_TARGET_LIFETIME_NS,
                joint_commands_length=1,
                joint_commands=[
                    JointCommand(
                        joint_id=slide, position=position, velocity=0, effort=0, kp=200, kd=20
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
                lambda: (
                    self._observation is not None and self._observation.header.sequence >= end_step
                ),
                timeout=_remaining(deadline),
            ):
                raise TimeoutError("simulation observation budget exhausted")
            observation = cast("WorldState", self._observation)
        pose = poses_by_id(observation)["world/world/box_mount/box/box"].position
        sim_time = observation.header.sequence * _PHYSICS_STEP_NS / 1e9
        self._rows.append([sim_time, pose.x, pose.y, pose.z])

    def settle(self, budget_s: float) -> None:
        if budget_s <= 0:
            return
        if self._sim is None:
            raise RuntimeError("environment not started")
        # Observe only: the subject's last target is never renewed.
        sim = self._sim
        # One wall deadline bounds the whole wait, even if physics stops advancing.
        deadline = monotonic() + budget_s
        duration = round(min(budget_s, 1.0) * 1e9)
        observed = len(self._rows)
        try:
            start = sim.inspect.call_with_timeout(_remaining(deadline)).header.sequence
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
    """Require the box to stay on the floor inside the target for the last .5 simulated seconds, seen every step of it."""
    with np.load(outcome.artifacts["oracle"]) as data:
        rows = data["box"]
        if not len(rows):
            return 0.0
        times = rows[:, 0]
        window_start = times[-1] - 0.5
        if times[0] > window_start:
            return 0.0
        # From the last reading at or before the window's start, so the readings span all of it.
        tail = rows[np.searchsorted(times, window_start, side="right") - 1 :]
        # Times are sim time: a reading lands up to one step late, so a gap of two steps means a step went unseen.
        if np.diff(tail[:, 0]).max() >= 2 * _STEP_NS / 1e9:
            return 0.0
        return float(
            np.all(
                (tail[:, 1] > 0.15)
                & (tail[:, 1] < 0.8)
                & (np.abs(tail[:, 2]) < 0.2)
                & (tail[:, 3] > 0.03)
                & (tail[:, 3] < 0.08)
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
        for step in range(40):
            self._action(min(0.65, step * 0.02) if self._push else 0.0, deadline=deadline)
        trajectory = TrajectoryBuilder(inputs, name="scripted-pusher", model="none")
        return trajectory.build("answer")


def test_settling_never_renews_the_last_target(tmp_path, world, mocker):
    environment = PushEnvironment(world, oracle_path=tmp_path / "oracle.npz")
    sim = environment._sim = mocker.Mock()
    sim.inspect.call_with_timeout.return_value.header.sequence = 0
    mocker.patch(f"{__name__}.monotonic", return_value=0.0)
    observe = mocker.patch.object(environment, "_observe_until")
    environment.settle(0.25)
    # Physics steps at 100, 200 and 250 ms of sim time.
    assert [call.args[1] for call in observe.call_args_list] == [50, 100, 125]
    sim.submit.assert_not_called()


def test_stalled_simulation_does_not_renew_the_settling_budget(tmp_path, world, mocker):
    environment = PushEnvironment(world, oracle_path=tmp_path / "oracle.npz")
    sim = environment._sim = mocker.Mock()
    sim.inspect.call_with_timeout.return_value.header.sequence = 0
    sim.status.call_with_timeout.return_value = {"status": "running"}
    # No observation arrives, and the budget is spent by the time the wait for one begins.
    mocker.patch(f"{__name__}.monotonic", side_effect=[0, 0, 0.125, 0.25, 0.25])
    # A stall through the whole budget leaves nothing to grade, so it fails the case.
    with pytest.raises(TimeoutError):
        environment.settle(0.25)
    sim.inspect.call_with_timeout.assert_called_once_with(0.25)
    sim.status.call_with_timeout.assert_called_once_with(0.125)
    assert not environment._rows
    sim.submit.assert_not_called()


def test_settling_propagates_physics_failures(tmp_path, world, mocker):
    environment = PushEnvironment(world, oracle_path=tmp_path / "oracle.npz")
    sim = environment._sim = mocker.Mock()
    sim.inspect.call_with_timeout.return_value.header.sequence = 0
    mocker.patch(f"{__name__}.monotonic", return_value=0.0)
    sim.status.call_with_timeout.return_value = {
        "status": "fault",
        "time_ns": 0,
        "error": "solver failure",
    }
    with pytest.raises(RuntimeError, match="solver failure"):
        environment.settle(1.0)
    assert not environment._rows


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
