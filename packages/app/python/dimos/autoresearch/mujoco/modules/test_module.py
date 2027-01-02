# Copyright 2026-2027 Dimensional Inc.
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

"""The autoresearch module over a fake bench: the sim, the arm, the recorder and the
scene are fakes, the candidate programs run in a real subprocess on the fake
backend, and a feeder thread plays the bench's pose and joint streams."""

from collections.abc import Iterator, Mapping
from dataclasses import dataclass, field
import json
from pathlib import Path
import threading
import time
from typing import Any
from unittest.mock import call
from uuid import uuid4

import numpy as np
import pytest
import pytest_mock

from dimos.autoresearch.mujoco.modules.module import AutoresearchModule, bus_env
from dimos.autoresearch.mujoco.prompt import RoundBudget
from dimos.autoresearch.mujoco.status import AutoresearchStatus
from dimos.autoresearch.mujoco.trial import ArmTrialRecord
from dimos.autoresearch.mujoco.world import PlacementBounds
from dimos.autoresearch.session import Evaluation, Session, Split, Trial
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.global_config import GlobalConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.episode_monitor import EpisodeCommand
from dimos.manipulation.code_policy._test_helpers import FAKE_BACKEND
from dimos.manipulation.code_policy.api import RunStoppedError
from dimos.manipulation.code_policy.backend import PENDING_BOX_SUFFIX, program_box
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSnapshot,
    OperationStatus,
    PlanningGroupInfo,
    PlanningGroupState,
)
from dimos.manipulation.planning.spec.models import PlanningGroupID
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.robot.manipulators.damiao._damiao_test_helpers import LocalTransport
from dimos.simulation.engines.protocols.sim_scene_spec import BodyPlacement
from dimos.utils.testing.waiting import wait_until

JOINTS = [f"arm/joint{i}" for i in range(1, 8)]
HOME = [0.0, -1.87, 2.15, -1.85, 0.0, 0.0]
PROGRAM = "def run(robot, task):\n    robot.arm.home()\n"
ENDLESS = "def run(robot, task):\n    while True:\n        robot.arm.joints()\n"
EVIDENCE = dict(
    stage="done",
    status="completed",
    duration_s=1.0,
    trace="trace.jsonl",
    start_ts=0.0,
    episode=0,
    backend="fake",
)
BOUNDS = PlacementBounds(x=(0.18, 0.30), y=(0.08, 0.20), z=0.02, yaw=(-0.7, 0.7))


class FakeBench:
    """The bench's state: where the cube is, the arm's joints, and what the autoresearch module
    asked of the sim, the arm and the controller. A reset puts the arm at home.
    The cube rises 10 cm at the after-snapshot (the second cancel) of every
    reset whose number is in ``lift_on``."""

    def __init__(self) -> None:
        self.cube = (0.26, 0.11, 0.02)
        self.joints = [*HOME, 0.0]
        self.resets: list[Mapping[str, BodyPlacement]] = []
        self.homes = 0
        self.grippers: list[float] = []
        self.cancels = 0
        self.cancels_since_reset = 0
        self.lift_on: set[int] = set()

    def reset(self, placements: Mapping[str, BodyPlacement] | None = None) -> bool:
        assert placements is not None
        self.resets.append(dict(placements))
        x, y, z, _ = placements["cube"]
        self.cube = (x, y, z)
        self.joints[:6] = HOME
        self.cancels_since_reset = 0
        return True

    def lift_if_due(self) -> None:
        self.cancels += 1
        self.cancels_since_reset += 1
        if self.cancels_since_reset == 2 and len(self.resets) in self.lift_on:
            x, y, z = self.cube
            self.cube = (x, y, z + 0.1)


class FakeArm:
    """The planner as the autoresearch module's Arm SDK sees it: its state, presets and gripper."""

    def __init__(self, bench: FakeBench) -> None:
        self.bench = bench

    def list_planning_groups(self) -> tuple[PlanningGroupInfo, ...]:
        return (PlanningGroupInfo("arm", tuple(JOINTS[:6]), "world", "gripper_base", True),)

    def get_state(self) -> ManipulationSnapshot:
        return ManipulationSnapshot(
            timestamp=time.time(),
            operation_status=OperationStatus.IDLE,
            error=None,
            has_pending_plan=False,
            execution_status=ExecutionStatus.IDLE,
            groups={
                "arm": PlanningGroupState(
                    joints=JointState(name=JOINTS[:6], position=self.bench.joints[:6]),
                    end_effector_pose=PoseStamped(frame_id="world"),
                    gripper_position=0.0,
                    joint_presets={"home": JointState(name=JOINTS[:6], position=HOME)},
                )
            },
        )

    def set_gripper_position(
        self, position: float, planning_group: PlanningGroupID | None = None
    ) -> CommandResult:
        self.bench.grippers.append(position)
        return CommandResult(CommandStatus.SUCCEEDED)

    def cancel(self) -> ExecutionResult:
        self.bench.lift_if_due()
        return ExecutionResult(ExecutionStatus.NO_EXECUTION)


class FakeControl:
    """The controller as the autoresearch module sees it: a trajectory lands at once."""

    def __init__(self, bench: FakeBench) -> None:
        self.bench = bench

    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        target = dict(zip(trajectory.joint_names, trajectory.points[-1].positions, strict=True))
        self.bench.joints[:6] = [target[name] for name in JOINTS[:6]]
        self.bench.homes += 1
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)


class FakeMonitor:
    def __init__(self) -> None:
        self.events: list[EpisodeCommand] = []
        self.saved = 0
        self.ts = 1234.5

    def get_status(self) -> EpisodeStatus:
        return EpisodeStatus(
            ts=self.ts, state="idle", episodes_saved=self.saved, episodes_discarded=0
        )

    def command(self, event: EpisodeCommand) -> EpisodeStatus:
        self.events.append(event)
        self.saved += event == "save"
        return self.get_status()


class FakeMcp:
    def mcp_url(self) -> str:
        return "http://autoresearch/mcp"


class FakeBoxFilter:
    def __init__(self) -> None:
        self.boxes: set[str] = set()

    def set_box(self, name: str, pose: object, size: object, frame_id: str | None = None) -> bool:
        self.boxes.add(name)
        return True

    def clear_box(self, name: str) -> bool:
        removed = name in self.boxes
        self.boxes.discard(name)
        return removed


class FakeScene:
    def scan(self, names: list[str], window_s: float = 10.0) -> list[dict[str, Any]]:
        return [{"id": "0", "label": "cube", "position": [0.2, 0.1, 0.02], "size": [0.04] * 3}]


@dataclass
class Autoresearch:
    module: AutoresearchModule
    bench: FakeBench
    monitor: FakeMonitor
    dir: Path
    statuses: list[AutoresearchStatus] = field(default_factory=list)

    @property
    def session(self) -> Session:
        return Session(self.dir)

    def done(self) -> bool:
        # The trial thread clears this last, after its final status and stop_tool.
        return self.module._thread is None


@pytest.fixture
def autoresearch(tmp_path: Path, mocker: pytest_mock.MockerFixture) -> Iterator[Autoresearch]:
    bench, monitor = FakeBench(), FakeMonitor()
    module = AutoresearchModule(
        session_dir=tmp_path / "lift",
        task="lift the cube",
        judge_body="cube",
        place_body="bowl",
        placement_bounds=BOUNDS,
        budget=RoundBudget(
            iterations=1, candidates_per_round=2, dev_trials=2, heldout_trials=1, threshold=0.8
        ),
        program_timeout_s=60.0,
        backend_factory=FAKE_BACKEND,
    )
    module._sim = bench
    module._arm = FakeArm(bench)
    module._control = FakeControl(bench)
    module._box_filter = FakeBoxFilter()
    module._episodes = monitor
    module._scene = FakeScene()
    module._mcp_server = FakeMcp()
    mocker.patch.object(module, "start_tool")
    mocker.patch.object(module, "stop_tool")
    poses: LocalTransport[TFMessage] = LocalTransport()
    joints: LocalTransport[JointState] = LocalTransport()
    maps: LocalTransport[PointCloud2] = LocalTransport()
    frames: LocalTransport[Image] = LocalTransport()
    module.body_poses.transport = poses
    module.coordinator_joint_state.transport = joints
    module.voxel_map.transport = maps
    module.color_image.transport = frames
    autoresearch = Autoresearch(module, bench, monitor, tmp_path / "lift")
    module.autoresearch_status.subscribe(
        lambda msg: autoresearch.statuses.append(AutoresearchStatus.model_validate_json(msg.data))
    )
    stop = threading.Event()

    def feed() -> None:
        while not stop.is_set():
            x, y, z = bench.cube
            poses.publish(
                TFMessage(
                    Transform(Vector3(x, y, z), Quaternion(), "world", "cube"),
                    Transform(Vector3(0.36, 0.0, 0.0), Quaternion(), "world", "bowl"),
                )
            )
            joints.publish(JointState(name=JOINTS, position=list(bench.joints)))
            maps.publish(PointCloud2(ts=time.time()))
            frames.publish(Image(data=np.zeros((4, 4, 3), np.uint8), format=ImageFormat.RGB))
            time.sleep(0.02)

    feeder = threading.Thread(target=feed, daemon=True)
    feeder.start()
    try:
        module.start()
        yield autoresearch
    finally:
        try:
            module.stop()
        finally:
            stop.set()
            feeder.join()


def test_a_program_joins_this_stack_over_an_inherited_domain(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("DIMOS_DOMAIN_ID", "another-stack")
    monkeypatch.setenv("ZENOH_DOMAIN", "another-stack")
    env = bus_env(GlobalConfig(domain_id="this-stack"))
    assert env["DIMOS_DOMAIN_ID"] == "this-stack" and "ZENOH_DOMAIN" not in env


def test_start_homes_the_arm_and_opens_the_session(autoresearch: Autoresearch) -> None:
    assert (
        autoresearch.session.info().status == "idle"
        and autoresearch.session.info().task == "lift the cube"
    )
    assert (autoresearch.bench.homes, autoresearch.bench.grippers) == (1, [1.0])
    assert [status.state for status in autoresearch.statuses] == ["idle"]
    task = json.loads(autoresearch.module.task())
    assert task["budget"]["candidates_left"] == 2 and "robot.arm.move_pose" in task["api"]
    scene = json.loads(autoresearch.module.scene())
    assert scene["objects"] == [{"name": "cube", "position": [0.2, 0.1, 0.02], "size": [0.04] * 3}]
    assert Path(scene["keyframe"]).is_file()


def test_run_returns_at_once_then_records_every_dev_trial_and_releases_the_tool(
    autoresearch: Autoresearch,
) -> None:
    autoresearch.bench.lift_on = {2}
    candidate = autoresearch.module.submit(PROGRAM, "home is enough")
    assert autoresearch.module.run(candidate).startswith("started candidate 1 on 2 dev trials")
    assert autoresearch.module.start_tool.call_args_list == [call("run")]  # type: ignore[attr-defined]
    assert (
        autoresearch.module.run(candidate)
        == "a run is in progress; wait for its results or call stop_run first"
    )
    wait_until(lambda: autoresearch.session.info().status == "running", timeout=5.0)
    wait_until(autoresearch.done, timeout=60.0)

    records = [ArmTrialRecord.from_record(r) for r in autoresearch.session.results(candidate)]
    assert [(r.split, r.index, r.success, r.stage) for r in records] == [
        ("dev", 0, False, "reach"),
        ("dev", 1, True, "done"),
    ]
    assert (records[1].episode, records[1].start_ts) == (0, autoresearch.monitor.ts)
    assert autoresearch.monitor.events == ["start", "discard", "start", "save"]
    assert autoresearch.module.stop_tool.call_args_list == [call("run")]  # type: ignore[attr-defined]
    assert autoresearch.session.info().status == "idle"
    assert [(s.state, s.busy, s.trial) for s in autoresearch.statuses[1:]] == [
        ("running", True, 0),
        ("running", True, 1),
        ("idle", False, None),
    ]
    assert (autoresearch.statuses[-1].dev_passed, autoresearch.statuses[-1].dev_trials) == (1, 2)
    # Each dev trial starts from its own seeded placement, with the arm sent home after it.
    assert [placement["cube"][:2] for placement in autoresearch.bench.resets] == [
        autoresearch.module.config.placement_bounds.sample(0)[:2],
        autoresearch.module.config.placement_bounds.sample(1)[:2],
    ]
    assert autoresearch.bench.homes == 3
    results = json.loads(autoresearch.module.results(candidate))
    assert results["dev"] == {"dev_passed": 1, "dev_trials": 2} and not results["running"]
    assert Path(results["trials"][1]["trace"]).is_file()
    assert json.loads(autoresearch.module.leaderboard())[0]["dev_rate"] == 0.5
    assert autoresearch.module.run(candidate) == "candidate 1 has already run every dev trial"
    with pytest.raises(RuntimeError, match="freeze"):
        autoresearch.module.run(candidate, "heldout")


@pytest.mark.parametrize("stopper", ["stop_run", "stop"])
def test_stopping_retains_attempt_evidence_and_requires_recovery(
    autoresearch: Autoresearch, stopper: str
) -> None:
    candidate = autoresearch.module.submit(ENDLESS, "never ends")
    autoresearch.module.run(candidate)
    trace = autoresearch.session.candidate_dir(candidate) / "trials" / "dev-00" / "trace.jsonl"
    wait_until(lambda: trace.is_file() and trace.read_text() != "", timeout=60.0)
    cancels = autoresearch.bench.cancels

    getattr(autoresearch.module, stopper)()

    assert autoresearch.module._thread is None
    assert autoresearch.bench.cancels > cancels
    assert autoresearch.session.results(candidate) == []
    [attempt] = autoresearch.session.attempts(candidate)
    assert attempt.status == "failed"
    assert attempt.error is not None
    assert trace.is_file()
    result = json.loads(autoresearch.module.results(candidate))
    assert result["attempts"][0]["status"] == "failed"
    with pytest.raises(RuntimeError, match="recovery"):
        autoresearch.session.evaluate(
            candidate, "dev", lambda trial: pytest.fail("must not execute")
        )
    assert autoresearch.monitor.events == ["start", "discard"]
    assert autoresearch.session.info().status == "idle"
    assert autoresearch.module.stop_tool.call_args_list[0] == call("run")  # type: ignore[attr-defined]
    assert not autoresearch.module.status().busy and autoresearch.module.status().error is None


@pytest.mark.parametrize("reset_failure", [False, TimeoutError("reset acknowledgement lost")])
def test_failed_reset_prevents_program_launch_and_requires_recovery(
    autoresearch, mocker, reset_failure
):
    reset = mocker.patch.object(autoresearch.bench, "reset", side_effect=[reset_failure])
    launch = mocker.patch("dimos.autoresearch.mujoco.trial.run_program")
    candidate = autoresearch.module.submit(PROGRAM, "must wait for a confirmed reset")
    autoresearch.module.run(candidate)
    wait_until(lambda: autoresearch.module._thread is None, timeout=5.0)

    launch.assert_not_called()
    assert autoresearch.monitor.events == []
    assert autoresearch.session.results(candidate) == []
    [attempt] = autoresearch.session.attempts(candidate)
    assert attempt.status == "failed" and "reset" in attempt.error
    assert json.loads(autoresearch.module.results(candidate))["attempts"][0]["status"] == "failed"

    autoresearch.module.run(candidate)
    wait_until(lambda: autoresearch.module._thread is None, timeout=5.0)
    assert reset.call_count == 1
    launch.assert_not_called()
    assert len(autoresearch.session.attempts(candidate)) == 1
    assert "Unresolved evaluation" in autoresearch.module.status().error


@pytest.mark.parametrize(
    ("cancel", "failure", "expected"),
    [
        (ExecutionStatus.UNCERTAIN, RunStoppedError("stopped"), ["UNCERTAIN"]),
        (ExecutionStatus.ABORTED, RuntimeError("broker failed"), ["broker failed"]),
        (ExecutionStatus.FAULT, RuntimeError("broker failed"), ["FAULT", "broker failed"]),
    ],
)
def test_stop_reports_unconfirmed_cancellation_and_broker_failure(
    autoresearch: Autoresearch,
    mocker: pytest_mock.MockerFixture,
    cancel: ExecutionStatus,
    failure: Exception,
    expected: list[str],
) -> None:
    module = autoresearch.module
    started = threading.Event()

    def interrupted(*args: object) -> None:
        started.set()
        assert module._stop.wait(10.0)
        raise failure

    mocker.patch("dimos.autoresearch.mujoco.trial.run_program", interrupted)
    candidate = module.submit(ENDLESS, "never ends")
    module.run(candidate)
    assert started.wait(10.0)
    mocker.patch.object(module._arm, "cancel", return_value=ExecutionResult(cancel))

    with pytest.raises(RuntimeError) as raised:
        module.stop_run()

    assert all(message in str(raised.value) for message in expected)
    assert module.status().error == str(raised.value)
    assert autoresearch.session.results(candidate) == []
    assert autoresearch.monitor.events == ["start", "discard"]


def test_stop_reports_its_error_even_if_another_run_clears_status(
    autoresearch: Autoresearch, mocker: pytest_mock.MockerFixture
) -> None:
    module = autoresearch.module
    started = threading.Event()
    next_started = threading.Event()

    def interrupted(*args: object) -> None:
        started.set()
        assert module._stop.wait(10.0)
        raise RuntimeError("broker failed")

    mocker.patch("dimos.autoresearch.mujoco.trial.run_program", interrupted)
    candidate = module.submit(ENDLESS, "never ends")
    module.run(candidate)
    assert started.wait(10.0)

    # Simulate a concurrent run() resetting status.error right after _trials exits.
    assert module._thread is not None
    orig_join = module._thread.join

    def join_then_reset(timeout: float | None = None) -> None:
        orig_join(timeout)
        module._publish(error=None)
        next_started.set()

    mocker.patch.object(module._thread, "join", side_effect=join_then_reset)

    with pytest.raises(RuntimeError, match="broker failed"):
        module.stop_run()
    assert next_started.is_set()


def test_retry_recovers_orphaned_exclusion_across_fresh_trial_dir_and_preserves_foreign_box(
    autoresearch: Autoresearch,
) -> None:
    module = autoresearch.module
    box_filter = module._box_filter
    assert isinstance(box_filter, FakeBoxFilter)
    candidate_1 = module.submit(PROGRAM, "first attempt")
    orphaned_run = uuid4().hex
    foreign_box = program_box("cube", uuid4().hex)
    orphaned_box = program_box("cube", orphaned_run)
    failed_dir = autoresearch.session.candidate_dir(candidate_1) / "trials" / "dev-00"
    failed_dir.mkdir(parents=True)
    pending = failed_dir / f"{orphaned_run}{PENDING_BOX_SUFFIX}"
    pending.write_text(json.dumps([orphaned_box]))
    box_filter.boxes = {orphaned_box, foreign_box}

    # Retrying candidate 1 allocates a fresh trial directory (dev-00-<rand>) and still recovers dev-00.
    module.run(candidate_1)
    wait_until(autoresearch.done, timeout=60.0)

    assert box_filter.boxes == {foreign_box}
    assert not pending.exists()
    assert len(autoresearch.session.results(candidate_1)) == 2


def test_freeze_runs_the_heldout_trials_and_scores_the_session(autoresearch: Autoresearch) -> None:
    autoresearch.bench.lift_on = {1}
    candidate = autoresearch.module.submit(PROGRAM, "home is enough")
    assert autoresearch.module.freeze(candidate).startswith(
        "frozen candidate 1; running 1 held-out trials"
    )
    wait_until(lambda: autoresearch.session.info().status == "scored", timeout=60.0)

    info = autoresearch.session.info()
    assert (info.status, info.heldout_score, info.frozen_candidate) == ("scored", 1.0, 1)
    [record] = [ArmTrialRecord.from_record(r) for r in autoresearch.session.results(candidate)]
    assert (record.split, record.index, record.success) == ("heldout", 0, True)
    wait_until(autoresearch.done, timeout=5.0)
    assert (autoresearch.statuses[-1].state, autoresearch.statuses[-1].heldout_rate) == (
        "scored",
        1.0,
    )
    assert autoresearch.module.stop_tool.call_args_list == [call("run")]  # type: ignore[attr-defined]
    with pytest.raises(RuntimeError, match="scored"):
        autoresearch.module.submit(PROGRAM, "too late")


def test_start_actor_runs_it_on_a_thread_and_reports_how_it_ended(
    autoresearch: Autoresearch, mocker: pytest_mock.MockerFixture
) -> None:
    seen: dict[str, object] = {}
    finish = threading.Event()

    def fake(
        mcp_url: str,
        session: Session,
        model: str,
        provider: str,
        max_steps: int,
        *,
        timeout_s: float,
        run_dir: Path,
        stop: threading.Event,
    ) -> object:
        seen.update(mcp_url=mcp_url, model=model, provider=provider, run_dir=run_dir)
        assert finish.wait(10.0)
        return TrajectoryBuilder("go", name="t", model=model).build("answer")

    mocker.patch("dimos.autoresearch.mujoco.modules.module.run_actor", fake)
    status = AutoresearchStatus.model_validate_json(autoresearch.module.start_actor())
    assert (status.actor, status.actor_model, status.actor_provider) == (
        "running",
        "claude-sonnet-4-5",
        "anthropic",
    )
    finish.set()
    wait_until(lambda: autoresearch.statuses[-1].actor == "done", timeout=5.0)
    assert seen == {
        "mcp_url": "http://autoresearch/mcp",
        "model": "claude-sonnet-4-5",
        "provider": "anthropic",
        "run_dir": autoresearch.dir / "actor",
    }
    assert [(s.actor, s.actor_error) for s in autoresearch.statuses[1:]] == [
        ("running", None),
        ("done", None),
    ]
    assert autoresearch.session.info().status == "idle"

    mocker.patch(
        "dimos.autoresearch.mujoco.modules.module.run_actor",
        side_effect=RuntimeError("OPENAI_API_KEY is not set"),
    )
    autoresearch.module.start_actor("gpt-5.6-luna", "openai")
    wait_until(lambda: autoresearch.module.status().actor == "failed", timeout=5.0)
    status = autoresearch.module.status()
    assert (status.actor_model, status.actor_provider, status.actor_error) == (
        "gpt-5.6-luna",
        "openai",
        "RuntimeError: OPENAI_API_KEY is not set",
    )
    with pytest.raises(ValueError, match="provider"):
        autoresearch.module.start_actor(provider="mistral")


def test_stop_actor_ends_a_running_actor(
    autoresearch: Autoresearch, mocker: pytest_mock.MockerFixture
) -> None:
    def fake(*args: object, stop: threading.Event, **kwargs: object) -> object:
        stop.wait(10.0)
        return TrajectoryBuilder("go", name="t", model="m").build("error", error="killed")

    mocker.patch("dimos.autoresearch.mujoco.modules.module.run_actor", fake)
    autoresearch.module.start_actor()
    with pytest.raises(RuntimeError, match="running"):
        autoresearch.module.start_actor()

    status = AutoresearchStatus.model_validate_json(autoresearch.module.stop_actor())

    assert (status.actor, status.actor_error) == ("idle", None)
    assert autoresearch.module._actor_thread is None
    assert AutoresearchStatus.model_validate_json(autoresearch.module.stop_actor()).actor == "idle"


def _restarted(
    first: AutoresearchModule, mocker: pytest_mock.MockerFixture, **changes: Any
) -> AutoresearchModule:
    """A module of a new stack on ``first``'s session folder, after ``first``'s process died."""
    first.stop()
    settings = first.config.model_dump(
        include={
            "session_dir",
            "task",
            "judge_body",
            "place_body",
            "placement_bounds",
            "program_timeout_s",
            "judge",
        }
    )
    module = AutoresearchModule(**{**settings, "backend_factory": FAKE_BACKEND, **changes})
    for name in ("_sim", "_arm", "_control", "_box_filter", "_episodes", "_scene", "_mcp_server"):
        setattr(module, name, getattr(first, name))
    for name in ("body_poses", "coordinator_joint_state", "voxel_map", "color_image"):
        getattr(module, name).transport = getattr(first, name).transport
    mocker.patch.object(module, "start_tool")
    mocker.patch.object(module, "stop_tool")
    return module


@pytest.mark.parametrize("split", ["dev", "heldout"])
def test_a_new_stack_resumes_at_the_first_unfinished_trial(
    autoresearch: Autoresearch, mocker: pytest_mock.MockerFixture, split: Split
) -> None:
    session = autoresearch.session
    candidate = autoresearch.module.submit(PROGRAM, "home is enough")
    finished = Evaluation(score=1.0, evidence=EVIDENCE)
    count = {"dev": 2, "heldout": 1}[split]
    if split == "heldout":
        session.freeze(candidate)

    def died(trial: Trial) -> Evaluation:
        if trial.index == count - 1:
            raise SystemExit("the stack died")
        return finished

    with pytest.raises(SystemExit):
        session.evaluate(candidate, split, died)
    if split == "dev":
        session._set_phase("running")  # a killed process never clears it

    module = _restarted(autoresearch.module, mocker)
    module.start()
    try:
        assert module.status().state == ("idle" if split == "dev" else "frozen")
        assert json.loads(module.task())["budget"]["dev_trials"] == 2  # the saved budget
        interrupted = next(a for a in session.attempts(candidate) if a.status == "failed")
        with pytest.raises(RuntimeError, match="confirm_recovery"):
            session.evaluate(candidate, split, died)
        session.confirm_recovery(candidate, interrupted.trial.directory, "Test bench reset")
        assert module.run(candidate, split).startswith(f"started candidate 1 on 1 {split} trials")
        wait_until(lambda: module._thread is None, timeout=60.0)
        assert [r.index for r in session.results(candidate)] == list(range(count))
        assert session.info().status == ("idle" if split == "dev" else "scored")
    finally:
        module.stop()


@pytest.mark.parametrize(
    ("changes", "mismatch"),
    [
        ({"task": "stack the cubes", "judge": "place"}, "task, success_rule"),
        ({"placement_bounds": BOUNDS.model_copy(update={"x": (0.20, 0.30)})}, "placement_bounds"),
        ({"program_timeout_s": 120.0}, "program_timeout_s"),
    ],
)
def test_a_session_of_another_experiment_is_not_resumed(
    autoresearch: Autoresearch,
    mocker: pytest_mock.MockerFixture,
    changes: dict[str, Any],
    mismatch: str,
) -> None:
    saved = autoresearch.session.info()
    module = _restarted(autoresearch.module, mocker, **changes)
    try:
        with pytest.raises(ValueError, match=f"another {mismatch}"):
            module.start()
    finally:
        mocker.patch.object(module, "_stop_actor")
        module.stop()
    assert autoresearch.session.info() == saved


def test_a_blueprint_without_the_scene_settings_fails_at_build(tmp_path: Path) -> None:
    blueprint = AutoresearchModule.blueprint(session_dir=tmp_path / "s", task="lift it")
    with pytest.raises(BlueprintConfigError) as error:
        BlueprintConfigParser(blueprint).parse([], environ={})
    for field_name in ("judge_body", "place_body", "placement_bounds"):
        assert f"{field_name}: Field required" in str(error.value)


@pytest.mark.parametrize("program", ["import os\ndef run(robot, task): pass", "def main(): pass"])
def test_arm_submit_requires_an_arm_program(autoresearch: Autoresearch, program: str) -> None:
    with pytest.raises(ValueError):
        autoresearch.module.submit(program, "outside the arm API")
    assert autoresearch.session.candidates() == []
