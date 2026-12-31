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

"""Offline unit tests: scorers, cases, environments, agents, runner artifacts.

No network, no robot, no LLM — chat models are fakes, the MCP tool set is a
stub, and runner environments implement the same lifecycle as real environments.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from datetime import datetime
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any

from langchain_core.language_models.fake_chat_models import (
    FakeListChatModel,
    FakeMessagesListChatModel,
)
from langchain_core.messages import AIMessage, HumanMessage, ToolMessage
import numpy as np
from pydantic import ValidationError
import pytest
from pytest_mock import MockerFixture

from dimos.agents.mcp.constants import TURN_FAILED_KEY
from dimos.core.transport import PubSubTransport
from dimos.core.transport_factory import make_transport
from dimos.evals.agents.agent_adapter import AgentAdapter, _Turn
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.blind import BLIND_BLOCK, Blind
from dimos.evals.agents.dimos_agent import DimosAgentAdapter
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.agents.pi import PiAdapter
from dimos.evals.agents.question_answer import QuestionAnswer
from dimos.evals.cli import load_agent
from dimos.evals.constants import RAW_README
from dimos.evals.environments.base import Environment
from dimos.evals.environments.dataset import Dataset
from dimos.evals.environments.dimsim import DimSimEnvironment
from dimos.evals.environments.image_file import ImageFile
from dimos.evals.environments.live import LiveEnvironment
from dimos.evals.guide import PYTHON_API_GUIDE
from dimos.evals.module import list_agents
from dimos.evals.runner import EvalRunner, forbidden_call, summarize
from dimos.evals.scorers import (
    choice,
    exact,
    final,
    first_number,
    floor,
    hung_tool,
    inside,
    lifted,
    mean,
    opened_door,
    placed_can,
    ramp,
    seated_nut,
    stacked_on,
    within,
    yes_no,
)
from dimos.evals.suites import (
    dimsim_apartment_qa,
    dimsim_house,
    dimsim_pointcloud_mapping,
    examples,
    go2_smoke,
    go2_vqa,
    mujoco_xarm,
    robosuite,
)
from dimos.evals.suites.dimsim_pointcloud_mapping import N_ROOMS, ROOMS, grade_rooms
from dimos.evals.types import (
    EvalCase,
    EvalResult,
    Metrics,
    Observation,
    ObservationResult,
    Outcome,
    RunningEnvironment,
    ToolCall,
    Trajectory,
    recording,
)
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3, make_vector3
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


def _pose(x: float, y: float) -> PoseStamped:
    return PoseStamped(
        position=make_vector3(x, y, 0.0),
        orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
        frame_id="world",
    )


def _sim(**kwargs: Any) -> DimSimEnvironment:
    return DimSimEnvironment(
        blueprint=["unitree-go2", "mcp-server", "unitree-skill-container"], **kwargs
    )


def _trajectory(answer: str, raw: Path, timed_out: bool = False) -> Trajectory:
    trajectory = TrajectoryBuilder("?", name="fake", model="fake")
    trajectory.step(message=answer, request=raw / "r", response=raw / "s")
    return trajectory.build("timeout" if timed_out else "answer")


def _assert_atif(doc: dict[str, Any]) -> None:
    """What Harbor's validator checks: required fields, 1-based sequential
    step ids, observations answering calls the step made, no nulls."""
    assert doc["schema_version"] == "ATIF-v1.7"
    assert {"name", "version", "model_name"} <= doc["agent"].keys()
    assert [s["step_id"] for s in doc["steps"]] == list(range(1, len(doc["steps"]) + 1))
    for step in doc["steps"]:
        assert {"timestamp", "source", "message"} <= step.keys()
        called = {c["tool_call_id"] for c in step.get("tool_calls", [])}
        assert all(
            r["source_call_id"] in called for r in step.get("observation", {}).get("results", [])
        )
    assert "final_metrics" in doc and "null" not in json.dumps(doc)


class FakeEnvironment(Environment):
    """A frozen recording that records lifecycle calls."""

    def __init__(self, path: Path, calls: list[str]) -> None:
        super().__init__(agent_artifacts=("recording",))
        self.path = path
        self.calls = calls
        self.settled_budget: float | None = None

    def preflight(self, agent: Any) -> None:
        self.calls.append("preflight")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        self.calls.append("start")
        return RunningEnvironment(mcp_url="", streams=(), artifacts={"recording": self.path})

    def settle(self, budget_s: float) -> None:
        self.calls.append("settle")
        self.settled_budget = budget_s

    def stop(self) -> None:
        self.calls.append("stop")
        super().stop()


class FakeAgent(EvalSubject):
    """Replies with a canned answer or timeout."""

    def __init__(self, answer: str = "", timed_out: bool = False) -> None:
        super().__init__()
        self.answer, self.timed_out = answer, timed_out

    def available_tools(self, environment_tools: tuple[str, ...]) -> tuple[str, ...]:
        return ("fake_tool",)

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        return _trajectory(self.answer, run_dir / "raw", timed_out=self.timed_out)


def test_scorer_math() -> None:
    assert exact(6, 6) == 1.0
    assert exact("yes", "no") == 0.0
    assert within(2.0)(10.0, 10.0) == 1.0
    assert within(2.0)(10.0, 11.0) == 0.5
    assert within(2.0)(10.0, 13.0) == 0.0
    assert ramp(0.0, band=2.0) == 1.0
    assert ramp(1.0, band=2.0) == 0.5
    assert ramp(5.0, band=2.0) == 0.0
    assert final([0.1, 0.9]) == 0.9
    assert floor([0.4, 0.2, 0.8]) == 0.2
    assert mean([0.0, 1.0]) == 0.5


def test_parsers() -> None:
    assert first_number("about 12.5 meters") == 12.5
    assert first_number("-3") == -3.0
    with pytest.raises(ValueError):
        first_number("none")
    assert yes_no("Yes, there is.") == "yes"
    assert yes_no("no") == "no"
    with pytest.raises(ValueError):
        yes_no("maybe")
    compass = choice(["north", "northeast", "east"])
    assert compass(" Northeast. ") == "northeast"
    assert compass("it drifts north, then finally east") == "east"  # last named wins
    assert compass("north-east") == "northeast"  # not "east"
    with pytest.raises(ValueError):
        compass("no idea")
    # Options ending in '%' are not word chars; \\b would reject a correct reply.
    coverage = choice(["under 25%", "25% to under 50%", "50% to under 75%", "75% or more"])
    assert coverage("under 25%") == "under 25%"
    assert coverage('"under 25%"') == "under 25%"
    assert coverage('"25% to under 50%"') == "25% to under 50%"
    assert coverage("I estimate 75% or more of the frame.") == "75% or more"
    assert coverage("Maybe under 25%, but finally 50% to under 75%.") == "50% to under 75%"


def test_dataset_start_hands_out_the_selection(dataset: str) -> None:
    env = Dataset(dataset, select=(lambda s: s.streams.odom.limit(2),))
    running = env.start(())
    try:
        (odom,) = running.streams
        assert odom.name == "odom"
        observations = list(odom)
        assert [o.ts for o in observations] == [1000.0, 1001.0]
        assert observations[0].data.position.x == 0.0
        assert running.mcp_url == "" and not env.has_robot
        assert running.artifacts["recording"] == Path(dataset)
    finally:
        env.stop()


def test_dataset_preflight_checks_added_modules(dataset: str) -> None:
    """A tool-using agent's modules become the launched stack, so preflight
    validates the names; adding modules to an attached dimos is a conflict."""
    with pytest.raises(ValueError, match="Unknown blueprint or module: 'no-such-module'"):
        Dataset(dataset).preflight(AgentAdapter(modules=("no-such-module",)))
    match = "already attaches to http://x/mcp; AgentAdapter also adds modules"
    with pytest.raises(RuntimeError, match=match):
        Dataset(dataset, mcp_url="http://x/mcp").preflight(AgentAdapter(modules=("unitree-go2",)))


def test_dataset_launches_and_cleans_up_the_agents_modules(
    dataset: str, mocker: MockerFixture
) -> None:
    proc = mocker.patch("dimos.evals.environments.dataset.DimosCliCall").return_value
    launched = mocker.patch(
        "dimos.evals.environments.dataset.launched_mcp_url",
        return_value="http://127.0.0.1:9993/mcp",
    )
    adapter = mocker.patch("dimos.evals.environments.dataset.McpAdapter")
    adapter.return_value.wait_for_ready.return_value = True
    env = Dataset(dataset)

    try:
        running = env.start(("mcp-server", "agent"))
        # The endpoint is the one the launched process registered, not a guess.
        assert running.mcp_url == "http://127.0.0.1:9993/mcp"
    finally:
        env.stop()

    assert proc.demo_args == ["run", "mcp-server", "agent"]
    assert proc.simulator is None
    proc.start.assert_called_once_with()
    proc.stop.assert_called_once_with()
    assert launched.call_args.args[0] is proc.process
    adapter.assert_called_once_with("http://127.0.0.1:9993/mcp")


def test_dataset_cleans_up_when_mcp_is_not_ready(dataset: str, mocker: MockerFixture) -> None:
    proc = mocker.patch("dimos.evals.environments.dataset.DimosCliCall").return_value
    mocker.patch("dimos.evals.environments.dataset.launched_mcp_url", return_value="http://x/mcp")
    adapter = mocker.patch("dimos.evals.environments.dataset.McpAdapter")
    adapter.return_value.wait_for_ready.return_value = False
    env = Dataset(dataset)
    try:
        with pytest.raises(RuntimeError, match="not ready"):
            env.start(("mcp-server",))
    finally:
        env.stop()
    proc.stop.assert_called_once_with()


def test_dataset_stops_the_process_when_closing_its_store_fails(
    dataset: str, mocker: MockerFixture
) -> None:
    proc = mocker.patch("dimos.evals.environments.dataset.DimosCliCall").return_value
    mocker.patch("dimos.evals.environments.dataset.launched_mcp_url", return_value="http://x/mcp")
    mocker.patch("dimos.evals.environments.dataset.McpAdapter")
    store = mocker.patch("dimos.evals.environments.dataset.open_dataset").return_value
    store.stop.side_effect = RuntimeError("cleanup failed")
    env = Dataset(dataset)

    env.start(("mcp-server",))
    with pytest.raises(RuntimeError, match="cleanup failed"):
        env.stop()
    env.stop()

    proc.stop.assert_called_once_with()


def test_sim_attach_rejects_added_modules() -> None:
    with pytest.raises(RuntimeError, match="attaches.*also adds modules"):
        _sim(attach=True).preflight(AgentAdapter(modules=("agent",)))


def test_sim_launches_base_blueprints_and_agent_modules_in_order(
    dataset: str, mocker: MockerFixture
) -> None:
    proc = mocker.patch("dimos.evals.environments.live.DimosCliCall").return_value
    proc.global_args = []
    proc.extra_env = {}
    mocker.patch(
        "dimos.evals.environments.live.launched_run",
        return_value=SimpleNamespace(mcp_url="http://x/mcp"),
    )
    connectable = mocker.patch("dimos.evals.environments.live.wait_connectable")
    adapter = mocker.patch("dimos.evals.environments.live.McpAdapter")
    adapter.return_value.wait_for_ready.return_value = True
    sim_client = mocker.patch("dimos.evals.environments.dimsim.DimSimClient")
    setup = mocker.Mock()
    env = _sim(
        scene="empty",
        launch_timeout_s=4.0,
        setup=setup,
        disable=("wavefront-frontier-explorer", "patrolling-module"),
    )
    recording = SqliteStore(path=dataset, read_only=True)
    mocker.patch.object(env, "_wait_recording", return_value=(Path(dataset), recording))

    try:
        env.start(("agent", "speak-skill"))
        connectable.assert_not_called()
        assert proc.demo_args == [
            "run",
            "unitree-go2",
            "mcp-server",
            "unitree-skill-container",
            "agent",
            "speak-skill",
            "--disable",
            "wavefront-frontier-explorer",
            "--disable",
            "patrolling-module",
        ]
        assert proc.global_args == ["--record"]
        assert proc.extra_env["GO2CONNECTION__DIMSIM__SCENE"] == "empty"
        adapter.return_value.wait_for_ready.assert_called_once()
        ready_call = adapter.return_value.wait_for_ready.call_args
        assert 0 < ready_call.kwargs["timeout"] <= 1.0
        setup.assert_called_once_with(sim_client.return_value)
        proc.start.assert_called_once_with()
    finally:
        env.stop()


def test_image_file_environment(tmp_path: Path) -> None:
    path = tmp_path / "frame.png"
    Image.from_numpy(np.full((8, 8, 3), 200, dtype=np.uint8)).save(str(path))
    env = ImageFile(path)
    env.preflight(QuestionAnswer())
    running = env.start(())
    try:
        (image_stream,) = running.streams
        (obs,) = list(image_stream)
        assert obs.data.agent_encode()[0]["type"] == "image_url"
        assert running.artifacts == {"image": path}
    finally:
        env.stop()
    with pytest.raises(FileNotFoundError):
        ImageFile(tmp_path / "missing.png").preflight(QuestionAnswer())


@pytest.mark.parametrize(
    ("moving_until", "budget_s", "expected_s"), [(0.3, 10.0, 0.4), (10.0, 0.3, 0.3)]
)
def test_sim_settle_stops_at_rest_or_at_the_budget(
    monkeypatch: pytest.MonkeyPatch, moving_until: float, budget_s: float, expected_s: float
) -> None:
    elapsed = 0.0
    with MemoryStore() as store:
        odom = store.stream("odom", PoseStamped)
        odom.append(_pose(0.0, 0.0), ts=0.0)

        def advance(seconds: float) -> None:
            nonlocal elapsed
            elapsed += seconds
            if elapsed <= moving_until:
                odom.append(_pose(elapsed, 0.0), ts=elapsed)

        monkeypatch.setattr(
            "dimos.evals.environments.live.time",
            SimpleNamespace(monotonic=lambda: elapsed, sleep=advance),
        )
        env = _sim(at_rest_m=0.01, at_rest_s=0.1, settle_poll_s=0.02)
        env._recording = store
        env.settle(budget_s)

    assert elapsed == pytest.approx(expected_s, abs=env.config.settle_poll_s)


def test_sim_settle_without_motion_data_returns_immediately(mocker: MockerFixture) -> None:
    sleep = mocker.patch("dimos.evals.environments.live.time.sleep")
    env = _sim()
    env.settle(10.0)
    with MemoryStore() as store:
        env._recording = store
        env.settle(10.0)

    sleep.assert_not_called()


def test_agent_preflight_mismatches(dataset: str) -> None:
    frozen = Dataset(dataset)
    with pytest.raises(RuntimeError, match="AgentAdapter needs a running Agent"):
        AgentAdapter().preflight(frozen)
    AgentAdapter(modules=("mcp-server", "agent")).preflight(frozen)  # brings its own
    AgentAdapter().preflight(_sim())  # the environment will launch the stack


@pytest.mark.parametrize(
    ("agent", "environment", "added"),
    [
        (DimosAgentAdapter(), DimSimEnvironment(blueprint=["unitree-go2"]), ("mcp-server",)),
        (
            AgentAdapter(modules=("agent",)),
            DimSimEnvironment(blueprint=["unitree-go2"]),
            ("agent", "mcp-server"),
        ),
        (PiAdapter(), DimSimEnvironment(blueprint=["unitree-go2"]), ()),
        (DimosAgentAdapter(), _sim(), ()),
        (AgentAdapter(modules=("agent",)), _sim(), ("agent",)),
    ],
    ids=["dimos-agent", "mcp-client", "pi", "suite-mcp", "suite-mcp-client"],
)
def test_the_environment_adds_mcp_server_for_agents_that_need_it(
    agent: EvalSubject, environment: LiveEnvironment, added: tuple[str, ...]
) -> None:
    assert environment._launch_modules(agent.config.modules, agent.requires_mcp) == added
    assert environment.python_guide == (None if environment.serves_mcp else PYTHON_API_GUIDE)


def test_attaching_an_agent_that_needs_mcp_requires_a_running_mcp_server(
    mocker: MockerFixture,
) -> None:
    mocker.patch("dimos.evals.environments.live.attached_mcp_url", return_value="")
    env = DimSimEnvironment(blueprint=["unitree-go2"], attach=True)
    with pytest.raises(RuntimeError, match="serving MCP"):
        env.preflight(DimosAgentAdapter())


def test_a_blueprint_with_mcp_server_fails_without_its_mcp_url(
    dataset: str, mocker: MockerFixture
) -> None:
    proc = mocker.patch("dimos.evals.environments.live.DimosCliCall").return_value
    proc.global_args = []
    proc.extra_env = {}
    mocker.patch(
        "dimos.evals.environments.live.launched_run",
        return_value=SimpleNamespace(run_id="r1", mcp_url=None),
    )
    mocker.patch("dimos.evals.environments.dimsim.DimSimClient")
    env = _sim(scene="empty", launch_timeout_s=4.0)
    try:
        with pytest.raises(RuntimeError, match="r1 has no McpServer"):
            env.start(())
    finally:
        env.stop()


def test_question_answer_encodes_the_recording_into_one_call(
    dataset: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    clock = mocker.patch("dimos.evals.agents.lib.single_call.time")
    clock.time.return_value = 1_700_000_000.0
    clock.monotonic.side_effect = [10.0, 10.25]
    chat = FakeListChatModel(responses=["4"])
    generate = mocker.spy(FakeListChatModel, "generate")
    env = Dataset(dataset)
    running = env.start(())
    try:
        trajectory = QuestionAnswer(chat_model=chat).run(
            "how far?", running, tmp_path / "case", timeout_s=60.0
        )
    finally:
        env.stop()

    assert trajectory.final_answer == "4" and trajectory.extra.ended_by == "answer"
    assert trajectory.agent.model_name == "FakeListChatModel", (
        "an injected model is recorded, not the default"
    )
    assert [s.source for s in trajectory.steps] == ["user", "agent"] and generate.call_count == 1
    assert trajectory.steps[0].message == "how far?"
    _, (messages,) = generate.call_args.args
    text = str(messages[-1].content)
    assert "stream 'odom'" in text and "4.000" in text and "how far?" in text
    # every call is recorded whole; a fake model has no wire, so normalized
    extra = trajectory.steps[1].extra
    assert extra and extra.request.exists() and extra.response.exists()
    assert json.loads(extra.request.read_text())["normalized"] is True
    assert extra.request.parent == tmp_path / "case" / "raw"
    response = json.loads(extra.response.read_text())
    assert response["normalized"] is True
    assert response["result"]["generations"][0][0]["message"]["content"] == "4"
    assert extra.latency_s == 0.25
    assert datetime.fromisoformat(trajectory.steps[1].timestamp).timestamp() == 1_700_000_000.0


def test_question_answer_refuses_an_empty_recording(tmp_path: Path) -> None:
    running = RunningEnvironment(mcp_url="", streams=(), artifacts={})
    with pytest.raises(ValueError, match="would be blind"):
        QuestionAnswer(chat_model=FakeListChatModel(responses=["42"])).run(
            "?", running, tmp_path, timeout_s=60.0
        )


def test_blind_never_reads_the_recording(
    dataset: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    chat = FakeListChatModel(responses=["7"])
    generate = mocker.spy(FakeListChatModel, "generate")
    env = Dataset(dataset)
    running = env.start(())
    try:
        trajectory = Blind(chat_model=chat).run("how far?", running, tmp_path, timeout_s=60.0)
    finally:
        env.stop()
    _, (messages,) = generate.call_args.args
    text = str(messages[-1].content)
    assert BLIND_BLOCK["text"] in text and "odom" not in text
    assert trajectory.final_answer == "7"


@pytest.mark.parametrize(
    ("provider", "thought"),
    [
        ("openai", {"type": "reasoning", "summary": [{"text": "no"}]}),
        ("anthropic", {"type": "thinking", "thinking": "no"}),
    ],
    ids=["openai", "anthropic"],
)
def test_blind_preserves_provider_text(
    tmp_path: Path, provider: str, thought: dict[str, Any]
) -> None:
    case = next(c for c in dimsim_apartment_qa.SUITE if c.id == "dimsim_apartment_bathtub_exists")
    meta = {"model_provider": provider}
    plain = AIMessage(content=["yes"], response_metadata=meta)
    mixed = AIMessage(
        content=["yes", thought, {"type": "text", "text": "it"}, "does"], response_metadata=meta
    )
    agent = Blind(chat_model=FakeMessagesListChatModel(responses=[plain, mixed]))
    env = RunningEnvironment(mcp_url="", streams=(), artifacts={})

    reply = agent.run(case.inputs, env, tmp_path / "plain", timeout_s=60.0)
    assert (reply.final_answer, case.grade(Outcome(trajectory=reply, artifacts={}))) == ("yes", 1.0)
    reply = agent.run(case.inputs, env, tmp_path / "mixed", timeout_s=60.0)
    assert reply.final_answer == "yes it does"
    assert reply.steps[-1].reasoning_content == "no"


def test_runner_uses_unique_directory_when_timestamps_match(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr("dimos.evals.runner.time.strftime", lambda _: "run-20260831-120000-")
    first = EvalRunner(out_dir=tmp_path)
    second = EvalRunner(out_dir=tmp_path)

    first.run([], FakeAgent())
    second.run([], FakeAgent())

    assert first.run_dir != second.run_dir
    assert first.run_dir.parent == second.run_dir.parent == tmp_path
    assert first.run_dir.name.startswith("run-20260831-120000-")
    assert second.run_dir.name.startswith("run-20260831-120000-")


@pytest.mark.parametrize(("open_output", "mode"), [(None, 0o700), ("1", 0o777)])
def test_run_dir_is_private_unless_opened(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, open_output: str | None, mode: int
) -> None:
    if open_output is None:
        monkeypatch.delenv("DIMOS_EVALS_OPEN_OUTPUT", raising=False)
    else:
        monkeypatch.setenv("DIMOS_EVALS_OPEN_OUTPUT", open_output)
    runner = EvalRunner(out_dir=tmp_path)

    runner.run([], FakeAgent())

    assert runner.run_dir.stat().st_mode & 0o777 == mode


def test_runner_end_to_end_offline(dataset: str, tmp_path: Path) -> None:
    calls: list[str] = []
    env = FakeEnvironment(Path(dataset), calls)
    cases = [
        EvalCase(
            id="disp",
            inputs="straight-line distance in meters?",
            environment=env,
            grade=lambda o: within(1.0)(4.0, first_number(o.trajectory.final_answer)),
        ),
        EvalCase(  # grade failure -> error result, run survives
            id="unparseable",
            inputs="?",
            environment=env,
            grade=lambda o: exact(1.0, first_number("no numbers here")),
        ),
        EvalCase(  # preflight failure -> error result, run survives
            id="missing_stream",
            inputs="?",
            environment=Dataset(dataset, select=(lambda s: s.streams.lidar,)),
            grade=lambda o: 1.0,
        ),
    ]
    runner = EvalRunner(out_dir=tmp_path / "evals")
    results = runner.run(cases, FakeAgent(answer="4.0"))

    by_id = {r.case_id: r for r in results}
    assert by_id["disp"].passed and by_id["disp"].score == 1.0
    assert by_id["disp"].final_answer == "4.0" and by_id["disp"].steps == 2  # instruction + call
    assert by_id["disp"].ended_by == "answer"
    assert "ValueError" in by_id["unparseable"].error
    assert by_id["missing_stream"].error.startswith("preflight:")

    s = summarize(results)
    assert s.n == 3 and s.errors == 2
    assert s.mean_score == s.pass_rate == 1.0
    assert s.cost_usd is None

    run_dir = runner.run_dir
    lines = (run_dir / "results.jsonl").read_text().strip().splitlines()
    assert len(lines) == 3
    assert [json.loads(line)["case_id"] for line in lines] == [
        "disp",
        "unparseable",
        "missing_stream",
    ]
    summary = json.loads((run_dir / "summary.json").read_text())
    assert summary["manifest"] == "manifest.json"
    assert "agent" not in summary
    manifest = json.loads((run_dir / "manifest.json").read_text())
    assert manifest["selection"]["case_ids"] == ["disp", "unparseable", "missing_stream"]
    assert manifest["runner"] == {"strict": False}
    assert manifest["source"] == {"kind": "unavailable"}
    assert manifest["agent"] is None
    trajectory = json.loads(Path(by_id["disp"].trajectory).read_text())
    _assert_atif(trajectory)
    assert trajectory["agent"]["tool_definitions"] == [{"name": "fake_tool"}]
    assert (
        trajectory["steps"][1]["message"] == "4.0" and trajectory["extra"]["ended_by"] == "answer"
    )


def test_runner_compares_numpy_grades_without_rounding(tmp_path: Path) -> None:
    case = EvalCase(
        id="near",
        inputs="?",
        environment=FakeEnvironment(tmp_path, []),
        grade=lambda _: np.float64(0.49999999),
        threshold=np.float32(0.5),
    )
    runner = EvalRunner(out_dir=tmp_path)
    runner.run([case], FakeAgent())

    row = json.loads((runner.run_dir / "results.jsonl").read_text())
    assert (row["score"], row["passed"], row["error"]) == (0.49999999, False, "")
    assert json.loads((runner.run_dir / "summary.json").read_text())["pass_rate"] == 0.0


@pytest.mark.parametrize("grade", [math.inf, -math.inf])
def test_runner_saves_infinite_grade_as_error_and_continues(tmp_path: Path, grade: float) -> None:
    env = FakeEnvironment(tmp_path, [])
    cases = [
        EvalCase(id="bad", inputs="?", environment=env, grade=lambda _: grade),
        EvalCase(id="next", inputs="?", environment=env, grade=lambda _: 1.0),
    ]
    runner = EvalRunner(out_dir=tmp_path)
    runner.run(cases, FakeAgent())

    bad, good = map(json.loads, (runner.run_dir / "results.jsonl").read_text().splitlines())
    assert (bad["case_id"], bad["score"], bad["passed"]) == ("bad", 0.0, False)
    assert bad["error"] == f"ValueError('the grade is {grade}')"
    assert (good["case_id"], good["score"], good["passed"]) == ("next", 1.0, True)
    assert not good["error"]


def test_a_run_that_is_stopped_keeps_the_cases_it_finished(dataset: str, tmp_path: Path) -> None:
    saved: list[dict[str, Any]] = []

    def interrupt(outcome: Outcome) -> float:
        saved.extend(map(json.loads, (runner.run_dir / "results.jsonl").read_text().splitlines()))
        raise KeyboardInterrupt

    # NumPy numbers are saved too.
    miss, threshold = np.float32(0.0), np.float64(0.5)
    grades = {"pass": lambda outcome: 1.0, "miss": lambda outcome: miss, "stopped": interrupt}
    environment = FakeEnvironment(Path(dataset), [])
    cases = [
        EvalCase(id=name, inputs="?", environment=environment, grade=grade, threshold=threshold)
        for name, grade in grades.items()
    ]
    runner = EvalRunner(out_dir=tmp_path / "evals")
    with pytest.raises(KeyboardInterrupt):
        runner.run(cases, FakeAgent())

    assert [(row["case_id"], row["passed"]) for row in saved] == [("pass", True), ("miss", False)]
    assert not (runner.run_dir / "summary.json").exists()


def test_manifest_exists_when_strict_preflight_fails(dataset: str, tmp_path: Path) -> None:
    case = EvalCase(
        id="missing_stream",
        inputs="?",
        environment=Dataset(dataset, select=(lambda store: store.streams.lidar,)),
        grade=lambda outcome: 1.0,
    )
    runner = EvalRunner(out_dir=tmp_path, strict=True)

    with pytest.raises(AttributeError, match="lidar"):
        runner.run([case], FakeAgent())

    manifest = json.loads((runner.run_dir / "manifest.json").read_text())
    assert manifest["selection"]["case_ids"] == ["missing_stream"]
    assert not (runner.run_dir / "missing_stream").exists()


@pytest.mark.parametrize(
    "case_id",
    [
        "",
        "/tmp/escape",
        "../escape",
        "a/b",
        r"a\b",
        ".",
        "..",
        "manifest.json",
        "summary.json",
        "results.jsonl",
    ],
)
def test_runner_rejects_unsafe_and_artifact_case_ids(case_id: str, tmp_path: Path) -> None:
    case = EvalCase(
        id=case_id,
        inputs="?",
        environment=FakeEnvironment(tmp_path / "artifact", []),
        grade=lambda outcome: 1.0,
    )
    out_dir = tmp_path / "runs"

    with pytest.raises(ValueError, match="unsafe eval case ID"):
        EvalRunner(out_dir=out_dir).run([case], FakeAgent())

    assert not out_dir.exists()
    assert not (tmp_path / "escape").exists()


def test_runner_rejects_duplicate_case_ids_before_preflight(tmp_path: Path) -> None:
    calls: list[str] = []
    case = EvalCase(
        id="duplicate",
        inputs="?",
        environment=FakeEnvironment(tmp_path / "artifact", calls),
        grade=lambda outcome: 1.0,
    )

    with pytest.raises(ValueError, match="duplicate eval case IDs"):
        EvalRunner(out_dir=tmp_path / "runs").run([case, case], FakeAgent())

    assert calls == []


@pytest.mark.parametrize("method", ["start", "settle"])
def test_runner_stops_after_an_environment_failure(
    tmp_path: Path, mocker: MockerFixture, method: str
) -> None:
    calls: list[str] = []
    env = FakeEnvironment(tmp_path, calls)
    mocker.patch.object(env, method, side_effect=RuntimeError("environment failed"))
    grade = mocker.Mock()
    case = EvalCase(id="c", inputs="x", environment=env, grade=grade)

    result = EvalRunner(out_dir=tmp_path).run([case], FakeAgent())[0]

    assert result.error == "RuntimeError('environment failed')"
    assert calls.count("stop") == 1
    grade.assert_not_called()


def test_runner_stops_after_an_agent_failure(tmp_path: Path, mocker: MockerFixture) -> None:
    calls: list[str] = []
    env = FakeEnvironment(tmp_path, calls)
    agent = FakeAgent()
    mocker.patch.object(agent, "run", side_effect=RuntimeError("agent failed"))
    grade = mocker.Mock()
    case = EvalCase(id="c", inputs="x", environment=env, grade=grade)

    result = EvalRunner(out_dir=tmp_path).run([case], agent)[0]

    assert result.error == "RuntimeError('agent failed')"
    assert calls == ["preflight", "start", "stop"]
    grade.assert_not_called()


@pytest.mark.parametrize(("elapsed_s", "remaining_s"), [(7.0, 23.0), (35.0, 0.0)])
def test_runner_gives_the_world_the_budget_the_agent_did_not_use(
    tmp_path: Path, mocker: MockerFixture, elapsed_s: float, remaining_s: float
) -> None:
    clock = mocker.patch("dimos.evals.runner.time.monotonic", return_value=100.0)
    env = FakeEnvironment(tmp_path, [])
    agent = FakeAgent()

    def run(*args: Any, **kwargs: Any) -> Trajectory:
        clock.return_value += elapsed_s
        return _trajectory("ok", tmp_path / "raw")

    def settle(budget_s: float) -> None:
        env.settled_budget = budget_s
        clock.return_value += 2.0

    mocker.patch.object(agent, "run", side_effect=run)
    mocker.patch.object(env, "settle", side_effect=settle)
    case = EvalCase(id="c", inputs="x", environment=env, grade=lambda o: 1.0, timeout_s=30.0)
    result = EvalRunner(out_dir=tmp_path).run([case], agent)[0]

    assert env.settled_budget == remaining_s
    assert (result.agent_duration_s, result.settled_s) == (elapsed_s, elapsed_s + 2.0)


def test_runner_stops_before_grading_a_timeout(tmp_path: Path) -> None:
    calls: list[str] = []
    env = FakeEnvironment(tmp_path, calls)

    def grade(o: Outcome) -> float:
        calls.append("grade")
        return 0.5

    case = EvalCase(id="slow", inputs="x", environment=env, grade=grade, timeout_s=0.2)
    result = EvalRunner(out_dir=tmp_path).run([case], FakeAgent(timed_out=True))[0]
    assert result.ended_by == "timeout" and not result.error
    assert result.score == 0.5 and not result.passed  # the world is still graded
    assert calls == ["preflight", "start", "settle", "stop", "grade"]


def test_runner_missing_artifact_is_an_error(tmp_path: Path) -> None:
    graded: list[Outcome] = []
    env = FakeEnvironment(tmp_path / "never-written.db", [])

    def grade(outcome: Outcome) -> float:
        graded.append(outcome)
        return 1.0

    case = EvalCase(id="c", inputs="x", environment=env, grade=grade)
    result = EvalRunner(out_dir=tmp_path).run([case], FakeAgent(answer="ok"))[0]
    assert result.error == "missing artifacts: ['recording']" and not graded


def test_runner_gives_the_agent_only_agent_artifacts(tmp_path: Path) -> None:
    seen: dict[str, set[str]] = {}

    class WithAnswers(FakeEnvironment):
        def start(
            self, modules: Sequence[str], *, requires_mcp: bool = False
        ) -> RunningEnvironment:
            return RunningEnvironment(
                mcp_url="", streams=(), artifacts={"recording": self.path, "answers": self.path}
            )

    class Looking(FakeAgent):
        def run(
            self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
        ) -> Trajectory:
            seen["agent"] = set(env.artifacts)
            return super().run(inputs, env, run_dir, timeout_s=timeout_s)

    def grade(outcome: Outcome) -> float:
        seen["grader"] = set(outcome.artifacts)
        return 1.0

    case = EvalCase(id="c", inputs="x", environment=WithAnswers(tmp_path, []), grade=grade)
    EvalRunner(out_dir=tmp_path).run([case], Looking(answer="ok"))
    assert seen == {"agent": {"recording"}, "grader": {"recording", "answers"}}


def test_recording_helper_opens_the_artifact(dataset: str) -> None:
    with recording(
        Outcome(trajectory=_trajectory("", Path()), artifacts={"recording": Path(dataset)})
    ) as store:
        assert store.streams.odom.last().data.position.x == 4.0


def test_count_rooms_grader_scores_reply_and_coverage(tmp_path: Path) -> None:
    """Half credit for the exact room count, half for the fraction of room
    points the recorded odometry approached; an unparseable reply loses the
    count half but the world still scores."""
    radius = 1.5
    grade = grade_rooms(radius)

    def written(db_path: Path, points: list[tuple[float, float]]) -> Path:
        with SqliteStore(path=str(db_path)) as store:
            stream = store.stream("odom", PoseStamped)
            for i, (x, y) in enumerate(points):
                stream.append(_pose(x, y), ts=1000.0 + i)
        return db_path

    def score(db: Path, answer: str) -> float:
        outcome = Outcome(trajectory=_trajectory(answer, tmp_path), artifacts={"recording": db})
        return grade(outcome)

    rooms = list(ROOMS.values())
    two = written(tmp_path / "two.db", [(x + radius / 2, y) for x, y in rooms[:2]])
    coverage = 0.5 * 2 / N_ROOMS
    assert score(two, str(N_ROOMS)) == pytest.approx(0.5 + coverage)
    assert score(two, f"{N_ROOMS} rooms, I think") == pytest.approx(0.5 + coverage)
    assert score(two, str(N_ROOMS + 1)) == pytest.approx(coverage), "wrong count"
    assert score(two, "no idea") == pytest.approx(coverage), "unparseable reply"

    every = written(tmp_path / "every.db", rooms)
    assert score(every, str(N_ROOMS)) == 1.0
    assert score(written(tmp_path / "still.db", [(50.0, 50.0)]), str(N_ROOMS)) == 0.5


@pytest.mark.parametrize(
    ("cube", "yaw", "score"),
    [
        ((0.0, 0.0, 0.028), 0.0, 1.0),  # centred
        ((0.03, 0.0, 0.028), 0.0, 1.0),  # against a short wall
        ((0.0, 0.05, 0.028), 0.0, 1.0),  # at the end of the long side
        ((0.06, 0.0, 0.028), 0.0, 0.0),  # beside the bowl
        ((0.0, 0.0, 0.10), 0.0, 0.0),  # held above it
        ((0.05, 0.0, 0.028), math.pi / 2, 1.0),  # turned bowl: along its long side
        ((0.0, 0.06, 0.028), math.pi / 2, 0.0),  # turned bowl: past its short side
    ],
)
def test_inside_scores_anywhere_on_the_container_floor(
    tmp_path: Path, cube: tuple[float, float, float], yaw: float, score: float
) -> None:
    db = tmp_path / "poses.db"
    bowl = Quaternion(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    with SqliteStore(path=str(db)) as store:
        store.stream("body_poses", TFMessage).append(
            TFMessage(
                Transform(
                    translation=Vector3(*cube), frame_id="world", child_frame_id="cube", ts=1.0
                ),
                Transform(rotation=bowl, frame_id="world", child_frame_id="bowl", ts=1.0),
            ),
            ts=1.0,
        )
    grade = inside("cube", "bowl", half_extents_m=(0.052, 0.072), rise_m=(0.02, 0.04))
    outcome = Outcome(trajectory=_trajectory("", tmp_path), artifacts={"recording": db})
    assert grade(outcome) == score
    assert inside("ball", "bowl", half_extents_m=(1.0, 1.0), rise_m=(-1.0, 1.0))(outcome) == 0.0


def _recorded(tmp_path: Path, *rows: tuple[float, TFMessage]) -> Outcome:
    """An outcome whose recording holds these timestamps and poses, saved in this order."""
    path = tmp_path / "poses.db"
    with SqliteStore(path=str(path)) as store:
        poses = store.stream("body_poses", TFMessage)
        for stamp, frame in rows:
            poses.append(frame, ts=stamp)
    return Outcome(trajectory=_trajectory("", tmp_path), artifacts={"recording": path})


@pytest.mark.parametrize("roll", [math.pi, math.pi / 2], ids=["upside-down", "on-its-side"])
def test_a_bowl_that_tipped_over_holds_nothing(tmp_path: Path, roll: float) -> None:
    turned = Quaternion.from_euler(Vector3(roll, 0.0, 0.0))
    bowl = Transform(rotation=turned, child_frame_id="bowl")
    # In the bowl's own frame, the cube is where it would lie on the floor.
    cube = Transform(turned.rotate_vector(Vector3(0.0, 0.0, 0.028)), child_frame_id="cube")
    grade = inside("cube", "bowl", half_extents_m=(0.052, 0.072), rise_m=(0.02, 0.04))
    assert grade(_recorded(tmp_path, (1.0, TFMessage(cube, bowl)))) == 0.0


@pytest.mark.parametrize(
    ("top_roll", "base_roll", "score"),
    [(0.22, 0.0, 0.0), (0.0, 0.22, 0.0), (math.pi / 2, math.pi, 1.0)],
    ids=["top-leans", "base-leans", "level-on-other-faces"],
)
def test_a_stack_needs_two_level_cubes(
    tmp_path: Path, top_roll: float, base_roll: float, score: float
) -> None:
    def cube(name: str, height: float, roll: float) -> Transform:
        turned = Quaternion.from_euler(Vector3(roll, 0.0, 0.4))
        return Transform(Vector3(0.0, 0.0, height), turned, child_frame_id=name)

    frame = TFMessage(cube("top", 0.87, top_roll), cube("base", 0.825, base_roll))
    outcome = _recorded(tmp_path, (1.0, frame))
    assert stacked_on("top", "base", rise_m=(0.041, 0.049), band_m=0.03)(outcome) == score


@pytest.mark.parametrize(
    ("case_id", "top", "base", "rise"),
    [
        ("xarm_cube_in_bowl", "red_cube", "blue_bowl", 0.028),
        ("robosuite_stack_cubes", "cubeA_main", "cubeB_main", 0.045),
    ],
)
def test_swapping_objects_never_places_one_on_the_other(
    tmp_path: Path, case_id: str, top: str, base: str, rise: float
) -> None:
    case = next(c for c in (*mujoco_xarm.SUITE, *robosuite.SUITE) if c.id == case_id)
    first = TFMessage(
        Transform(Vector3(0.0, 0.0, rise), child_frame_id=top),
        Transform(Vector3(0.2, 0.0, 0.0), child_frame_id=base),
    )
    last = TFMessage(
        Transform(Vector3(0.2, 0.0, rise), child_frame_id=top),
        Transform(rotation=Quaternion(w=math.nan), child_frame_id=base),
    )
    assert case.grade(_recorded(tmp_path, (1.0, first), (2.0, last))) == 0.0


def test_stack_uses_the_last_complete_frame_saved(tmp_path: Path) -> None:
    base = Transform(child_frame_id="base")
    top = Transform(Vector3(0.0, 0.0, 0.045), child_frame_id="top")
    beside = Transform(Vector3(0.2, 0.0, 0.045), child_frame_id="top")
    spare = Transform(rotation=Quaternion(x=math.nan), child_frame_id="spare")
    corrupt = Transform(beside.translation, Quaternion(x=math.nan), child_frame_id="top")
    outcome = _recorded(
        tmp_path,
        (3.0, TFMessage(beside, base)),
        (1.0, TFMessage(base, spare, top)),
        (2.0, TFMessage(corrupt, base)),
    )
    assert stacked_on("top", "base", rise_m=(0.041, 0.049), band_m=0.03)(outcome) == 1.0


@pytest.mark.parametrize("grade", [opened_door, placed_can, seated_nut, hung_tool])
def test_equal_timestamps_do_not_join_separate_messages(
    tmp_path: Path, grade: Callable[[Outcome], float]
) -> None:
    # Each pair (or triple) would pass if the two messages were combined.
    first = TFMessage(
        Transform(child_frame_id="Door_frame"),
        Transform(child_frame_id="VisualCan_main"),
        Transform(child_frame_id="peg1"),
        Transform(Vector3(0.04375, -0.045, -0.06445), child_frame_id="stand_root"),
        Transform(child_frame_id="frame_root"),
    )
    second = TFMessage(
        Transform(rotation=Quaternion.from_euler(Vector3(0, 0, 0.5)), child_frame_id="Door_door"),
        Transform(child_frame_id="Can_main"),
        Transform(Vector3(0, 0, -0.02), child_frame_id="SquareNut_main"),
        Transform(
            Vector3(0, 0, 0.08625),
            Quaternion.from_euler(Vector3(0, math.pi / 2, 0)),
            child_frame_id="tool_hole1_root",
        ),
    )
    assert grade(_recorded(tmp_path, (1.0, first), (1.0, second))) == 0.0
    together = TFMessage(*first.transforms, *second.transforms)
    assert grade(_recorded(tmp_path, (2.0, together))) == 1.0


@pytest.mark.parametrize(("end", "score"), [(0.1, 1.0), (0.0, 0.0)], ids=["lifted", "dropped"])
def test_the_pose_saved_last_is_graded(tmp_path: Path, end: float, score: float) -> None:
    """The clock was set back before the end, and the very last pose is not a number."""

    def cup(height: float) -> TFMessage:
        return TFMessage(Transform(Vector3(0.0, 0.0, height), child_frame_id="cup"))

    outcome = _recorded(
        tmp_path,
        (100.0, cup(0.0)),
        (100.1, TFMessage(Transform(Vector3(0.0, 0.0, 5.0), child_frame_id="plate"))),
        (100.2, TFMessage(Transform(Vector3(math.inf, 0.0, 2.0), child_frame_id="cup"))),
        (101.0, cup(0.1 - end)),
        (99.0, cup(end)),
        (100.6, cup(math.nan)),
    )
    grade = lifted("cup", by_m=0.1)
    assert grade(outcome) == score

    class RecordedRobot(FakeEnvironment):
        has_robot = True

    environment = RecordedRobot(outcome.artifacts["recording"], [])
    case = EvalCase(id="cup", inputs="?", environment=environment, grade=grade)
    (result,) = EvalRunner(out_dir=tmp_path).run([case], FakeAgent())
    assert result.score == score and not result.error
    assert result.lift is not None
    assert (result.lift.peak_m, result.lift.end_m, result.lift.peak_ts) == (0.1, end, None)


@pytest.mark.parametrize("height", [0.0, math.nan])
def test_navigation_grades_the_pose_saved_last(tmp_path: Path, height: float) -> None:
    """The robot drove on past its goal, and the clock was set back on the way."""
    path = tmp_path / "memory.db"
    with SqliteStore(path=str(path)) as store:
        for stamp, east in ((102.0, 5.0), (101.0, 0.0)):
            pose = _pose(east, 0.0)
            pose.position.z = height
            store.stream("odom", PoseStamped).append(pose, ts=stamp)
    outcome = Outcome(trajectory=_trajectory("", tmp_path), artifacts={"recording": path})
    assert dimsim_house._ended_near(Vector3(5.0, 0.0, 0.0))(outcome) == 0.0


@pytest.mark.parametrize(("x", "y"), [(math.nan, 0.0), (5.0, math.nan)], ids=["bad-x", "bad-y"])
def test_navigation_ignores_invalid_final_position(tmp_path: Path, x: float, y: float) -> None:
    path = tmp_path / "memory.db"
    with SqliteStore(path=str(path)) as store:
        odom = store.stream("odom", PoseStamped)
        odom.append(_pose(0.0, 0.0), ts=1.0)
        odom.append(_pose(x, y), ts=2.0)
    outcome = Outcome(trajectory=_trajectory("", tmp_path), artifacts={"recording": path})
    assert dimsim_house._ended_near(Vector3(5.0, 0.0, 0.0))(outcome) == 0.0


def test_suites_and_agents_importable() -> None:
    """Modules construct without data or network (lambdas stay lazy)."""

    for module in (examples, go2_smoke, go2_vqa, dimsim_house, dimsim_pointcloud_mapping):
        assert module.SUITE, module.__name__
    agents = list_agents()
    assert {m.rsplit(".", 1)[1] for m in agents} == {
        "question_answer",
        "blind",
        "agent_adapter",
        "pi",
        "dimcode",
        "dimos_agent",
        "policy",
    }
    required = {"dimos.evals.agents.policy": ["policy_path=unused", 'joint_names=["j0"]']}
    for module_name in agents:
        assert callable(load_agent(module_name, required.get(module_name, [])).run), module_name


def test_load_agent_is_the_module_plus_set_overrides() -> None:
    """``--agent`` names a module with one agent class; ``--set`` values are
    JSON where they parse, else text; a field the agent lacks is a ValidationError."""

    agent = load_agent(
        "dimos.evals.agents.question_answer",
        ["chat_model=null", 'modules=["rangefinder-skill"]', "model=x"],
    )
    assert isinstance(agent, QuestionAnswer)
    assert (type(agent).__name__, agent.config.chat_model, agent.config.modules, agent.config.model) == (
        "QuestionAnswer", None, ("rangefinder-skill",), "x"
    )  # fmt: skip
    loaded = load_agent("dimos.evals.agents.question_answer", ["frames_per_stream=3"])
    assert isinstance(loaded, QuestionAnswer)
    assert loaded.config.frames_per_stream == 3
    with pytest.raises(ValidationError, match="frames_per_stream"):
        load_agent("dimos.evals.agents.blind", ["frames_per_stream=3"])
    with pytest.raises(ValidationError, match="model"):
        load_agent("dimos.evals.agents.agent_adapter", ["model=gpt-4o"])
    with pytest.raises(TypeError, match="0 agents"):
        load_agent("dimos.evals.agents.lib.single_call")
    with pytest.raises(ValidationError, match="modules"):
        load_agent("dimos.evals.agents.agent_adapter", ["modules=mcp-server agent"])
    with pytest.raises(ValidationError, match="frames_per_stream"):
        load_agent("dimos.evals.agents.question_answer", ["frames_per_stream=0"])


def _write_trace_pair(trace_dir: Path, seq: int, *, response: bool = True) -> None:
    (trace_dir / f"{seq:03d}-request.json").write_text(
        json.dumps({"started_at": 1_700_000_000.0 + seq})
    )
    if response:
        (trace_dir / f"{seq:03d}-response.json").write_text(json.dumps({"latency_s": 0.25 + seq}))


def _run_agent_adapter(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    fake_agent: Callable[[str, Path, PubSubTransport[Any], PubSubTransport[Any]], None],
    timeout_s: float,
) -> Trajectory:
    """Run AgentAdapter over real transports, with `fake_agent` as Agent."""
    trace_dir = tmp_path / "case" / "raw"
    trace_dir.mkdir(parents=True)

    repointed: list[str] = []
    app = SimpleNamespace(Agent=SimpleNamespace(set_trace_dir=repointed.append), stop=lambda: None)
    monkeypatch.setattr("dimos.porcelain.dimos.Dimos.connect", lambda: app)

    human, agent_t, idle = (
        make_transport("/human_input"),
        make_transport("/agent"),
        make_transport("/agent_idle"),
    )
    for t in (human, agent_t, idle):
        t.start()

    workers: list[threading.Thread] = []

    def on_human(msg: str) -> None:
        worker = threading.Thread(target=fake_agent, args=(msg, trace_dir, agent_t, idle))
        workers.append(worker)
        worker.start()

    unsubscribe = human.subscribe(on_human)
    try:
        env = RunningEnvironment(mcp_url="http://localhost:1/mcp", streams=(), artifacts={})
        trajectory = AgentAdapter().run(
            "go to the bed", env, tmp_path / "case", timeout_s=timeout_s
        )
    finally:
        unsubscribe()
        for worker in workers:  # a publish still in flight would race the undeclare below
            worker.join(timeout=5.0)
        for t in (human, agent_t, idle):
            t.stop()

    assert repointed == [str(trace_dir)]
    return trajectory


@pytest.mark.parametrize("goes_idle", [True, False])
def test_agent_adapter_drives_a_turn_over_real_transports(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, goes_idle: bool
) -> None:
    """The production agent points the Agent's raw capture at run_dir/raw,
    publishes on /human_input, reads the turn back on /agent until
    /agent_idle or its budget runs out, and links every model call to the
    Agent's trace files (the message must arrive with no flush sleep: LCM
    publish is a synchronous send)."""

    def fake_agent(
        text: str, trace_dir: Path, agent_t: PubSubTransport[Any], idle: PubSubTransport[Any]
    ) -> None:
        idle.publish(False)
        agent_t.publish(HumanMessage(content=text))
        for i in range(2):
            _write_trace_pair(trace_dir, i)
        agent_t.publish(
            AIMessage(
                content=[{"type": "reasoning", "summary": [{"text": "Navigate to the bed."}]}],
                response_metadata={"model_provider": "openai"},
                tool_calls=[{"name": "move_to", "args": {"x": 1.0}, "id": "c1"}],
                usage_metadata={"input_tokens": 10, "output_tokens": 2, "total_tokens": 12},
            )
        )
        agent_t.publish(ToolMessage(content="arrived", tool_call_id="c1"))
        agent_t.publish(
            AIMessage(
                content=[{"type": "text", "text": "I am"}, {"type": "text", "text": "at the bed"}]
            )
        )
        if goes_idle:
            idle.publish(True)

    trajectory = _run_agent_adapter(
        tmp_path, monkeypatch, fake_agent, timeout_s=10.0 if goes_idle else 0.5
    )

    assert trajectory.extra.ended_by == ("answer" if goes_idle else "timeout")
    assert trajectory.final_answer == "I am at the bed"
    assert len(trajectory.steps) == 3 and trajectory.final_metrics.total_prompt_tokens == 10
    user, first, last = trajectory.steps
    assert first.reasoning_content == "Navigate to the bed."
    assert user.source == "user" and user.message == "go to the bed"
    assert first.tool_calls == (
        ToolCall(tool_call_id="c1", function_name="move_to", arguments={"x": 1.0}),
    )
    assert first.observation == Observation(
        results=(ObservationResult(source_call_id="c1", content="arrived"),)
    )
    assert last.extra and last.extra.request == tmp_path / "case" / "raw" / "001-request.json"
    assert last.extra.request.exists()
    assert first.extra and first.extra.latency_s == 0.25
    assert last.extra.latency_s == 1.25
    assert datetime.fromisoformat(first.timestamp).timestamp() == 1_700_000_000.0
    assert datetime.fromisoformat(last.timestamp).timestamp() == 1_700_000_001.0


@pytest.mark.parametrize("error_response", [False, True], ids=["no_response", "http_error"])
def test_agent_adapter_ends_a_failed_turn_as_an_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, error_response: bool
) -> None:
    """Agent's failure note is not a model call, so it ends the case as an error.

    An HTTP error leaves a trace pair for the failed request; a connection error doesn't.
    """
    note = "This turn failed with AuthenticationError: Error code: 401"

    def fake_agent(
        text: str, trace_dir: Path, agent_t: PubSubTransport[Any], idle: PubSubTransport[Any]
    ) -> None:
        idle.publish(False)
        agent_t.publish(HumanMessage(content=text))
        _write_trace_pair(trace_dir, 0)
        agent_t.publish(
            AIMessage(content="", tool_calls=[{"name": "move_to", "args": {}, "id": "c1"}])
        )
        agent_t.publish(ToolMessage(content="arrived", tool_call_id="c1"))
        _write_trace_pair(trace_dir, 1, response=error_response)
        agent_t.publish(AIMessage(content=note, additional_kwargs={TURN_FAILED_KEY: True}))
        idle.publish(True)

    trajectory = _run_agent_adapter(tmp_path, monkeypatch, fake_agent, timeout_s=10.0)

    assert (trajectory.extra.ended_by, trajectory.extra.error) == ("error", note)
    user, first = trajectory.steps
    assert first.observation == Observation(
        results=(ObservationResult(source_call_id="c1", content="arrived"),)
    )


def test_agent_adapter_turn_waits_for_the_failure_note_of_an_unanswered_call(
    tmp_path: Path,
) -> None:
    """The idle flip can overtake the failure note. A call with no response leaves
    no trace pair, so the received AIMessages already match the pairs; only the
    note may end the turn."""
    _write_trace_pair(tmp_path, 0)
    _write_trace_pair(tmp_path, 1, response=False)
    turn = _Turn(tmp_path)
    turn.on_idle(False)
    turn.on_agent(AIMessage(content="", tool_calls=[{"name": "move_to", "args": {}, "id": "c1"}]))
    turn.on_idle(True)
    assert not turn.done.is_set()

    turn.on_agent(AIMessage(content="failed", additional_kwargs={TURN_FAILED_KEY: True}))
    assert turn.done.is_set()


def test_agents_report_every_available_tool() -> None:
    environment_tools = ("move_to", "speak")

    assert QuestionAnswer().available_tools(environment_tools) == ()
    assert Blind().available_tools(environment_tools) == ()
    assert AgentAdapter().available_tools(environment_tools) == environment_tools


@pytest.mark.parametrize(
    "costs,expected",
    [((), 0.0), ((0.0,), 0.0), ((0.25, 0.0, 0.5), 0.75), ((0.25, None), None)],
)
def test_summary_and_trajectory_preserve_unknown_cost(
    costs: tuple[float | None, ...], expected: float | None, tmp_path: Path
) -> None:
    trajectory = TrajectoryBuilder("Question", name="test")
    results = []
    for index, cost in enumerate(costs):
        trajectory.step(
            message="answer",
            request=tmp_path / "request",
            response=tmp_path / "response",
            metrics=Metrics(prompt_tokens=1, completion_tokens=1, cost_usd=cost),
        )
        results.append(EvalResult(case_id=str(index), cost_usd=cost))
    summary = summarize(results)
    assert summary.cost_usd == expected
    assert trajectory.build("answer").final_metrics.total_cost_usd == expected
    assert summary.n == len(costs)
    assert summary.mean_score == summary.pass_rate == 0.0


def test_summarize_excludes_errors_from_judgment_scores() -> None:
    results = [
        EvalResult(case_id="pass", score=1.0, passed=True),
        EvalResult(case_id="fail", score=0.0, passed=False),
        EvalResult(case_id="preflight", error="preflight: dimos agent version failed"),
    ]
    summary = summarize(results)
    assert summary.n == 3 and summary.errors == 1
    assert summary.mean_score == pytest.approx(0.5)
    assert summary.pass_rate == pytest.approx(0.5)


def _trajectory_with(command: str, result: str) -> Trajectory:
    builder = TrajectoryBuilder("q", name="t", model="m")
    builder.step(
        message="",
        reasoning="",
        tool_calls=(
            ToolCall(tool_call_id="c1", function_name="bash", arguments={"command": command}),
        ),
        metrics=Metrics(prompt_tokens=1, completion_tokens=1),
        model_name="m",
        latency_s=0.0,
        reasoning_tokens=0,
        request=Path("r"),
        response=Path("s"),
    )
    builder.observe("c1", result)
    return builder.build("answer")


@pytest.mark.parametrize(
    "command,result,ignored,expected",
    [
        (
            "pip install dimos",
            "Successfully installed dimos",
            (),
            "invalid: step 2 ran bash mentioning 'dimos'",
        ),
        (
            "pip install dimos",
            "Tool call denied: its arguments mention the excluded keyword",
            (),
            "",
        ),
        ("echo dimosaurus", "dimosaurus", (), ""),
        ("cat /tmp/dimos/run/notes", "x", ("/tmp/dimos/run",), ""),
        (
            "git clone https://github.com/DimensionalOS/x",
            "done",
            (),
            "invalid: step 2 ran bash mentioning 'dimensionalos'",
        ),
    ],
)
def test_forbidden_call_flags_only_executed_whole_word_hits(
    command: str, result: str, ignored: tuple[str, ...], expected: str
) -> None:
    trajectory = _trajectory_with(command, result)
    assert forbidden_call(trajectory, ("dimos", "dimensionalos"), *ignored) == expected
    assert forbidden_call(trajectory, ()) == ""


@pytest.mark.parametrize(
    "reply,expected",
    [("**Yes.**\n\nAll frames show a person", "yes"), ("_no_", "no"), ("Yes", "yes")],
)
def test_yes_no_tolerates_markdown_emphasis(reply: str, expected: str) -> None:
    from dimos.evals.scorers import yes_no

    assert yes_no(reply) == expected


def test_failed_agent_run_keeps_its_duration(dataset: str, tmp_path: Path) -> None:
    class RaisingAgent(FakeAgent):
        def run(
            self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
        ) -> Trajectory:
            time.sleep(0.05)
            raise RuntimeError("adapter died")

    case = EvalCase(
        id="dies",
        inputs="?",
        environment=Dataset(dataset, select=(lambda store: store.streams.odom.limit(1),)),
        grade=lambda outcome: 1.0,
    )
    result = EvalRunner(out_dir=tmp_path).run([case], RaisingAgent())[0]
    assert "adapter died" in result.error
    assert result.agent_duration_s >= 0.05


def test_attach_with_raw_bridge_needs_a_listening_bridge() -> None:
    from dimos.evals.environments.dimsim import DimSimEnvironment

    env = DimSimEnvironment(
        blueprint=["unitree-go2"], attach=True, raw_bridge=True, raw_guide=RAW_README
    )
    env.config.launch_timeout_s = 1.0
    with pytest.raises(RuntimeError, match="raw-robot-bridge"):
        env.start(())


def test_parsers_take_the_answer_after_an_explanation() -> None:
    # Verbatim replies from the 2026-09-15 apartment matrix (Fable 5.1, Opus 4.7).
    rooms = (
        "I've now explored the whole footprint (~10 m x 12 m). The rooms observed are:\n\n"
        "1. **Living/dining room** (sofa, TV) - start room\n2. **Bedroom** (bed) - west\n"
        "3. **Bathroom** (bathtub, toilet) - north\n4. **Kitchen** (oven, fridge) - south\n\n4"
    )
    assert first_number(rooms) == 4  # not the list index 1
    doorway = (
        "All four passable doorways (NE<->SW at x~0, NW<->SW at y~1) measure 1.00 m wide in the "
        "lidar map, so the largest robot radius that fits is half of that.\n\n0.5"
    )
    assert first_number(doorway) == 0.5
    assert (
        first_number(
            "...the top edge projects to ~2.05-2.08 m across three viewpoints.\n\n**2.05**"
        )
        == 2.05
    )
    assert (
        yes_no(
            "The bathroom (frame at yaw 62) shows a bathtub with a faucet, alongside a toilet.\n\nyes"
        )
        == "yes"
    )
    assert (
        yes_no("...the apartment contains additional rooms consistent with a bathroom.\n\nyes")
        == "yes"
    )
    fridge = "Close-up confirms the refrigerator: both doors are flush and shut (k5.jpg).\n\n**A**"
    assert choice("ABCD", case_sensitive=True)(fridge) == "A"

    # Shapes the matrix did not produce but the rule must cover.
    assert first_number(rooms + " rooms") == 4  # value with a trailing word
    assert (
        first_number("Length 2.05 m and width 1.51 m.\n\n~ 3.1 sq m") == 3.1
    )  # unit on the last line
    assert first_number("Counted twice.\n\nAnswer: 4") == 4
    assert first_number(rooms + "**.") == 4  # emphasis and punctuation together
    assert first_number("**3.4**") == 3.4
    assert first_number("There are 20,834 points in the frame.") == 20834  # thousands separator
    assert first_number("(0.5,120mm)") == first_number("(0.5,120)") == 0.5  # two numbers
    assert first_number("(5e-1,120)") == 0.5
    assert first_number("(1E2,120mm)") == 100
    assert first_number("About 12.5 meters, give or take.") == 12.5  # single line: first number
    assert (
        first_number("I see 4 chairs and 1 table.") == 4
    )  # two numbers on the last line: first wins
    assert first_number("-3") == first_number("\N{MINUS SIGN}3") == -3.0
    assert first_number(".5 m") == first_number("It is 1 m wide.\n\nRadius: 5e-1 m") == 0.5
    assert first_number("1,200mm") == first_number("\u0661,\u0662\u0660\u0660") == 1200
    assert first_number("(0,120)") == first_number("(\u0660,\u0661\u0662\u0660)") == 0
    assert first_number("It is **.5** m") == first_number("(.5, 12)") == 0.5
    assert first_number('".5"') == first_number("$.5$") == 0.5
    assert first_number("Seen from both sides.4") == 4  # the point ends a sentence
    assert first_number("Counted all the points.20,834") == 20834
    assert first_number("*" * 100_000 + "x.5") == 5  # a long run of markup takes no time
    assert yes_no("Visible.\n\n**yes**.") == "yes"
    assert yes_no("No shower, but I see a tub.\n\n_yes_.") == "yes"
    assert yes_no("Nope.") == yes_no("I looked in every room.\n\n**None.**") == "no"
    assert yes_no("Yes, one.\n\nThe other rooms have none.") == "yes"
    assert yes_no("**No.**") == "no"
    assert yes_no("Checked every room.\n\nAnswer: no") == "no"
    assert yes_no("Yes, there is one.") == "yes"
    assert yes_no("No bathtub, but yes a shower.") == "no"  # ambiguous last line: opening word wins
    lettered = choice("ABCD", case_sensitive=True)
    assert lettered("It is a kitchen with a fridge, so B.") == "B"  # the article "a" does not count
    assert lettered("(C)") == "C"
    assert lettered("I would say B, not A.") == "A"  # last option named wins, as documented
    assert choice(["swimming pool", "sofa"])("no swimming pool, just a sofa") == "sofa"
    with pytest.raises(ValueError, match="no option"):
        lettered("no idea")
    with pytest.raises(ValueError, match="no number"):
        first_number("none")
    for reply in ("maybe\n\nunclear", "Not sure.", "None of the cameras worked.", "Yesterday."):
        with pytest.raises(ValueError, match="not a yes/no"):
            yes_no(reply)
