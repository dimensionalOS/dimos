# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Callable, Iterator
import json
from pathlib import Path
import threading
import time
from unittest.mock import Mock

import pytest
from pytest_mock import MockerFixture

from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.introspection.module.info import extract_rpc_info
from dimos.core.module import Module, ModuleConfig
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import ModuleProxyProtocol, RPCClient
from dimos.core.stream import In, Out
from dimos.msgs.raw.actionlib_msgs.GoalID import GoalID
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.String import String
from dimos.orchestration import engine
from dimos.orchestration.binding import Deployed, bind, resolve
from dimos.orchestration.engine import (
    AfterTimer,
    Call,
    CancelDeadline,
    ReturnItem,
    SendCancel,
    SendStart,
    StreamItem,
)
from dimos.orchestration.loader import load_and_check
from dimos.orchestration.orchestrator import Orchestrator, _remaining
from dimos.utils.testing.waiting import wait_until

JOB = """\
root = "Job"

[constants]
SUCCEEDED = 3

[[stream_value]]
name = "status"
stream = "FakeBase.status"
field = "status"

[[stream_value]]
name = "reached"
stream = "FakeBase.status"
field = "goal_id.id"

[[activity]]
name = "go"
start = "FakeBase.go_to"
cancel = "FakeBase.halt"

[[activity]]
name = "mark"
start = "FakeBase.mark"

[[node]]
name = "Job"
children = ["Going", "Arrived"]
initial = "Going"

[[node]]
name = "Going"
activity = "go"
args = { name = "'lobby'" }
result = "job.goal"

[[node.transition]]
if = "status == SUCCEEDED && reached == job.goal"
goto = "Arrived"

[[node]]
name = "Arrived"
activity = "mark"

[[node.transition]]
after = 60.0
goto = "Going"
"""

Build = Callable[..., ModuleCoordinator]

GO_TO_ARGS = "args = { name = \"'lobby'\" }"

# Each row replaces one piece of the job file and gives the problem the blueprint must raise.
UNBOUND: list[tuple[str, str, str]] = [
    (
        'start = "FakeBase.go_to"',
        'start = "FakeBase.goto"',
        "activity `go`: `start` names `FakeBase.goto`, and `FakeBase` has no RPC `goto`",
    ),
    (
        'start = "FakeBase.mark"',
        'start = "Base.mark"',
        "activity `mark`: `start` names `Base.mark`, and `Base` is not a deployed module",
    ),
    (
        'cancel = "FakeBase.halt"',
        'cancel = "FakeBase.go_to"',
        "activity `go`: `cancel` RPC `FakeBase.go_to` needs `name`",
    ),
    (
        GO_TO_ARGS,
        "args = { nmae = \"'lobby'\" }",
        "node `Going`: `args` names `nmae`, which is not a parameter of `FakeBase.go_to`",
    ),
    (
        GO_TO_ARGS,
        "args = {}",
        "node `Going`: `args` has no entry for `name`, which `FakeBase.go_to` needs",
    ),
    (
        GO_TO_ARGS,
        "args = { name = 5 }",
        "node `Going`: `args` entry `name`: `5` gives INT, and STRING is needed",
    ),
    (
        'stream = "FakeBase.status"\nfield = "status"',
        'stream = "FakeBase.state"\nfield = "status"',
        "stream value `status`: `stream` names `FakeBase.state`, and `FakeBase` has no stream `state`",
    ),
    (
        'field = "goal_id.id"',
        'field = "goal_id.idd"',
        "stream value `reached`: `field` names `goal_id.idd`, which is not a field of `GoalStatus`",
    ),
    (
        'field = "goal_id.id"',
        'field = "goal_id.id.typo"',
        "stream value `reached`: `field` names `goal_id.id.typo`, which is not a field of `GoalStatus`",
    ),
    ("reached == job.goal", "reached == 5", "node `Going`: `if`"),
    (
        "after = 60.0",
        'on = "FakeBase.nope"',
        "node `Arrived`: `on` names `FakeBase.nope`, and `FakeBase` has no stream `nope`",
    ),
    (
        'activity = "mark"',
        'activity = "mark"\nresult = "job.goal"',
        "key `job.goal` is written by `Going` and `Arrived`, and their `start` RPCs return "
        "different shapes",
    ),
]


# The namespace the Orchestrator is in, the deployed modules, and what `FakeBase.go_to` then names.
NEAREST: list[tuple[str, set[str], str]] = [
    ("", {"FakeBase"}, "FakeBase.go_to"),
    ("robot1", {"robot1/fakebase", "robot2/fakebase"}, "robot1/fakebase.go_to"),
    ("fleet/robot1", {"fleet/fakebase", "FakeBase"}, "fleet/fakebase.go_to"),
    ("robot1", {"FakeBase"}, "FakeBase.go_to"),
    ("robot1", {"robot2/fakebase"}, "FakeBase.go_to"),
]


class FakeBaseConfig(ModuleConfig):
    # With a name, start() returns only once the module of that name has started.
    start_after: str | None = None


class FakeBase(Module):
    """Reports each goal as reached, by its id, until it is halted."""

    config: FakeBaseConfig
    status: Out[GoalStatus]
    orchestrator_request: Out[String]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._calls: list[str] = []
        self._halted = threading.Event()

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.start_after is not None:
            other_started = threading.Event()

            def on_event(event: ModuleEvent) -> None:
                if (event.event, event.name) == ("module_started", self.config.start_after):
                    other_started.set()

            self.watch_modules(on_event)
            assert other_started.wait(30.0)

    @rpc
    def go_to(self, name: str) -> str:
        self._calls.append(f"go_to {name}")
        reached = GoalStatus(goal_id=GoalID(id=name), status=GoalStatus.SUCCEEDED)
        threading.Thread(target=self._report, args=(reached,), daemon=True).start()
        return name

    def _report(self, reached: GoalStatus) -> None:
        for _ in range(200):
            if self._halted.wait(0.05):
                return
            self.status.publish(reached)

    @rpc
    def halt(self) -> None:
        self._calls.append("halt")
        self._halted.set()

    @rpc
    def mark(self) -> None:
        self._calls.append("mark")

    @rpc
    def boom(self, name: str) -> str:
        self._calls.append(f"boom {name}")
        raise RuntimeError(f"cannot go to {name}")

    @rpc
    def request(self, text: str) -> None:
        self.orchestrator_request.publish(String(text))

    @rpc
    def calls(self) -> list[str]:
        return list(self._calls)


class StartsLast(Module):
    """Its start() returns once the Orchestrator has started, and keeps what the base was asked by then."""

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._asked_before: list[str] = []

    @rpc
    def start(self) -> None:
        super().start()
        started: dict[str, RPCClient] = {}
        both_started = threading.Event()

        def on_event(event: ModuleEvent) -> None:
            if event.event == "module_started":
                started[event.name] = self.module_client(event)
                if {"FakeBase", "Orchestrator"} <= started.keys():
                    both_started.set()

        self.watch_modules(on_event)
        assert both_started.wait(30.0)
        self._asked_before = started["FakeBase"].calls()

    @rpc
    def asked_before(self) -> list[str]:
        return list(self._asked_before)


class Listener(Module):
    """Keeps what the Orchestrator publishes, and asks it for its state."""

    orchestrator_state: In[String]
    orchestrator_state_request: Out[Bool]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._states: list[str] = []

    @rpc
    def start(self) -> None:
        super().start()
        self.orchestrator_state.subscribe(lambda message: self._states.append(message.data))

    @rpc
    def states(self) -> list[str]:
        return list(self._states)

    @rpc
    def request_state(self) -> None:
        self.orchestrator_state_request.publish(Bool(True))


def _deployed() -> Deployed:
    return Deployed(
        modules=frozenset({"FakeBase"}),
        rpcs={f"FakeBase.{name}": extract_rpc_info(fn) for name, fn in FakeBase.rpcs.items()},
        streams={"FakeBase.status": GoalStatus},
    )


def _written(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "job.toml"
    path.write_text(text)
    return path


def _blueprint(job: Path) -> Blueprint:
    return autoconnect(FakeBase.blueprint(), Orchestrator.blueprint(file=job))


def test_the_job_file_fits_the_blueprint(tmp_path: Path) -> None:
    assert bind(load_and_check(_written(tmp_path, JOB)), _deployed()).problems == ()


@pytest.mark.parametrize(("old", "new", "problem"), UNBOUND)
def test_a_file_that_does_not_fit_the_blueprint(
    tmp_path: Path, old: str, new: str, problem: str
) -> None:
    assert JOB.count(old) == 1
    problems = bind(load_and_check(_written(tmp_path, JOB.replace(old, new))), _deployed()).problems
    assert any(problem in found for found in problems), problems


@pytest.mark.parametrize(("namespace", "modules", "start"), NEAREST)
def test_a_module_name_means_the_nearest_module_from_the_namespace_outward(
    tmp_path: Path, namespace: str, modules: set[str], start: str
) -> None:
    definition = resolve(load_and_check(_written(tmp_path, JOB)), namespace, modules)
    assert definition.activities[0].start == start


def test_an_alias_means_the_module_it_maps_to(tmp_path: Path) -> None:
    job = _written(tmp_path, JOB.replace("FakeBase.", "Base."))
    definition = resolve(load_and_check(job), "", {"FakeBase"}, {"base": "fakebase"})
    assert definition.activities[0].start == "FakeBase.go_to"


def _calls_with(
    coordinator: ModuleCoordinator, wanted: set[str], base: ModuleProxyProtocol | None = None
) -> list[str]:
    """The fake's calls, read a moment after it has had every wanted one."""
    base = base or coordinator.get_instance(FakeBase)
    wait_until(
        lambda: wanted <= set(base.calls()),
        timeout=10.0,
        interval=0.05,
        message=f"FakeBase never had {sorted(wanted)}",
    )
    # A call sent twice would come from another process, so there is nothing to wait on.
    time.sleep(0.2)
    calls: list[str] = base.calls()
    return calls


def test_the_orchestrator_reaches_a_node_that_needs_a_message_and_a_return(
    tmp_path: Path, build: Build
) -> None:
    coordinator = build(_blueprint(_written(tmp_path, JOB)))
    calls = _calls_with(coordinator, {"halt", "mark"})
    # Arrived starts mark, and it is entered only once go_to returned and a status matched it.
    assert calls[0] == "go_to lobby"
    assert sorted(calls[1:]) == ["halt", "mark"]


@pytest.mark.parametrize("orchestrator_inside", [True, False])
def test_the_orchestrator_drives_a_module_in_a_namespace(
    tmp_path: Path, build: Build, orchestrator_inside: bool
) -> None:
    if orchestrator_inside:
        blueprint = _blueprint(_written(tmp_path, JOB)).namespace("robot1")
    else:
        job = _written(tmp_path, JOB.replace("FakeBase.", "robot1/FakeBase."))
        blueprint = autoconnect(
            FakeBase.blueprint().namespace("robot1"), Orchestrator.blueprint(file=job)
        )
    calls = _calls_with(build(blueprint), {"halt", "mark"})
    assert calls[0] == "go_to lobby"
    assert sorted(calls[1:]) == ["halt", "mark"]


def test_the_nearest_module_is_driven_when_one_farther_out_starts_first(
    tmp_path: Path, build: Build
) -> None:
    robot = autoconnect(
        FakeBase.blueprint(start_after="FakeBase"),
        Orchestrator.blueprint(file=_written(tmp_path, JOB)),
    ).namespace("robot1")
    coordinator = build(autoconnect(FakeBase.blueprint(), robot))

    calls = _calls_with(coordinator, {"halt", "mark"}, coordinator.get_instance("robot1/fakebase"))
    assert calls[0] == "go_to lobby"
    assert coordinator.get_instance("fakebase").calls() == []


def test_the_first_activity_waits_for_a_module_the_file_does_not_name(
    tmp_path: Path, build: Build
) -> None:
    coordinator = build(autoconnect(_blueprint(_written(tmp_path, JOB)), StartsLast.blueprint()))

    assert coordinator.get_instance(StartsLast).asked_before() == []
    assert _calls_with(coordinator, {"halt", "mark"})[0] == "go_to lobby"


def test_an_on_waits_for_a_message_on_its_stream(tmp_path: Path, build: Build) -> None:
    arrived = 'if = "status == SUCCEEDED && reached == job.goal"'
    assert JOB.count(arrived) == 1
    job = _written(tmp_path, JOB.replace(arrived, f'on = "FakeBase.status"\n{arrived}'))
    calls = _calls_with(build(_blueprint(job)), {"halt", "mark"})
    assert calls[0] == "go_to lobby"


def test_a_request_to_the_orchestrator_reaches_the_file(tmp_path: Path, build: Build) -> None:
    arrived = 'if = "status == SUCCEEDED && reached == job.goal"'
    request = 'on = "Orchestrator.orchestrator_request"\nif = "request == \'arrive\'"'
    value = '[[stream_value]]\nname = "request"\nstream = "Orchestrator.orchestrator_request"\nfield = "data"\n\n'
    job = _written(
        tmp_path, JOB.replace(arrived, request).replace("[[activity]]", value + "[[activity]]", 1)
    )
    base = build(_blueprint(job)).get_instance(FakeBase)

    def arrived_on_request() -> bool:
        base.request("arrive")
        return "mark" in base.calls()

    wait_until(arrived_on_request, timeout=10.0, interval=0.1, message="the request never arrived")
    assert base.calls()[0] == "go_to lobby"


def test_a_fault_cancels_every_activity_once(tmp_path: Path, build: Build) -> None:
    job = _written(tmp_path, JOB.replace('start = "FakeBase.go_to"', 'start = "FakeBase.boom"'))
    calls = _calls_with(build(_blueprint(job)), {"halt"})
    # Nothing handles the failed start, so the fault sends the one cancel in the file.
    assert calls == ["boom lobby", "halt"]


def test_stopping_the_orchestrator_cancels_the_activity_under_way(
    tmp_path: Path, build: Build
) -> None:
    # No status ever matches, so Going stays active with go_to under way.
    assert JOB.count("SUCCEEDED = 3") == 1
    coordinator = build(
        _blueprint(_written(tmp_path, JOB.replace("SUCCEEDED = 3", "SUCCEEDED = 99")))
    )
    assert _calls_with(coordinator, {"go_to lobby"}) == ["go_to lobby"]
    coordinator.get_instance(Orchestrator).stop()
    assert _calls_with(coordinator, {"halt"}) == ["go_to lobby", "halt"]


def test_a_file_that_does_not_fit_the_blueprint_fails_the_build(
    tmp_path: Path, build: Build
) -> None:
    job = _written(tmp_path, JOB.replace('start = "FakeBase.go_to"', 'start = "FakeBase.goto"'))
    with pytest.raises(Exception, match="`FakeBase` has no RPC `goto`"):
        build(_blueprint(job))


@pytest.fixture
def bound(tmp_path: Path) -> Iterator[tuple[Orchestrator, Mock]]:
    """An Orchestrator bound to the job file and running, with a mock for its RPC client."""
    orchestrator = Orchestrator(file=_written(tmp_path, JOB))
    client, sent = orchestrator.rpc, Mock()
    orchestrator.rpc = sent
    orchestrator._checked = bind(load_and_check(orchestrator.config.file), _deployed())
    orchestrator._rpcs = _deployed().rpcs
    orchestrator._running = True
    yield orchestrator, sent
    orchestrator.rpc = client
    orchestrator._close_module()


def test_no_start_is_sent_once_the_orchestrator_has_stopped(
    bound: tuple[Orchestrator, Mock],
) -> None:
    orchestrator, sent = bound
    go = Call(1, "Going", "start", "sent", frozenset(), "FakeBase.go_to", {"name": "lobby"})
    halt = Call(2, "Going", "cancel", "sent", frozenset(), "FakeBase.halt", {})
    orchestrator._halt()
    orchestrator._perform([SendStart(go), SendCancel(halt)])
    assert [call.args[0] for call in sent.call.call_args_list] == ["FakeBase/halt"]


def test_an_engine_error_cancels_every_activity(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture
) -> None:
    orchestrator, sent = bound
    assert orchestrator._checked is not None
    mocker.patch.object(engine, "step", side_effect=RuntimeError("broken"))
    orchestrator._add(StreamItem("FakeBase.status"))
    orchestrator._run(orchestrator._checked)
    assert [call.args[0] for call in sent.call.call_args_list] == ["FakeBase/go_to"]
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == ["FakeBase/halt"]


ARRIVED = {
    "node": "Going",
    "cause": "if status == SUCCEEDED && reached == job.goal",
    "goto": "Arrived",
}


def test_the_orchestrator_publishes_its_state_with_its_definition(
    tmp_path: Path, build: Build
) -> None:
    job = _written(tmp_path, JOB)
    blueprint = autoconnect(
        FakeBase.blueprint(), Listener.blueprint(), Orchestrator.blueprint(file=job)
    )
    listener = build(blueprint).get_instance(Listener)

    def arrived() -> list[dict[str, object]]:
        states = [json.loads(state) for state in listener.states()]
        return [state for state in states if state["active"] == ["Job", "Arrived"]]

    wait_until(lambda: bool(arrived()), timeout=10.0, interval=0.05)
    assert arrived()[0]["transitions"] == [ARRIVED]
    definition = arrived()[0]["definition"]
    assert definition["root"] == "Job"
    assert definition["nodes"][1]["transitions"][0]["if"] == ARRIVED["cause"].removeprefix("if ")
    rpcs = arrived()[0]["rpcs"]
    assert set(rpcs) == {"FakeBase.go_to", "FakeBase.halt", "FakeBase.mark"}
    assert rpcs["FakeBase.go_to"]["signature"] == "(self, name: str) -> str"
    assert arrived()[0]["streams"] == {"FakeBase.status": "actionlib_msgs.GoalStatus"}


def test_a_state_request_is_answered_on_the_state_stream(tmp_path: Path, build: Build) -> None:
    job = _written(tmp_path, JOB)
    blueprint = autoconnect(
        FakeBase.blueprint(), Listener.blueprint(), Orchestrator.blueprint(file=job)
    )
    listener = build(blueprint).get_instance(Listener)

    def answers() -> list[dict[str, object]]:
        states = [json.loads(state) for state in listener.states()]
        return [state for state in states if state["handled"] == "state request"]

    wait_until(lambda: bool(listener.states()), timeout=10.0, interval=0.05)
    listener.request_state()
    wait_until(lambda: bool(answers()), timeout=10.0, interval=0.05)
    assert answers()[0]["transitions"] == []
    assert answers()[0]["definition"]["root"] == "Job"


def test_a_state_request_repeats_the_last_state_and_false_asks_nothing(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture
) -> None:
    orchestrator, _ = bound
    assert orchestrator._checked is not None
    heard = _heard(orchestrator)
    orchestrator._on_state_request(Bool(True))
    assert heard == []
    mocker.patch.object(orchestrator, "_next", return_value=None)
    orchestrator._run(orchestrator._checked)
    orchestrator._on_state_request(Bool(False))
    orchestrator._on_state_request(Bool(True))
    assert [(state["seq"], state["handled"]) for state in heard] == [
        (1, "startup"),
        (2, "state request"),
    ]
    assert heard[1]["active"] == heard[0]["active"]
    assert heard[1]["calls"] == heard[0]["calls"]


def _heard(orchestrator: Orchestrator) -> list[dict[str, object]]:
    """Collects each state the Orchestrator publishes from here on."""
    heard: list[dict[str, object]] = []
    orchestrator.orchestrator_state.subscribe(
        lambda message: heard.append(json.loads(message.data))
    )
    return heard


def test_the_state_stream_has_each_step_that_changed_more_than_a_stream_value(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture
) -> None:
    orchestrator, sent = bound
    assert orchestrator._checked is not None
    heard = _heard(orchestrator)
    steps: list[Callable[[], object]] = [
        lambda: StreamItem("FakeBase.status", {"status": 1, "reached": "lobby"}),
        lambda: ReturnItem(sent.call.call_args_list[0].args[2].args[0], "lobby"),
        lambda: StreamItem("FakeBase.status", {"status": 3, "reached": "lobby"}),
        lambda: None,
    ]
    mocker.patch.object(orchestrator, "_next", side_effect=lambda: steps.pop(0)())
    orchestrator._run(orchestrator._checked)

    going = Call(1, "Going", "start", "sent", frozenset(), "FakeBase.go_to", {"name": "lobby"})
    assert [state["handled"] for state in heard] == [
        "startup",
        "start of FakeBase.go_to returned",
        "message on FakeBase.status",
    ]
    assert heard[0].pop("definition")["root"] == "Job"
    heard[0].pop("rpcs")
    heard[0].pop("streams")
    assert heard[0] | {"timers": []} == {
        "seq": 1,
        "handled": "startup",
        "transitions": [],
        "fault": None,
        "active": ["Job", "Going"],
        "blackboard": {},
        "calls": [
            {
                "node": "Going",
                "kind": "start",
                "phase": "sent",
                "rpc": going.rpc,
                "args": going.args,
            }
        ],
        "timers": [],
    }
    arrived = heard[2]
    assert arrived["transitions"] == [ARRIVED]
    assert arrived["active"] == ["Job", "Arrived"]
    assert arrived["blackboard"] == {"status": 3, "reached": "lobby", "job.goal": "lobby"}
    assert [(call["kind"], call["rpc"]) for call in arrived["calls"]] == [
        ("cancel", "FakeBase.halt"),
        ("start", "FakeBase.mark"),
    ]
    assert [(timer["kind"], timer["node"]) for timer in arrived["timers"]] == [
        ("cancel_deadline", "Going"),
        ("after", "Arrived"),
    ]


@pytest.mark.parametrize(
    ("engine_breaks", "handled", "fault"),
    [
        (
            False,
            "start of FakeBase.go_to raised",
            {"rule": "a `failed` that no node handles", "node": "Going"},
        ),
        (True, "engine error", {"rule": "an engine error: RuntimeError: broken", "node": None}),
    ],
)
def test_the_state_stream_has_each_fault(
    bound: tuple[Orchestrator, Mock],
    mocker: MockerFixture,
    engine_breaks: bool,
    handled: str,
    fault: dict[str, str | None],
) -> None:
    orchestrator, sent = bound
    assert orchestrator._checked is not None
    heard = _heard(orchestrator)
    sent.call.side_effect = lambda name, arguments, returned: returned(RuntimeError("no"))
    if engine_breaks:
        mocker.patch.object(engine, "step", side_effect=RuntimeError("broken"))
    orchestrator._run(orchestrator._checked)
    assert heard[-1]["handled"] == handled
    assert heard[-1]["fault"] == fault
    assert heard[-1]["active"] == []


def test_only_cancellation_counts_down_while_the_graph_is_paused() -> None:
    after = AfterTimer("work", 4.0, 0)
    cancel = CancelDeadline("work", 2.0, 1)
    deadlines = {cancel: 102.0}
    assert _remaining(after, 0.0, 101.9, deadlines) == 4.0
    assert _remaining(cancel, 0.0, 101.9, deadlines) == pytest.approx(0.1)
    assert _remaining(cancel, 4.0, 101.9, deadlines) == pytest.approx(0.1)


def test_after_transition_wakes_on_its_simulation_tick(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    job = """
root = "Job"
[[node]]
name = "Job"
children = ["Waiting", "Finished"]
initial = "Waiting"
[[node]]
name = "Waiting"
[[node.transition]]
after = 4.0
goto = "Finished"
[[node]]
name = "Finished"
[[node.transition]]
after = 1.0
goto = "Waiting"
"""
    orchestrator = Orchestrator(file=_written(tmp_path, job), use_sim_time=True)
    heard = _heard(orchestrator)
    waiting = threading.Event()
    wait = orchestrator._wake.wait

    def waiting_for_tick(timeout: float | None = None) -> bool:
        waiting.set()
        return wait(timeout)

    mocker.patch.object(orchestrator._wake, "wait", side_effect=waiting_for_tick)
    try:
        orchestrator.start()
        orchestrator.clock.advance(SampleHeader(clock_id="test", time_ns=0))
        orchestrator.on_system_modules([])
        assert waiting.wait(2)
        assert heard[-1]["active"] == ["Job", "Waiting"]
        waiting.clear()
        orchestrator.clock.advance(SampleHeader(clock_id="test", time_ns=3_999_000_000))
        assert waiting.wait(2)
        assert heard[-1]["active"] == ["Job", "Waiting"]
        orchestrator.clock.advance(SampleHeader(clock_id="test", time_ns=4_000_000_000))
        wait_until(lambda: heard[-1]["active"] == ["Job", "Finished"], timeout=2)
        assert heard[-1]["handled"] == "after timer of Waiting"
    finally:
        orchestrator.stop()


def test_state_request_uses_cancellation_deadline_from_published_step(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    orchestrator = Orchestrator(
        file=_written(tmp_path, JOB), use_sim_time=True, cancel_deadline_s=2.0
    )
    checked = bind(load_and_check(orchestrator.config.file), _deployed())
    heard = _heard(orchestrator)
    host = mocker.patch("dimos.orchestration.orchestrator.time")
    host.monotonic.return_value = 100.0
    cancel = CancelDeadline("Going", 2.0, 1)
    try:
        orchestrator._running = True
        orchestrator._perform([engine.SetTimer(cancel)])
        orchestrator._publish(checked, engine.Runtime({}, timers=(cancel,)), 0.0, "startup", [])
        host.monotonic.return_value = 101.9
        orchestrator._on_state_request(Bool(True))
        host.monotonic.return_value = 102.0
        assert orchestrator._next() == engine.TimerItem(cancel)
        orchestrator._perform([engine.ClearTimer(cancel)])
        orchestrator._on_state_request(Bool(True))
        assert [msg["timers"][0]["due_in_s"] for msg in heard] == pytest.approx([2.0, 0.1, 0.0])
    finally:
        orchestrator.stop()
