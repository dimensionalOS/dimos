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
from concurrent.futures import Future, ThreadPoolExecutor, wait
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
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.raw.actionlib_msgs.GoalID import GoalID
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.String import String
from dimos.orchestration import engine
from dimos.orchestration.binding import Deployed, bind, resolve
from dimos.orchestration.engine import Call, SendCancel, SendStart, StreamItem
from dimos.orchestration.loader import load_and_check
from dimos.orchestration.orchestrator import Orchestrator
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.call_pool import CallPool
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


class FakeBase(Module):
    """Reports each goal as reached, by its id, until it is halted."""

    status: Out[GoalStatus]
    orchestrator_request: Out[String]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._calls: list[str] = []
        self._halted = threading.Event()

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


def _calls_with(coordinator: ModuleCoordinator, wanted: set[str]) -> list[str]:
    """The fake's calls, read a moment after it has had every wanted one."""
    base = coordinator.get_instance(FakeBase)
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
        return {"mark", "halt"} <= set(base.calls())

    wait_until(arrived_on_request, timeout=10.0, interval=0.1, message="the request never arrived")
    # The unrelated mark may run first. Only halt must follow go_to.
    assert [call for call in base.calls() if call != "mark"] == ["go_to lobby", "halt"]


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
    # Seeing the handler run does not guarantee its reply arrived before stop.
    # Only an outstanding start warrants a second halt. Test both orders below.
    assert _calls_with(coordinator, {"halt"}) in (
        ["go_to lobby", "halt"],
        ["go_to lobby", "halt", "halt"],
    )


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


def test_an_unrelated_start_can_run_while_a_cancel_waits_for_its_start(
    bound: tuple[Orchestrator, Mock], tmp_path: Path
) -> None:
    orchestrator, sent = bound
    job = JOB.replace('if = "status == SUCCEEDED && reached == job.goal"', 'if = "true"')
    checked = bind(load_and_check(_written(tmp_path, job)), _deployed())
    runtime, effects = engine.start(checked, 0.0)
    orchestrator._perform(effects)
    assert [call.args[0] for call in sent.call.call_args_list] == [
        "FakeBase/go_to",
        "FakeBase/mark",
    ]

    sent.call.call_args_list[0].args[2]("lobby")
    runtime, effects = engine.step(checked, runtime, orchestrator._queue.popleft(), 0.1)
    orchestrator._perform(effects)
    assert [call.args[0] for call in sent.call.call_args_list] == [
        "FakeBase/go_to",
        "FakeBase/mark",
        "FakeBase/halt",
    ]
    assert "job.goal" not in runtime.blackboard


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

    # The first halt may have reached the base before go_to. Its reply must trigger another.
    sent.call.call_args.args[2]("lobby")
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == [
        "FakeBase/halt",
        "FakeBase/halt",
    ]
    assert not orchestrator._queue


@pytest.fixture
def starting(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture
) -> tuple[Orchestrator, Mock, Mock]:
    """Leave go_to unanswered. The bound fixture owns the real client's cleanup."""
    orchestrator, sent = bound
    assert orchestrator._checked is not None
    close = mocker.patch.object(Module, "stop")
    _, effects = engine.start(orchestrator._checked, 0.0)
    orchestrator._perform(effects)
    return orchestrator, sent, close


def test_stop_cancels_once_if_the_start_already_returned(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, _ = starting
    sent.call.call_args.args[2]("lobby")
    orchestrator.stop()
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))


def test_worker_shutdown_after_an_explicit_stop_does_not_cancel_again(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    sent.call.call_args.args[2]("lobby")
    orchestrator.stop()
    # The worker also calls stop during teardown, after Module has closed its RPC client.
    orchestrator.stop()
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))
    close.assert_called_once_with()


def test_stop_cancels_a_blocked_start_then_cancels_again_when_it_returns(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, _ = starting

    def unblock(name: str, args: object) -> None:
        sent.call_nowait.side_effect = None
        sent.call.call_args.args[2]("lobby")

    sent.call_nowait.side_effect = unblock
    orchestrator.stop()
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == [
        "FakeBase/halt",
        "FakeBase/halt",
    ]


def test_stop_repeats_a_cancel_that_preceded_publication(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture
) -> None:
    orchestrator, sent = bound
    # As in starting, let bound close the real client after restoring it.
    mocker.patch.object(Module, "stop")
    orchestrator.config.cancel_deadline_s = 0.0
    publishing, cancelled = threading.Event(), threading.Event()
    trace: list[str] = []

    def publish(name: str, args: object, returned: object) -> None:
        publishing.set()
        assert cancelled.wait(2.0)
        trace.append(name)

    def cancel(name: str, args: object) -> None:
        trace.append(name)
        cancelled.set()

    sent.call.side_effect = publish
    sent.call_nowait.side_effect = cancel
    assert orchestrator._checked is not None
    _, effects = engine.start(orchestrator._checked, 0.0)
    thread = threading.Thread(target=orchestrator._perform, args=(effects,))
    orchestrator._thread = thread
    thread.start()
    try:
        assert publishing.wait(2.0)
        orchestrator.stop()
    finally:
        cancelled.set()
        thread.join(timeout=2.0)
    assert not thread.is_alive()
    assert trace == ["FakeBase/halt", "FakeBase/go_to", "FakeBase/halt"]


@pytest.mark.parametrize("already_sending", [False, True])
def test_stop_orders_the_last_cancel_after_a_zenoh_retry(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture, already_sending: bool
) -> None:
    orchestrator, _ = bound
    mocker.patch.object(Module, "stop")
    session = mocker.patch.object(ZenohRPC, "session", new_callable=mocker.PropertyMock)
    callback = mocker.patch("dimos.protocol.rpc.zenohrpc.zenoh.handlers.Callback")
    orchestrator.rpc = ZenohRPC()
    orchestrator.config.cancel_deadline_s = 0.0
    retrying, cancelled = threading.Event(), threading.Event()
    trace: list[str] = []

    def publish(key: str, *args: object, **kwargs: object) -> None:
        name = key.rsplit("/", 1)[-1]
        if name == "go_to" and trace:
            retrying.set()
            assert cancelled.wait(2.0)
        trace.append(name)
        if name == "halt":
            cancelled.set()

    session.return_value.get.side_effect = publish
    assert orchestrator._checked is not None
    _, effects = engine.start(orchestrator._checked, 0.0)
    orchestrator._perform(effects)
    no_reply = callback.call_args.kwargs["drop"]
    if not already_sending:
        orchestrator._unsubscribes.append(no_reply)
        orchestrator.stop()
        assert trace == ["go_to", "halt"]
        return

    with ThreadPoolExecutor(max_workers=1) as pool:
        retry = pool.submit(no_reply)
        try:
            assert retrying.wait(2.0)
            orchestrator.stop()
        finally:
            cancelled.set()
        retry.result(timeout=2.0)
    assert trace == ["go_to", "halt", "go_to", "halt"]


def test_stop_handles_a_late_start_reply_during_stream_cleanup(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    orchestrator.config.cancel_deadline_s = 0.0
    returned = sent.call.call_args.args[2]
    orchestrator._unsubscribes.append(lambda: returned("lobby"))
    orchestrator.stop()
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == ["FakeBase/halt"] * 2
    close.assert_called_once_with()


def test_stop_keeps_the_start_until_stream_cleanup_can_be_retried(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    orchestrator.config.cancel_deadline_s = 0.0
    unsubscribe = Mock(side_effect=[OSError("stream failed"), None])
    orchestrator._unsubscribes.append(unsubscribe)
    with pytest.raises(OSError, match="stream failed"):
        orchestrator.stop()
    sent.stop.assert_not_called()
    sent.call.call_args.args[2]("lobby")
    orchestrator.stop()
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == ["FakeBase/halt"] * 2
    assert unsubscribe.call_count == 2
    close.assert_called_once_with()


@pytest.fixture(params=[ZenohRPC, LCMRPC])
def stop_during_drain(
    request: pytest.FixtureRequest, tmp_path: Path, mocker: MockerFixture
) -> Iterator[tuple[Orchestrator, Future[None]]]:
    backend = request.param
    pool = CallPool(max_workers=1)
    mocker.patch(f"{backend.__module__}.CallPool", return_value=pool)
    mocker.patch("dimos.protocol.service.lcmservice.lcm_mod.LCM")
    mocker.patch.object(backend, "start")
    serve = mocker.patch.object(backend, "serve_rpc")
    module = Orchestrator(file=tmp_path / "job.toml", rpc_transport=backend, rpc_name="run/job")
    draining = threading.Event()
    shutdown = pool.shutdown

    def drain(*, wait: bool = True) -> None:
        draining.set()
        shutdown(wait=wait)

    def request_stop() -> None:
        assert draining.wait(2.0)
        (handler,) = (
            item.args[0] for item in serve.call_args_list if item.args[1] == "run/job/stop"
        )
        handler()

    mocker.patch.object(pool, "shutdown", side_effect=drain)
    try:
        yield module, pool.get().submit(request_stop)
    finally:
        draining.set()
        shutdown()
        Module.stop(module)


def test_stop_rpc_reports_pending_while_undeploy_drains_its_pool(
    stop_during_drain: tuple[Orchestrator, Future[None]],
) -> None:
    module, request = stop_during_drain
    module.stop()
    with pytest.raises(RuntimeError, match="shutdown is still in progress"):
        request.result(timeout=2.0)
    assert module.rpc is None


def test_stop_rpc_cannot_confirm_a_close_that_later_fails(
    stop_during_drain: tuple[Orchestrator, Future[None]], mocker: MockerFixture
) -> None:
    module, request = stop_during_drain
    close = mocker.patch.object(module.rpc, "stop", side_effect=OSError("RPC close failed"))
    try:
        with pytest.raises(OSError, match="RPC close failed"):
            module.stop()
    finally:
        mocker.stop(close)
    with pytest.raises(RuntimeError, match="shutdown is still in progress"):
        request.result(timeout=2.0)
    assert module.rpc is not None
    module.stop()
    assert module.rpc is None


def test_concurrent_stop_waits_for_the_start_reply_and_local_cleanup(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    cancelled = threading.Event()
    unloading = threading.Event()
    closing = threading.Event()
    release = threading.Event()

    def unload() -> None:
        unloading.set()
        orchestrator.stop()

    def cleanup() -> None:
        closing.set()
        assert release.wait(2.0)

    sent.call_nowait.side_effect = lambda *_: cancelled.set()
    close.side_effect = cleanup
    with ThreadPoolExecutor(max_workers=2) as pool:
        explicit = pool.submit(orchestrator.stop)
        assert cancelled.wait(2.0)
        worker = pool.submit(unload)
        assert unloading.wait(2.0)
        returned_before_reply = wait([worker], timeout=0.1).done
        sent.call.call_args.args[2]("lobby")
        assert closing.wait(2.0)
        returned_before_close = wait([worker], timeout=0.1).done
        release.set()
        explicit.result(timeout=2.0)
        worker.result(timeout=2.0)

    assert not returned_before_reply
    assert not returned_before_close
    assert sent.call_nowait.call_count == 2
    close.assert_called_once_with()


def test_a_failed_local_stop_can_be_retried_without_resending_cancels(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    sent.call.call_args.args[2]("lobby")
    close.side_effect = [OSError("close failed"), None]
    with pytest.raises(OSError, match="close failed"):
        orchestrator.stop()
    orchestrator.stop()
    orchestrator.stop()
    assert close.call_count == 2
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))


def test_an_rpc_close_failure_is_retried_before_unload(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    module = Orchestrator(file=_written(tmp_path, JOB))
    failure = mocker.patch.object(module.rpc, "stop", side_effect=OSError("RPC close failed"))
    try:
        with pytest.raises(OSError, match="RPC close failed"):
            module.stop()
        assert module.rpc is not None
    finally:
        mocker.stop(failure)
        module.stop()
    assert module.rpc is None


def test_a_blocked_engine_prevents_local_close_until_a_retry(
    starting: tuple[Orchestrator, Mock, Mock], mocker: MockerFixture
) -> None:
    orchestrator, sent, close = starting
    mocker.patch("dimos.orchestration.orchestrator.DEFAULT_THREAD_JOIN_TIMEOUT", 0.05)
    release = threading.Event()
    engine_thread = threading.Thread(target=release.wait)
    orchestrator._thread = engine_thread
    engine_thread.start()
    try:
        with pytest.raises(TimeoutError, match="engine"):
            orchestrator.stop()
        close.assert_not_called()
        sent.stop.assert_not_called()
        sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))
        sent.call.call_args.args[2]("lobby")
    finally:
        release.set()
        engine_thread.join(timeout=2.0)
    orchestrator.stop()
    close.assert_called_once_with()
    assert sent.call_nowait.call_count == 2


def test_local_close_waits_for_an_in_flight_cancel_resend(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    orchestrator.config.cancel_deadline_s = 0.05
    first, resending, release = threading.Event(), threading.Event(), threading.Event()

    def cancel(name: str, args: object) -> None:
        if not first.is_set():
            first.set()
            assert resending.wait(2.0)
            return
        resending.set()
        assert release.wait(2.0)

    def reply() -> None:
        assert first.wait(2.0)
        sent.call.call_args.args[2]("lobby")

    sent.call_nowait.side_effect = cancel
    with ThreadPoolExecutor(max_workers=1) as pool:
        replying = pool.submit(reply)
        try:
            with pytest.raises(TimeoutError, match="resend"):
                orchestrator.stop()
            close.assert_not_called()
            sent.stop.assert_not_called()
        finally:
            release.set()
        replying.result(timeout=2.0)
    orchestrator.stop()
    close.assert_called_once_with()
    assert sent.call_nowait.call_count == 2


def test_unsubscribe_failure_does_not_skip_other_cleanup_or_cancellation(
    starting: tuple[Orchestrator, Mock, Mock],
) -> None:
    orchestrator, sent, close = starting
    sent.call.call_args.args[2]("lobby")
    failing = Mock(side_effect=[OSError("unsubscribe failed"), None])
    other = Mock()
    orchestrator._unsubscribes.extend([failing, other])
    with pytest.raises(OSError, match="unsubscribe failed"):
        orchestrator.stop()
    other.assert_called_once_with()
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))
    close.assert_not_called()
    orchestrator.stop()
    assert failing.call_count == 2
    other.assert_called_once_with()
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))
    close.assert_called_once_with()


@pytest.fixture
def stop_log(mocker: MockerFixture) -> Mock:
    return mocker.patch("dimos.orchestration.orchestrator.logger")


def test_stop_reports_a_start_still_out_at_the_deadline(
    starting: tuple[Orchestrator, Mock, Mock], stop_log: Mock
) -> None:
    orchestrator, sent, close = starting
    orchestrator.config.cancel_deadline_s = 0.0
    orchestrator.stop()
    stop_log.error.assert_called_once_with(
        "Orchestrator cannot confirm remote cancellation",
        pending_starts=["FakeBase.halt"],
        unconfirmed_sends=[],
    )
    close.assert_called_once_with()
    sent.call.call_args.args[2]("too late")
    sent.call_nowait.assert_called_once_with("FakeBase/halt", ((), {}))


def test_stop_reports_failure_to_resend_a_cancel_from_the_reply_thread(
    starting: tuple[Orchestrator, Mock, Mock], stop_log: Mock
) -> None:
    orchestrator, sent, close = starting
    cancelled = threading.Event()
    retried = threading.Event()

    def first_cancel(name: str, args: object) -> None:
        sent.call_nowait.side_effect = OSError("disconnected")
        cancelled.set()
        # A successful earlier send cannot clear the post-reply failure.
        assert retried.wait(2.0)

    def reply() -> None:
        assert cancelled.wait(2.0)
        sent.call.call_args.args[2]("lobby")
        retried.set()

    sent.call_nowait.side_effect = first_cancel
    with ThreadPoolExecutor(max_workers=1) as pool:
        replied = pool.submit(reply)
        orchestrator.stop()
        replied.result(timeout=2.0)
    stop_log.error.assert_called_once_with(
        "Orchestrator cannot confirm remote cancellation",
        pending_starts=[],
        unconfirmed_sends=["FakeBase.halt"],
    )
    assert sent.call_nowait.call_count == 2
    close.assert_called_once_with()


def test_stop_does_not_report_a_recovered_fault_cancel(
    starting: tuple[Orchestrator, Mock, Mock], stop_log: Mock
) -> None:
    orchestrator, sent, close = starting
    sent.call_nowait.side_effect = [OSError("temporary"), None, None]
    orchestrator._cancel_all()
    sent.call.call_args.args[2]("lobby")
    orchestrator.stop()
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == ["FakeBase/halt"] * 3
    stop_log.exception.assert_called_once_with(
        "Orchestrator could not send a cancel", rpc="FakeBase.halt"
    )
    stop_log.error.assert_not_called()
    close.assert_called_once_with()


def test_an_earlier_cancel_failing_late_does_not_undo_a_successful_resend(
    starting: tuple[Orchestrator, Mock, Mock], stop_log: Mock
) -> None:
    orchestrator, sent, _ = starting

    def first_cancel(name: str, args: object) -> None:
        sent.call_nowait.side_effect = None
        sent.call.call_args.args[2]("lobby")
        raise OSError("late failure")

    sent.call_nowait.side_effect = first_cancel
    orchestrator.stop()
    assert sent.call_nowait.call_count == 2
    stop_log.error.assert_not_called()


def test_stop_attempts_every_cancel_even_when_one_send_fails(
    bound: tuple[Orchestrator, Mock], mocker: MockerFixture, tmp_path: Path, stop_log: Mock
) -> None:
    orchestrator, sent = bound
    mocker.patch.object(Module, "stop")
    job = JOB.replace('name = "mark"', 'name = "mark"\ncancel = "FakeBase.mark"')
    orchestrator._checked = bind(load_and_check(_written(tmp_path, job)), _deployed())
    sent.call_nowait.side_effect = [
        OSError("offline"),
        OSError("temporary"),
        OSError("offline"),
        None,
    ]

    orchestrator._cancel_all()
    orchestrator.stop()
    assert [call.args[0] for call in sent.call_nowait.call_args_list] == [
        "FakeBase/halt",
        "FakeBase/mark",
    ] * 2
    stop_log.error.assert_called_once_with(
        "Orchestrator cannot confirm remote cancellation",
        pending_starts=[],
        unconfirmed_sends=["FakeBase.halt"],
    )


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

    def reply() -> object:
        sent.call.call_args_list[0].args[2]("lobby")
        return orchestrator._queue.popleft()

    steps: list[Callable[[], object]] = [
        lambda: StreamItem("FakeBase.status", {"status": 1, "reached": "lobby"}),
        reply,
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
