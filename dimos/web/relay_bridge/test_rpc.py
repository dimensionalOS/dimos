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

"""The bridge's handling of page calls (rpc.py): access, lookup, one answer per call."""

import asyncio
from collections.abc import AsyncIterator, Callable
from concurrent.futures import ThreadPoolExecutor
import threading
from typing import Any

import pytest

from dimos.core.coordination.module_coordinator import ModuleDescriptor
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.protocol.rpc.spec import WEB_CALL, Args, RPCClient, WebRpcCall
from dimos.utils.asyncio_timeout import timeout
from dimos.web.relay_bridge import rpc, rpc_codec
from dimos.web.relay_bridge.protocol import (
    LIFECYCLE_METHODS,
    MAX_RPC_BODY_BYTES,
    DataFrame,
    FrameHeader,
)
from dimos.web.relay_bridge.rpc import RpcHandler

NAMESPACE = "runs/1/modules/"
Answer = tuple[dict[str, Any], bytes]


class Arm:
    def move(self, x: float, speed: float = 1.0) -> float:
        return x * speed

    def home(self) -> None: ...

    def stop(self) -> None: ...

    def boom(self) -> None: ...

    def handle(self) -> None: ...

    def blob(self) -> None: ...


def descriptor(name: str, namespace: str = NAMESPACE) -> ModuleDescriptor:
    return ModuleDescriptor(
        class_name="Arm",
        qualified_path=f"{Arm.__module__}.Arm",
        rpc_names=["move", "home", "stop", "boom", "handle", "blob"],
        rpc_name=namespace + name,
        instance_name=name,
    )


class FakeRpc(RPCClient):
    """The bus as the bridge sees it: a Coordinator and the modules it lists."""

    def __init__(self) -> None:
        self.rpc_timeouts = {}
        self.default_rpc_timeout = 1.0
        self.modules: list[ModuleDescriptor] | None = [descriptor("Arm")]
        self.results: dict[str, Any] = {"move": 6.0, "home": None, "stop": None}
        self.listings = 0
        self.module = Arm()
        self.calls: list[str] = []
        self.cancelled = 0
        # Callbacks of the calls no result is configured for: the test answers them.
        self.held: list[Callable[[Any], None]] = []

    def call(self, name: str, arguments: Args, cb: Callable[[Any], None] | None) -> Any:
        assert cb is not None
        if name == f"{NAMESPACE}list_modules":
            self.listings += 1
            if self.modules is not None:
                cb(self.modules)
            return lambda: None
        module, address = name.rsplit("/", 1)
        assert address == WEB_CALL
        method, request = arguments[0]
        assert isinstance(request, WebRpcCall)
        result = rpc_codec.invoke_web_rpc(getattr(self.module, method), request)
        if isinstance(result, rpc_codec.RefusedCall):
            cb(result)
            return self._cancel
        self.calls.append(f"{module}/{method}")
        if method in self.results:
            cb(self.results[method])
        else:
            self.held.append(cb)
        return self._cancel

    def call_nowait(self, name: str, arguments: Args) -> None:
        raise AssertionError("the bridge always waits for a result")

    def _cancel(self) -> None:
        self.cancelled += 1


@pytest.fixture
async def bus() -> AsyncIterator[FakeRpc]:
    yield FakeRpc()
    # The handler works on the loop's executor, whose idle threads would
    # otherwise outlive the test.
    await asyncio.get_running_loop().shutdown_default_executor()


def handler(bus: FakeRpc, *, methods: tuple[str, ...] = (), allow_all: bool = False) -> RpcHandler:
    return RpcHandler(
        bus,
        asyncio.get_running_loop(),
        namespace=NAMESPACE.rstrip("/"),
        methods=frozenset(methods),
        allow_all=allow_all,
    )


def ask(
    handler: RpcHandler,
    method: Any,
    arguments: Any = None,
    call_id: str = "7/c-1",
    payload: bytes | None = None,
) -> asyncio.Queue[Answer]:
    """Send one call frame. Every answer to it lands in the returned queue."""
    answers: asyncio.Queue[Answer] = asyncio.Queue()
    header = FrameHeader(
        ch="@rpc", seq=1, ts=0.0, delivery="reliable", meta={"id": call_id, "method": method}
    )
    frame = DataFrame(header, rpc_codec.dumps(arguments) if payload is None else payload)
    handler.on_frame(frame, lambda meta, payload: answers.put_nowait((meta, payload)))
    return answers


async def answer(answers: asyncio.Queue[Answer]) -> Answer:
    return await asyncio.wait_for(answers.get(), 5.0)


async def until(condition: Callable[[], bool]) -> None:
    """Wait for something the executor thread does."""
    async with timeout(5.0):
        while not condition():
            await asyncio.sleep(0.01)


async def refusal(answers: asyncio.Queue[Answer]) -> tuple[str, str]:
    meta, payload = await answer(answers)
    assert payload == b""
    return meta["outcome"], meta["code"]


async def test_a_declared_method_is_called_and_answered_once(bus: FakeRpc) -> None:
    calls = handler(bus, methods=("Arm.move",))
    answers = ask(calls, "Arm.move", {"x": 2, "speed": 3})
    meta, payload = await answer(answers)
    assert meta == {"id": "7/c-1"}
    assert rpc_codec.loads(payload) == 6.0
    assert bus.calls == ["runs/1/modules/Arm/move"]
    # The answer came before the call returned its cancel function: it is dropped.
    await until(lambda: bus.cancelled == 1)
    assert answers.qsize() == 0


async def test_the_robot_refuses_what_it_did_not_declare(bus: FakeRpc) -> None:
    calls = handler(bus, methods=("Arm.move",))
    for method in ("Arm.home", "Other.move", "Arm.move ", 7, None):
        assert await refusal(ask(calls, method)) == ("rejected", "not_allowed")
    assert bus.calls == []
    assert bus.listings == 0


async def test_local_access_calls_any_rpc_of_any_module(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    meta, payload = await answer(ask(calls, "Arm.home"))
    assert (meta, rpc_codec.loads(payload)) == ({"id": "7/c-1"}, None)
    assert bus.calls == ["runs/1/modules/Arm/home"]


async def test_no_access_covers_the_lifecycle_methods(bus: FakeRpc) -> None:
    names = [f"Arm.{name}" for name in LIFECYCLE_METHODS]
    for calls in (handler(bus, allow_all=True), handler(bus, methods=tuple(names))):
        for name in names:
            assert await refusal(ask(calls, name)) == ("rejected", "not_allowed")
    assert bus.calls == []


async def test_unknown_names_and_other_runs_are_refused(bus: FakeRpc) -> None:
    assert bus.modules is not None
    bus.modules.append(descriptor("Foreign", namespace="runs/2/modules/"))
    calls = handler(bus, allow_all=True)
    assert await refusal(ask(calls, "Nope.move")) == ("rejected", "unknown_module")
    assert await refusal(ask(calls, "Foreign.move")) == ("rejected", "unknown_module")
    assert await refusal(ask(calls, "Arm.fly")) == ("rejected", "unknown_method")
    assert await refusal(ask(calls, "Arm.__init__")) == ("rejected", "unknown_method")
    assert await refusal(ask(calls, "move")) == ("rejected", "unknown_module")
    assert bus.calls == []


async def test_the_bridge_lists_the_modules_of_its_run(bus: FakeRpc) -> None:
    assert bus.modules is not None
    bus.modules.append(descriptor("Foreign", namespace="runs/2/modules/"))
    calls = handler(bus, allow_all=True)
    rpcs = ["blob", "boom", "handle", "home", "move"]  # not stop: no page may call it
    meta, payload = await answer(ask(calls, "Coordinator.list_modules"))
    assert (meta, rpc_codec.loads(payload)) == ({"id": "7/c-1"}, {"Arm": rpcs})
    # A module that started since is in the next listing, with no wait.
    bus.modules.append(descriptor("Late"))
    _, payload = await answer(ask(calls, "Coordinator.list_modules"))
    assert rpc_codec.loads(payload) == {"Arm": rpcs, "Late": rpcs}
    # The bridge answered both itself. Nothing else of the Coordinator is callable.
    assert bus.calls == []
    assert await refusal(ask(calls, "Coordinator.shutdown")) == ("rejected", "unknown_module")


async def test_the_listing_is_declared_like_a_method(bus: FakeRpc) -> None:
    refused = ask(handler(bus, methods=("Arm.move",)), "Coordinator.list_modules")
    assert await refusal(refused) == ("rejected", "not_allowed")
    assert bus.listings == 0
    declared = handler(bus, methods=("Coordinator.list_modules",))
    _, payload = await answer(ask(declared, "Coordinator.list_modules"))
    assert list(rpc_codec.loads(payload)) == ["Arm"]


async def test_a_module_started_later_is_found(bus: FakeRpc) -> None:
    calls = handler(bus, methods=("Late.move",))
    assert await refusal(ask(calls, "Late.move", {"x": 1})) == ("rejected", "unknown_module")
    assert bus.modules is not None
    bus.modules.append(descriptor("Late"))
    meta, _ = await answer(ask(calls, "Late.move", {"x": 1}))
    assert meta == {"id": "7/c-1"}
    assert bus.calls == ["runs/1/modules/Late/move"]
    # A known name is answered from the listing: no third request.
    await answer(ask(calls, "Late.move", {"x": 1}))
    assert bus.listings == 2


async def test_a_bad_argument_is_refused_before_the_method_runs(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    meta, _ = await answer(ask(calls, "Arm.move", {"x": "far"}))
    assert meta == {
        "id": "7/c-1",
        "outcome": "rejected",
        "code": "bad_argument",
        "message": "x: expected a number, got a string",
    }
    not_cbor = ask(calls, "Arm.move", call_id="7/c-2", payload=b"\xff")
    assert await refusal(not_cbor) == ("rejected", "bad_argument")
    assert bus.calls == []


async def test_a_raising_method_fails_with_its_exception(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    bus.results["boom"] = ValueError("too far", 3)
    meta, _ = await answer(ask(calls, "Arm.boom"))
    assert (meta["outcome"], meta["code"], meta["message"]) == (
        "failed",
        "exception",
        "ValueError: too far, 3",
    )
    bus.results["boom"] = RemoteError("ArmFault", "arm.errors", ("joint 2",), "Traceback ...")
    meta, _ = await answer(ask(calls, "Arm.boom"))
    assert meta["message"] == "arm.errors.ArmFault: joint 2"


async def test_a_result_that_cannot_be_sent_fails(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    bus.results["handle"] = object()
    assert await refusal(ask(calls, "Arm.handle")) == ("failed", "result_unsupported")
    bus.results["blob"] = bytes(MAX_RPC_BODY_BYTES)
    assert await refusal(ask(calls, "Arm.blob")) == ("failed", "result_too_large")
    bus.results["blob"] = bytes(MAX_RPC_BODY_BYTES - 16)
    _, payload = await answer(ask(calls, "Arm.blob"))
    assert len(rpc_codec.loads(payload)) == MAX_RPC_BODY_BYTES - 16


async def test_a_native_process_that_went_away_leaves_the_outcome_unknown(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    bus.results["handle"] = rpc_codec.UnansweredCall()
    assert await refusal(ask(calls, "Arm.handle")) == ("unknown", "no_answer")


async def test_no_answer_in_time_is_unknown_and_final(
    bus: FakeRpc, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls = handler(bus, allow_all=True)
    answers = ask(calls, "Arm.blob")
    await until(lambda: len(bus.held) == 1)
    # Only now does the time run out, however long the call took to get here.
    loop = asyncio.get_running_loop()
    now = loop.time
    monkeypatch.setattr(loop, "time", lambda: now() + rpc.RPC_TIMEOUT_S)
    assert await refusal(answers) == ("unknown", "timeout")
    await until(lambda: bus.cancelled == 1)
    # The module answers after all: the page already has its one answer.
    bus.held[0](b"late")
    await asyncio.sleep(0.05)
    assert answers.qsize() == 0


async def test_an_expired_call_never_leaves_the_executor_queue(
    bus: FakeRpc, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rpc, "RPC_TIMEOUT_S", 0.05)
    loop = asyncio.get_running_loop()
    gate = threading.Event()
    with ThreadPoolExecutor(max_workers=1) as executor:
        loop.set_default_executor(executor)
        blocker = loop.run_in_executor(None, gate.wait)
        try:
            assert await refusal(ask(handler(bus, allow_all=True), "Arm.move", [2])) == (
                "unknown",
                "timeout",
            )
        finally:
            gate.set()
        await blocker
        await loop.run_in_executor(None, lambda: None)  # drain the original call
    assert bus.calls == []


async def test_a_busy_bridge_and_a_repeated_id_are_refused(
    bus: FakeRpc, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rpc, "MAX_CALLS", 2)
    calls = handler(bus, allow_all=True)
    first = ask(calls, "Arm.blob", call_id="7/c-1")
    second = ask(calls, "Arm.blob", call_id="7/c-2")
    assert await refusal(ask(calls, "Arm.blob", call_id="7/c-1")) == (
        "rejected",
        "duplicate_request",
    )
    assert await refusal(ask(calls, "Arm.blob", call_id="7/c-3")) == ("rejected", "busy")
    await until(lambda: len(bus.held) == 2)
    for held in bus.held:
        held(b"ok")
    for answers in (first, second):
        _, payload = await answer(answers)
        assert rpc_codec.loads(payload) == b"ok"
    # Room again.
    assert await refusal(ask(calls, "Arm.fly", call_id="7/c-3")) == ("rejected", "unknown_method")


async def test_a_settled_call_leaves_nothing_behind(
    bus: FakeRpc, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Room for one call in flight: a record that outlived its call would
    # refuse the next one as busy.
    monkeypatch.setattr(rpc, "MAX_CALLS", 1)
    calls = handler(bus, allow_all=True)
    for i in range(500):
        meta, payload = await answer(ask(calls, "Arm.move", {"x": i}, call_id=f"7/c-{i}"))
        assert (meta, rpc_codec.loads(payload)) == ({"id": f"7/c-{i}"}, 6.0)


async def test_without_a_coordinator_a_call_is_refused(
    bus: FakeRpc, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rpc, "_LISTING_TIMEOUT_S", 0.05)
    bus.modules = None
    calls = handler(bus, allow_all=True)
    for method in ("Arm.move", "Coordinator.list_modules"):
        assert await refusal(ask(calls, method)) == ("rejected", "unavailable")


async def test_a_frame_without_an_id_is_dropped_and_close_ends_the_rest(bus: FakeRpc) -> None:
    calls = handler(bus, allow_all=True)
    assert ask(calls, "Arm.move", call_id="").qsize() == 0
    answers = ask(calls, "Arm.blob")
    await until(lambda: len(bus.held) == 1)
    calls.close()
    bus.held[0](b"late")
    await until(lambda: bus.cancelled == 1)
    assert answers.qsize() == 0
