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

import asyncio
from collections.abc import AsyncIterator, Iterator
from concurrent.futures import CancelledError, Future, ThreadPoolExecutor
import logging
from queue import Queue
import threading
from typing import Any

import pytest

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.core.transport_factory import make_transport


@pytest.fixture
def module_log_records() -> Iterator[list[logging.LogRecord]]:
    records: list[logging.LogRecord] = []

    class _ListHandler(logging.Handler):
        def emit(self, record: logging.LogRecord) -> None:
            records.append(record)

    handler = _ListHandler(level=logging.DEBUG)
    target = logging.getLogger("dimos/core/module.py")
    target.addHandler(handler)
    try:
        yield records
    finally:
        target.removeHandler(handler)


class _Resource:
    """Tiny stand-in for an external resource a module might own."""

    def __init__(self) -> None:
        self.started = False
        self.stop_count = 0

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.stop_count += 1


class HappyMain(Module):
    """Records setup/teardown order and verifies main runs on _loop."""

    events: list[str]
    resource: _Resource

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.events = []
        self.resource = _Resource()

    async def main(self) -> AsyncIterator[None]:
        assert asyncio.get_running_loop() is self._loop
        self.resource.start()
        self.events.append("setup")
        yield
        self.events.append("teardown")
        self.resource.stop()


def test_main_setup_runs_before_start_returns():
    m = HappyMain()
    assert m.events == []
    m.start()
    try:
        assert m.events == ["setup"]
        assert m.resource.started is True
    finally:
        m.stop()


def test_main_teardown_runs_during_stop():
    m = HappyMain()
    m.start()
    m.stop()
    assert m.events == ["setup", "teardown"]
    assert m.resource.stop_count == 1


def test_main_teardown_runs_only_once():
    m = HappyMain()
    m.start()
    m.stop()
    # Calling stop() again should be a no-op for main (already torn down).
    m.stop()
    assert m.resource.stop_count == 1


def test_self_stop_settles_queued_spawn():
    module = Module()
    module._loop_thread_timeout = 0.1
    owner = module._loop_thread
    assert owner is not None
    released = threading.Event()

    async def cleanup():
        try:
            await asyncio.Event().wait()
        finally:
            released.set()

    async def submit_and_stop():
        future = module.spawn(cleanup())
        module.stop()
        return future

    try:
        future = module.spawn(submit_and_stop()).result(timeout=5)
        owner.join(timeout=5)
        assert not owner.is_alive()
        assert future.cancelled() and released.is_set()
    finally:
        module.stop()


def test_concurrent_stops_let_main_tear_down():
    # The coordinator stops a module twice: the fire-and-forget stop RPC and
    # the worker's undeploy/shutdown handler.
    in_teardown = threading.Event()
    release: Future[None] = Future()

    class GatedTeardownMain(Module):
        torn_down: bool = False

        async def main(self) -> AsyncIterator[None]:
            yield
            in_teardown.set()
            await asyncio.wrap_future(release)
            self.torn_down = True

    m = GatedTeardownMain()
    m.start()
    first = threading.Thread(target=m.stop, daemon=True)
    first.start()
    assert in_teardown.wait(timeout=5)
    # The teardown holds the loop lock, so the second stop queues behind it
    # instead of closing the module (and stopping its loop) underneath it.
    assert m._loop_lock.locked()

    second_stopping = threading.Event()
    second_saw_teardown = False

    def second_stop() -> None:
        nonlocal second_saw_teardown
        second_stopping.set()
        m.stop()
        second_saw_teardown = m.torn_down

    second = threading.Thread(target=second_stop, daemon=True)
    second.start()
    assert second_stopping.wait(timeout=5)
    release.set_result(None)
    first.join(timeout=5)
    second.join(timeout=5)
    assert not first.is_alive() and not second.is_alive()
    assert m.torn_down is True
    assert second_saw_teardown is True


@pytest.mark.parametrize("late_yield", [False, True])
def test_stop_interrupts_main_setup_and_waits_for_cleanup(late_yield: bool) -> None:
    starting = threading.Event()
    events: list[str] = []

    class Waiting(Module):
        async def main(self) -> AsyncIterator[None]:
            try:
                starting.set()
                try:
                    await asyncio.wait_for(asyncio.Event().wait(), timeout=10.0)
                except asyncio.CancelledError:
                    if not late_yield:
                        raise
                yield
                events.append("teardown")
            finally:
                await asyncio.sleep(0)
                events.append("closed")

    module = Waiting()
    with ThreadPoolExecutor(max_workers=1) as pool:
        started = pool.submit(module.start)
        try:
            assert starting.wait(timeout=5.0)
        finally:
            module.stop()
        with pytest.raises(CancelledError):
            started.result(timeout=5.0)
        assert events == (["teardown", "closed"] if late_yield else ["closed"])


class NoYieldMain(Module):
    async def main(self) -> AsyncIterator[None]:
        # Lexically contains yield (so isasyncgenfunction is True), but runtime
        # never reaches it -> StopAsyncIteration on first __anext__.
        if False:
            yield


def test_main_with_zero_runtime_yields_raises():
    m = NoYieldMain()
    with pytest.raises(RuntimeError, match="exactly one `yield`.*found none"):
        m.start()
    # Even though start failed, stop should still be safe to call.
    m.stop()


class NotAGeneratorMain(Module):
    async def main(self) -> None:
        return None


def test_main_that_is_not_an_async_generator_raises():
    m = NotAGeneratorMain()
    with pytest.raises(TypeError, match="must be an `async def` with exactly one"):
        m.start()
    m.stop()


class TwoYieldsMain(Module):
    teardown_count: int

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.teardown_count = 0

    async def main(self) -> AsyncIterator[None]:
        yield
        yield
        self.teardown_count += 1


def test_main_with_two_yields_logs_and_continues_stop(module_log_records):
    m = TwoYieldsMain()
    m.start()
    m.stop()  # Must not raise.
    assert any("yielded more than once" in rec.getMessage() for rec in module_log_records)
    # The second-section code after the second yield should NOT have run
    # because we close the generator instead of running it through.
    assert m.teardown_count == 0


class TeardownErrorMain(Module):
    teardown_attempted: bool

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.teardown_attempted = False

    async def main(self) -> AsyncIterator[None]:
        yield
        self.teardown_attempted = True
        raise RuntimeError("teardown failure")


def test_main_teardown_error_is_logged_not_raised(module_log_records):
    m = TeardownErrorMain()
    m.start()
    m.stop()  # Must not raise.
    assert m.teardown_attempted is True
    assert any(
        "teardown" in rec.getMessage() and rec.levelno == logging.ERROR
        for rec in module_log_records
    )


class SetupErrorMain(Module):
    teardown_ran: bool

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.teardown_ran = False

    async def main(self) -> AsyncIterator[None]:
        raise RuntimeError("setup failure")
        yield  # pragma: no cover  (unreachable, but makes this an async gen)
        self.teardown_ran = True  # pragma: no cover


def test_main_setup_error_propagates_from_start():
    m = SetupErrorMain()
    with pytest.raises(RuntimeError, match="setup failure"):
        m.start()
    # A failed generator must not run the code after the yield.
    m.stop()
    assert m.teardown_ran is False


class MainAndHandlerModule(Module):
    a: In[int]
    out: Out[int]

    multiplier: int = 0
    setup_ran: bool = False
    teardown_ran: bool = False

    async def main(self) -> AsyncIterator[None]:
        self.multiplier = 7
        self.setup_ran = True
        yield
        self.teardown_ran = True
        self.multiplier = 0

    async def handle_a(self, value: int) -> None:
        self.out.publish(value * self.multiplier)


@pytest.fixture
def start_main_handler_module(each_transport):
    blueprint = MainAndHandlerModule.blueprint()
    coordinator = ModuleCoordinator.build(blueprint)
    yield
    coordinator.stop()


@pytest.fixture
def a_transport(each_transport):
    a_tr = make_transport("/a")
    a_tr.start()
    yield a_tr
    a_tr.stop()


@pytest.fixture
def out_transport(each_transport):
    out_tr = make_transport("/out")
    out_tr.start()
    yield out_tr
    out_tr.stop()


def test_main_and_handle_together(start_main_handler_module, a_transport, out_transport):
    queue: Queue[int] = Queue()
    out_transport.subscribe(queue.put)
    a_transport.publish(6)
    result = queue.get(timeout=4)
    assert result == 42  # 6 * 7
