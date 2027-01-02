#!/usr/bin/env python3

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

import asyncio
from collections.abc import AsyncGenerator, Callable, Generator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import gc
import os
import sys
import threading
import time
from typing import Any
from unittest.mock import DEFAULT, Mock, patch
import weakref

import pytest

from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.pubsub.impl.lcmpubsub import LCM, Topic
from dimos.protocol.pubsub.impl.memory import Memory
from dimos.protocol.pubsub.impl.zenohpubsub import CborZenoh, Zenoh
from dimos.protocol.pubsub.spec import _SubscriptionQueue
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.utils.testing.collector import CallbackCollector


@contextmanager
def memory_context() -> Generator[Memory, None, None]:
    """Context manager for Memory PubSub implementation."""
    memory = Memory()
    try:
        yield memory
    finally:
        # Cleanup logic can be added here if needed
        pass


# Use Any for context manager type to accommodate every backend
testdata: list[tuple[Callable[[], Any], Any, list[Any]]] = [
    (memory_context, "topic", ["value1", "value2", "value3"]),
]

try:
    from geometry_msgs.msg import Vector3 as ROSVector3
    from rclpy.qos import (
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
    )

    from dimos.protocol.pubsub.impl.rospubsub import RawROS, RawROSTopic

    # Use RELIABLE QoS with larger depth for testing
    _test_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_ALL,
        durability=QoSDurabilityPolicy.VOLATILE,
        depth=5000,
    )

    @contextmanager
    def ros_context() -> Generator[RawROS, None, None]:
        ros_pubsub = RawROS(qos=_test_qos)
        ros_pubsub.start()
        time.sleep(0.1)
        try:
            yield ros_pubsub
        finally:
            ros_pubsub.stop()

    testdata.append(
        (
            ros_context,
            RawROSTopic(topic="/test_ros_topic", ros_type=ROSVector3, qos=_test_qos),
            [
                ROSVector3(x=1.0, y=2.0, z=3.0),
                ROSVector3(x=4.0, y=5.0, z=6.0),
                ROSVector3(x=7.0, y=8.0, z=9.0),
            ],
        )
    )

except ImportError:
    # ROS 2 not available
    print("ROS 2 not available")


@contextmanager
def lcm_context() -> Generator[LCM, None, None]:
    lcm_pubsub = LCM()
    lcm_pubsub.start()
    yield lcm_pubsub
    lcm_pubsub.stop()


testdata.append(
    (
        lcm_context,
        Topic(topic="/test_topic", lcm_type=Vector3),
        [Vector3(1, 2, 3), Vector3(4, 5, 6), Vector3(7, 8, 9)],  # Using Vector3 as mock data,
    )
)


from dimos.protocol.pubsub.impl.webrtc.test_transport import MockProvider
from dimos.protocol.pubsub.impl.webrtc.webrtcpubsub import WebRTCPubSub


@contextmanager
def webrtc_context() -> Generator[WebRTCPubSub, None, None]:
    provider = MockProvider()
    pubsub = WebRTCPubSub(provider=provider)
    pubsub.start()
    yield pubsub
    pubsub.stop()


testdata.append(
    (
        webrtc_context,
        "test_topic",
        [b"webrtc_value1", b"webrtc_value2", b"webrtc_value3"],
    )
)


@contextmanager
def zenoh_lcm_context() -> Generator[Zenoh, None, None]:
    pool = ZenohSessionPool()
    zenoh_pubsub = Zenoh(session_pool=pool)
    zenoh_pubsub.start()
    try:
        yield zenoh_pubsub
    finally:
        zenoh_pubsub.stop()
        pool.close_all()


testdata.append(
    (
        zenoh_lcm_context,
        Topic(topic="dimos/test/spec", lcm_type=Vector3),
        [Vector3(1, 2, 3), Vector3(4, 5, 6), Vector3(7, 8, 9)],
    )
)


@contextmanager
def zenoh_cbor_context() -> Generator[CborZenoh, None, None]:
    pool = ZenohSessionPool()
    zenoh_pubsub = CborZenoh(session_pool=pool)
    zenoh_pubsub.start()
    try:
        yield zenoh_pubsub
    finally:
        zenoh_pubsub.stop()
        pool.close_all()


testdata.append(
    (
        zenoh_cbor_context,
        Topic("dimos/test/spec/cbor"),
        [{"key": "value1"}, {"key": "value2"}, {"key": "value3"}],
    )
)


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_store(pubsub_context: Callable[[], Any], topic: Any, values: list[Any]) -> None:
    with pubsub_context() as x:
        collector = CallbackCollector(1)

        x.subscribe(topic, collector)
        x.publish(topic, values[0])
        collector.wait()

        assert len(collector.results) == 1
        assert collector.results[0][0] == values[0]


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_multiple_subscribers(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """Test that multiple subscribers receive the same message."""
    with pubsub_context() as x:
        collector_1 = CallbackCollector(1)
        collector_2 = CallbackCollector(1)

        x.subscribe(topic, collector_1)
        x.subscribe(topic, collector_2)

        x.publish(topic, values[0])

        collector_1.wait()
        collector_2.wait()

        assert len(collector_1.results) == 1
        assert collector_1.results[0][0] == values[0]
        assert len(collector_2.results) == 1
        assert collector_2.results[0][0] == values[0]


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_unsubscribe(pubsub_context: Callable[[], Any], topic: Any, values: list[Any]) -> None:
    """Test that unsubscribed callbacks don't receive messages."""
    with pubsub_context() as x:
        # Create a list to capture received messages
        received_messages: list[Any] = []

        # Define callback function
        def callback(message: Any, topic: Any) -> None:
            received_messages.append(message)

        # Subscribe and get unsubscribe function
        unsubscribe = x.subscribe(topic, callback)

        # Unsubscribe using the returned function
        unsubscribe()

        # Publish the first value
        x.publish(topic, values[0])

        # Give time to process the message if needed
        time.sleep(0.1)

        # Verify the callback was not called after unsubscribing
        assert len(received_messages) == 0


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_unsubscribe_nonblocking_during_dispatch(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """unsubscribe() must not wait for an in-flight callback.

    Unsubscribing threads may be ones the system needs for progress (an
    asyncio event loop tearing down a module); a dispatch thread stuck in a
    slow callback must not be able to wedge them.
    """
    with pubsub_context() as x:
        in_callback = threading.Event()
        release = threading.Event()

        def slow_callback(message: Any, topic: Any) -> None:
            in_callback.set()
            release.wait(timeout=10.0)

        unsubscribe = x.subscribe(topic, slow_callback)

        # Publish from a helper thread: in-process backends dispatch
        # synchronously on the publishing thread.
        publisher = threading.Thread(target=x.publish, args=(topic, values[0]), daemon=True)
        publisher.start()
        assert in_callback.wait(timeout=5.0), "callback was never dispatched"

        unsubscribed = threading.Event()

        def do_unsubscribe() -> None:
            unsubscribe()
            unsubscribed.set()

        unsubscriber = threading.Thread(target=do_unsubscribe, daemon=True)
        unsubscriber.start()
        try:
            assert unsubscribed.wait(timeout=2.0), (
                "unsubscribe blocked behind an in-flight callback"
            )
        finally:
            release.set()
            unsubscriber.join(timeout=5.0)
            publisher.join(timeout=5.0)


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_unsubscribe_from_callback(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """A callback may tear down its own subscription (one-shot receivers)
    without deadlocking, and delivery stops once it has."""
    with pubsub_context() as x:
        received: list[Any] = []
        done = threading.Event()
        unsubscribe: Callable[[], None] | None = None

        def one_shot(message: Any, topic: Any) -> None:
            received.append(message)
            assert unsubscribe is not None
            unsubscribe()
            done.set()

        unsubscribe = x.subscribe(topic, one_shot)
        x.publish(topic, values[0])
        assert done.wait(timeout=5.0), "self-unsubscribing callback deadlocked"

        x.publish(topic, values[0])
        time.sleep(0.1)
        assert len(received) == 1


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_multiple_messages(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """Test that subscribers receive multiple messages in order."""
    with pubsub_context() as x:
        messages_to_send = values[1:] if len(values) > 1 else values
        collector = CallbackCollector(len(messages_to_send))

        x.subscribe(topic, collector)

        for msg in messages_to_send:
            x.publish(topic, msg)

        collector.wait()

        received_messages = [r[0] for r in collector.results]
        assert len(received_messages) == len(messages_to_send)
        assert received_messages == messages_to_send


def test_memory_unsubscribe_matches_identity_and_equality() -> None:
    bus = Memory()
    seen: list[int] = []

    class Receiver:
        def __eq__(self, other: object) -> bool:
            if isinstance(other, Receiver):
                # Like comparing dataclasses containing NumPy arrays.
                raise ValueError("ambiguous truth value")
            return NotImplemented

        def __call__(self, message: int, topic: str) -> None:
            seen.append(message)

        def handle(self, message: int, topic: str) -> None:
            seen.append(message)

    owner = Receiver()
    listener = weakref.proxy(owner)
    bus.subscribe("topic", listener)
    bus.publish("topic", 1)
    assert seen == [1]

    # Removing the identical expired proxy must not dereference it via ==.
    del owner
    bus.unsubscribe("topic", listener)

    # Bound methods create new objects per lookup and still match by equality.
    receiver = Receiver()
    bus.subscribe("topic", receiver.handle)
    bus.publish("topic", 2)
    bus.unsubscribe("topic", receiver.handle)
    bus.publish("topic", 3)
    assert seen == [1, 2]

    # Retrying removal from a callback must leave the replacement reachable.
    retired = Receiver()
    remove = bus.subscribe("topic", retired)
    remove()
    bus.subscribe("topic", lambda _, topic: bus.unsubscribe(topic, retired))
    bus.subscribe("topic", receiver)
    bus.publish("topic", 4)
    assert seen == [1, 2, 4]


def test_memory_reentrant_unsubscribe_removes_two_equal_handlers() -> None:
    bus = Memory()
    seen: list[int] = []

    class Handler:
        def __call__(self, message: int, topic: str) -> None:
            seen.append(message)

        def __eq__(self, other: object) -> bool:
            # The first match disappears before unsubscribe can claim it.
            if self is first:
                remove_first()
            return isinstance(other, Handler)

    first = Handler()
    first_reference = weakref.ref(first)
    remove_first = bus.subscribe("frames", first)
    bus.subscribe("frames", Handler())
    bus.publish("frames", 1)
    bus.unsubscribe("frames", Handler())
    bus.publish("frames", 2)
    assert seen == [1, 1]
    del first
    assert first_reference() is None  # Holding remove_first must not keep the handler alive.


@pytest.mark.parametrize("operation", ["publish", "overflow", "compare"])
def test_memory_finalizes_listener_before_next_lookup(operation: str) -> None:
    bus = Memory()
    visited: list[str] = []

    class Listener:
        def __init__(self, name: str) -> None:
            self.name = name

        def __call__(self, message: int, topic: str) -> None:
            visited.append(self.name)
            stop()
            if operation == "overflow":
                raise asyncio.QueueFull

        def __eq__(self, other: object) -> bool:
            visited.append(self.name)
            stop()
            return False

    first = Listener("first")
    stop = bus.subscribe("frames", first)
    cancel = bus.subscribe("frames", Listener("second"))
    weakref.finalize(first, cancel)
    del first

    if operation == "compare":
        bus.unsubscribe("frames", Listener("absent"))
    elif operation == "overflow":
        with pytest.raises(asyncio.QueueFull):
            bus.publish("frames", 1)
    else:
        bus.publish("frames", 1)
    assert visited == ["first"]


def test_memory_gc_unsubscribe_does_not_wait_for_registration() -> None:
    bus = Memory()
    retired = Mock()
    stop = bus.subscribe("frames", retired)
    # Model a busy registration lock without ever taking a real lock in cleanup.
    with patch.object(bus, "_lock") as lock:
        lock.acquire.return_value = False
        reader = Mock()
        reader.cycle = reader
        weakref.finalize(reader, stop)
        del reader
        gc.collect()
        lock.__enter__.assert_not_called()
        for attempt in lock.acquire.call_args_list:
            assert attempt.kwargs.get("blocking") is False

    bus.publish("frames", 1)
    retired.assert_not_called()


async def test_aiter_gc_defers_unsubscribe_to_owner_loop() -> None:
    bus = Memory()
    owner = asyncio.get_running_loop()
    unsubscribed: asyncio.Future[asyncio.AbstractEventLoop] = owner.create_future()

    def observe_unsubscribe() -> None:
        unsubscribed.set_result(asyncio.get_running_loop())

    def subscribe(topic: str, callback: Callable[[int, str], None]) -> Callable[[], None]:
        callback(1, topic)
        return observe_unsubscribe

    with patch.object(bus, "subscribe", subscribe):
        messages = bus.aiter("frames")
        assert await anext(messages) == 1

    # Collect the suspended iterator while the loop cannot run its finalizer yet.
    cycle: list[Any] = [messages]
    cycle.append(cycle)
    del messages, cycle
    gc.collect()
    assert not unsubscribed.done()
    assert await asyncio.wait_for(unsubscribed, timeout=2) is owner


async def test_aiter_shutdown_closes_subscription_once() -> None:
    bus = Memory()
    unsubscribe = Mock()

    def subscribe(topic: str, callback: Callable[[int, str], None]) -> Callable[[], None]:
        callback(1, topic)  # Stay on this task while recording the generators it opens.
        return unsubscribe

    messages = bus.aiter("frames")
    opened: list[AsyncGenerator[Any, None]] = []
    hooks = sys.get_asyncgen_hooks()
    with patch.object(bus, "subscribe", subscribe):
        try:
            sys.set_asyncgen_hooks(firstiter=opened.append)
            assert await anext(messages) == 1
        finally:
            sys.set_asyncgen_hooks(*hooks)

    # Loop shutdown may close an inner generator before its suspended caller.
    for generator in reversed(opened):
        await generator.aclose()
    unsubscribe.assert_called_once_with()


async def test_async_subscribers_enqueue_on_the_event_loop(monkeypatch: pytest.MonkeyPatch) -> None:
    owner = threading.get_ident()
    writers: list[int] = []
    put = asyncio.Queue.put_nowait

    def record_put(queue: asyncio.Queue[Any], value: Any) -> None:
        writers.append(threading.get_ident())
        put(queue, value)

    monkeypatch.setattr(asyncio.Queue, "put_nowait", record_put)
    bus = Memory()
    messages = bus.aiter("frames", max_pending=1)
    reading = asyncio.Event()

    async def read() -> Any:
        reading.set()
        return await anext(messages)

    async with bus.queue("frames") as queue:
        first = asyncio.create_task(read())
        await asyncio.wait_for(reading.wait(), timeout=2)
        await asyncio.to_thread(bus.publish, "frames", "sample")
        assert await asyncio.wait_for(first, timeout=2) == "sample"
        assert queue.get_nowait() == "sample"
        assert writers == [owner, owner]

        reading.clear()
        waiting = asyncio.create_task(read())
        await asyncio.wait_for(reading.wait(), timeout=2)
        waiting.cancel()
        with pytest.raises(asyncio.CancelledError):
            await waiting
        # A leaked iterator subscription would fill and reject the second publish.
        bus.publish("frames", "next")
        bus.publish("frames", "last")
        assert [queue.get_nowait(), queue.get_nowait()] == ["next", "last"]
        assert writers == [owner] * 4


@pytest.fixture
def queue_loop(monkeypatch: pytest.MonkeyPatch) -> Mock:
    loop = Mock()
    loop.is_closed.return_value = False
    loop.create_future.side_effect = lambda: asyncio.Future[None](loop=loop)
    monkeypatch.setattr(asyncio, "get_running_loop", lambda: loop)
    return loop


def test_queue_rejected_wake_releases_capacity(queue_loop: Mock) -> None:
    queue = _SubscriptionQueue[int](maxsize=2)
    queue_loop.call_soon_threadsafe.side_effect = [RuntimeError("rejected"), None]
    with (
        patch.object(asyncio, "get_running_loop", side_effect=RuntimeError),
        pytest.raises(RuntimeError, match="rejected"),
    ):
        queue.receive(1)
    with patch.object(asyncio, "get_running_loop"):  # Another loop on this thread.
        queue.receive(2)
        assert queue.empty()
    assert queue_loop.call_soon_threadsafe.call_count == 2
    queue.put_nowait(3)
    assert [queue.get_nowait(), queue.get_nowait()] == [2, 3]


def test_queue_reentrant_admission_respects_last_slot(queue_loop: Mock) -> None:
    queue = _SubscriptionQueue[int](maxsize=2)
    accepted: list[int] = []

    def capacity(target: _SubscriptionQueue[int]) -> int:
        # Model a finalizer on each outer lookup. Never wait for a suspended publisher.
        if not target._lock.acquire(blocking=False):
            raise AssertionError("recursive publish would block")
        target._lock.release()
        with patch.object(_SubscriptionQueue, "maxsize", 2):
            target.receive(1)
            accepted.append(1)
        return 2

    with (
        patch.object(asyncio, "get_running_loop", side_effect=RuntimeError),
        patch.object(_SubscriptionQueue, "maxsize", property(capacity)),
    ):
        try:
            queue.receive(2)
            accepted.append(2)
        except asyncio.QueueFull:
            pass
    assert len(accepted) == 2
    assert queue.empty()
    queue._drain(scheduled=True)
    assert [queue.get_nowait(), queue.get_nowait()] == accepted
    queue.put_nowait(3)
    queue.put_nowait(4)
    reads = 0

    def free_slot_on_recheck(target: _SubscriptionQueue[int]) -> int:
        nonlocal reads
        reads += 1
        if reads == 2:
            assert target.get_nowait() == 3
        return 2

    # The only wakeup happens between the failed admission and the wait.
    with (
        patch.object(_SubscriptionQueue, "maxsize", property(free_slot_on_recheck)),
        pytest.raises(StopIteration),
    ):
        queue.put(5).send(None)
    assert [queue.get_nowait(), queue.get_nowait()] == [4, 5]

    def free_during_registration() -> asyncio.Future[None]:
        assert queue.get_nowait() == 6
        return asyncio.Future[None](loop=queue_loop)

    queue.put_nowait(6)
    queue.put_nowait(7)
    queue_loop.create_future.side_effect = free_during_registration
    with pytest.raises(StopIteration):
        queue.put(8).send(None)
    assert [queue.get_nowait(), queue.get_nowait()] == [7, 8]


@pytest.mark.parametrize("position", [1, 2])
def test_queue_finishes_detached_batch_before_recursive_publish(
    position: int, queue_loop: Mock
) -> None:
    bus = Memory()
    queue = _SubscriptionQueue[int](maxsize=3)
    bus.subscribe("frames", queue.receive)
    with patch.object(asyncio, "get_running_loop", side_effect=RuntimeError):
        bus.publish("frames", 1)

    wake = asyncio.Future[None](loop=queue_loop)
    queue_loop.create_future.side_effect = [wake]
    writer = queue.put(4)
    put = asyncio.Queue.put_nowait

    def publish_during_put(target: asyncio.Queue[int], message: int) -> None:
        if message == position:
            bus.publish("frames", 3)
            with pytest.raises(asyncio.QueueFull):
                bus.publish("frames", 4)
            # An eager task starts immediately, before the batch can finish.
            assert writer.send(None) is wake
        put(target, message)

    with (
        patch.object(asyncio.Queue, "put_nowait", publish_during_put),
        # Bound both steps so a synchronous retry loop fails instead of hanging.
        patch.object(
            queue,
            "put_nowait",
            wraps=queue.put_nowait,
            side_effect=[DEFAULT, DEFAULT, AssertionError("put kept retrying")],
        ),
    ):
        bus.publish("frames", 2)
        assert not wake.done()
        assert queue.get_nowait() == 1
        assert wake.done()
        with pytest.raises(StopIteration):
            writer.send(None)
    assert [queue.get_nowait() for index in range(3)] == [2, 3, 4]


async def test_queue_orders_worker_before_local_publish() -> None:
    bus = Memory()
    loop = asyncio.get_running_loop()
    async with bus.queue("frames", max_pending=2) as queue:
        with ThreadPoolExecutor(max_workers=1) as worker:
            # Inline delivery drains the batch but the original wake is still queued.
            with patch.object(
                loop, "call_soon_threadsafe", wraps=loop.call_soon_threadsafe
            ) as wake:
                worker.submit(bus.publish, "frames", 1).result(timeout=2)
                bus.publish("frames", 2)
                assert [queue.get_nowait(), queue.get_nowait()] == [1, 2]
                worker.submit(bus.publish, "frames", 3).result(timeout=2)
                assert wake.call_count == 1
            assert await asyncio.wait_for(queue.get(), timeout=2) == 3


async def test_queue_bounds_scheduled_and_delivered_messages() -> None:
    bus = Memory()
    async with bus.queue("frames", max_pending=1) as queue, bus.queue("frames") as later:
        with ThreadPoolExecutor(max_workers=1) as worker:
            worker.submit(bus.publish, "frames", 1).result(timeout=2)
            with pytest.raises(asyncio.QueueFull):
                worker.submit(bus.publish, "frames", 2).result(timeout=2)
            with pytest.raises(asyncio.QueueFull):
                bus.publish("frames", 3)
            assert [later.get_nowait() for _ in range(3)] == [1, 2, 3]
            assert await asyncio.wait_for(queue.get(), timeout=2) == 1
            worker.submit(bus.publish, "frames", 4).result(timeout=2)
            assert await asyncio.wait_for(later.get(), timeout=2) == 4
            buffer = bytearray(b"5")
            with pytest.raises(asyncio.QueueFull):
                bus.publish("frames", memoryview(buffer))
            assert later.get_nowait() == b"5"
            # Once the last receiver drops the view, the producer can resize its buffer.
            buffer.extend(b"!")
            assert queue.get_nowait() == 4


async def _put_behind_worker(bus: Memory, queue: asyncio.Queue[Any]) -> asyncio.Task[None]:
    started = asyncio.Event()

    async def put() -> None:
        # Queue the test's continuation before the worker queues the drain. The
        # loop cannot run either until put() blocks on the reserved slot.
        started.set()
        with ThreadPoolExecutor(max_workers=1) as worker:
            worker.submit(bus.publish, "frames", 1).result(timeout=2)
        await queue.put(2)

    waiting = asyncio.create_task(put())
    await started.wait()
    assert not waiting.done()
    return waiting


async def test_queue_exit_discards_scheduled_delivery() -> None:
    bus = Memory()
    async with bus.queue("frames", max_pending=1) as queue:
        waiting = await _put_behind_worker(bus, queue)

    async with bus.queue("frames") as replacement:
        await asyncio.wait_for(waiting, timeout=2)
        await asyncio.to_thread(bus.publish, "frames", 3)
        assert queue.get_nowait() == 2
        assert queue.empty()
        assert await asyncio.wait_for(replacement.get(), timeout=2) == 3
        assert replacement.empty()


def _worker_batch(maxsize: int) -> _SubscriptionQueue[int]:
    queue = _SubscriptionQueue[int](maxsize=maxsize)
    with patch.object(asyncio, "get_running_loop", side_effect=RuntimeError):
        queue.receive(1)
        queue.receive(2)
    assert queue.empty()
    return queue


def test_queue_exit_inside_detached_batch(queue_loop: Mock) -> None:
    # Even with space for all three, the interrupted delivery must be discarded.
    queue = _worker_batch(maxsize=3)
    joining = queue.join()
    put = asyncio.Queue.put_nowait

    def exit_during_put(target: asyncio.Queue[int], message: int) -> None:
        if message == 1:
            # Both publishes succeeded, but asyncio has not counted either yet.
            joining.send(None)
        if message == 2:
            queue.close()
            queue.put_nowait(3)
        put(target, message)

    with (
        patch.object(asyncio.Queue, "put_nowait", exit_during_put),
        patch.object(asyncio.Event, "_get_loop", return_value=queue_loop),
    ):
        queue._drain(scheduled=True)
        assert queue.get_nowait() == 1
        queue.task_done()
        assert not joining.send(None).done()
        assert queue.get_nowait() == 3
        queue.task_done()
        with pytest.raises(StopIteration):
            joining.send(None)
    assert queue.empty()


async def test_queue_put_retries_after_worker_takes_last_slot(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    bus = Memory()
    async with bus.queue("frames", max_pending=1) as queue:
        first = await _put_behind_worker(bus, queue)
        second = asyncio.create_task(queue.put(3))
        ready = asyncio.Event()
        asyncio.get_running_loop().call_soon(ready.set)
        await asyncio.wait_for(ready.wait(), timeout=2)

        # Cancel the first put after wakeup. A worker then beats the second
        # put to the newly free slot just as it tries to enqueue.
        put_nowait = queue.put_nowait

        def race(item: int) -> None:
            monkeypatch.setattr(queue, "put_nowait", put_nowait)
            with ThreadPoolExecutor(max_workers=1) as worker:
                worker.submit(bus.publish, "frames", 4).result(timeout=2)
            put_nowait(item)

        monkeypatch.setattr(queue, "put_nowait", race)
        assert queue.get_nowait() == 1
        first.cancel()
        with pytest.raises(asyncio.CancelledError):
            await first
        assert await asyncio.wait_for(queue.get(), timeout=2) == 4
        await asyncio.wait_for(second, timeout=2)
        assert queue.get_nowait() == 3


@pytest.mark.parametrize("immediate", [False, True])
def test_queue_shutdown_inside_detached_batch(immediate: bool, queue_loop: Mock) -> None:
    if sys.version_info < (3, 13):
        pytest.skip("Queue.shutdown requires Python 3.13")
    queue = _worker_batch(maxsize=2)
    queue_loop.call_soon_threadsafe.assert_called_once()

    put = asyncio.Queue.put_nowait

    def shutdown_during_put(target: asyncio.Queue[int], message: int) -> None:
        if message == 2:
            # A finalizer runs with one message queued and one still reserved.
            queue.shutdown(immediate=immediate)
            with pytest.raises(asyncio.QueueShutDown):
                queue.receive(3)
            if immediate:
                with pytest.raises(asyncio.QueueShutDown):
                    queue.get_nowait()
        put(target, message)

    with patch.object(asyncio.Queue, "put_nowait", shutdown_during_put):
        queue._drain(scheduled=True)
    if not immediate:
        for expected in (1, 2):
            assert queue.get_nowait() == expected
            queue.task_done()
    with pytest.raises(asyncio.QueueShutDown):
        queue.get_nowait()
    with pytest.raises(ValueError):
        queue.task_done()


@pytest.mark.parametrize("immediate", [False, True])
async def test_queue_shutdown_during_worker_delivery(immediate: bool) -> None:
    if sys.version_info < (3, 13):
        pytest.skip("Queue.shutdown requires Python 3.13")
    bus = Memory()
    async with bus.queue("frames", max_pending=1) as queue, bus.queue("frames") as later:
        waiting = await _put_behind_worker(bus, queue)
        queue.shutdown(immediate=immediate)
        with pytest.raises(asyncio.QueueShutDown):
            await asyncio.wait_for(waiting, timeout=2)
        with pytest.raises(asyncio.QueueShutDown):
            await asyncio.to_thread(bus.publish, "frames", 3)
        # A worker publish schedules delivery on the event loop.
        assert await asyncio.wait_for(later.get(), timeout=2) == 1
        assert await asyncio.wait_for(later.get(), timeout=2) == 3
        assert later.empty()
        if not immediate:
            assert queue.get_nowait() == 1
            queue.task_done()
        with pytest.raises(asyncio.QueueShutDown):
            queue.get_nowait()
        await asyncio.wait_for(queue.join(), timeout=2)


async def test_queue_loop_closes_during_worker_wake(monkeypatch: pytest.MonkeyPatch) -> None:
    bus = Memory()
    loop = asyncio.new_event_loop()
    schedule = loop.call_soon_threadsafe

    def close_on_wake(*args: Any) -> asyncio.Handle:
        loop.close()
        return schedule(*args)

    subscription = bus.queue("frames", max_pending=1)
    try:
        queue = await asyncio.to_thread(loop.run_until_complete, subscription.__aenter__())
        monkeypatch.setattr(loop, "call_soon_threadsafe", close_on_wake)
        bus.publish("frames", 1)
        assert loop.is_closed()
        assert queue.empty() and not queue.full()
        bus.publish("frames", 2)
    finally:
        loop.close()
        await subscription.__aexit__(None, None, None)


@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
async def test_async_iterator(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """Test that async iterator receives messages correctly."""
    with pubsub_context() as x:
        # Get the messages to send (using the rest of the values)
        messages_to_send = values[1:] if len(values) > 1 else values
        received_messages = []

        # Create the async iterator
        async_iter = x.aiter(topic)

        # Create a task to consume messages from the async iterator
        async def consume_messages() -> None:
            try:
                async for message in async_iter:
                    received_messages.append(message)
                    # Stop after receiving all expected messages
                    if len(received_messages) >= len(messages_to_send):
                        break
            except asyncio.CancelledError:
                pass

        # Start the consumer task
        consumer_task = asyncio.create_task(consume_messages())

        # Give the consumer a moment to set up
        await asyncio.sleep(0.1)

        # Publish messages
        for msg in messages_to_send:
            x.publish(topic, msg)
            # Small delay to ensure message is processed
            await asyncio.sleep(0.1)

        # Wait for the consumer to finish or timeout
        try:
            await asyncio.wait_for(consumer_task, timeout=1.0)
        except asyncio.TimeoutError:
            consumer_task.cancel()
            try:
                await consumer_task
            except asyncio.CancelledError:
                pass

        # Verify all messages were received in order
        assert len(received_messages) == len(messages_to_send)
        assert received_messages == messages_to_send


@pytest.mark.flaky(reruns=1)
@pytest.mark.self_hosted
@pytest.mark.parametrize("pubsub_context, topic, values", testdata)
def test_high_volume_messages(
    pubsub_context: Callable[[], Any], topic: Any, values: list[Any]
) -> None:
    """Test that all messages are received correctly under moderate volume.
    This is an acceptance test, not a benchmark, so volume is kept low (500)
    to avoid flakiness. Might want separate expectations per transport later.
    """
    if pubsub_context is zenoh_cbor_context and os.getenv("CI"):
        pytest.skip("flaky in CI, disabled until fixed")
    with pubsub_context() as x:
        received_messages: list[Any] = []

        def callback(message: Any, topic: Any) -> None:
            received_messages.append(message)

        x.subscribe(topic, callback)

        num_messages = 500
        for _ in range(num_messages):
            x.publish(topic, values[0])

        # Wait for the whole batch. A loaded runner delivers with pauses, so
        # "quiet for 100 ms" is not a sign that delivery has finished.
        deadline = time.monotonic() + 10.0
        while len(received_messages) < num_messages and time.monotonic() < deadline:
            time.sleep(0.05)

        # Capture count and clear list to avoid printing huge list on failure
        received_len = len(received_messages)
        received_messages.clear()
        assert received_len == num_messages, f"Expected {num_messages} messages, got {received_len}"
