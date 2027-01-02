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

from abc import ABC, abstractmethod
import asyncio
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager, closing
from dataclasses import dataclass
from operator import index
import sys
from threading import RLock
from typing import TYPE_CHECKING, Any, Generic, Protocol, TypeVar, runtime_checkable

if TYPE_CHECKING:
    from collections import deque

MsgT = TypeVar("MsgT")
TopicT = TypeVar("TopicT")
MsgT_co = TypeVar("MsgT_co", covariant=True)
TopicT_co = TypeVar("TopicT_co", covariant=True)


class _SubscriptionQueue(asyncio.Queue[MsgT]):
    """Reserve capacity on publish and deliver each batch on the owning loop."""

    if TYPE_CHECKING:
        # CPython's asyncio.Queue provides both members, but typeshed omits them.
        _putters: deque[asyncio.Future[None]]

        def _wakeup_next(self, waiters: deque[asyncio.Future[None]]) -> None: ...

    if sys.version_info >= (3, 13):
        _delivery_errors = (asyncio.QueueFull, asyncio.QueueShutDown)
    else:
        _delivery_errors = (asyncio.QueueFull,)

    def __init__(self, maxsize: int) -> None:
        # Compare plain integers so a custom comparison cannot reenter admission.
        super().__init__(index(maxsize))
        self._owner_loop = asyncio.get_running_loop()
        # A GC finalizer can publish again on the same thread during admission.
        self._lock = RLock()
        self._pending: list[MsgT] | None = []
        self._wake_scheduled = False
        self._draining = False
        self._drain_requested = False
        self._drained: asyncio.Event | None = None
        self._direct_put = False
        self._put_lock = asyncio.Lock()
        self._shutdown_requested = False
        self._pending_shutdown: bool | None = None  # The requested immediate argument.
        self._occupied_slots = 0  # Pending, detached and already enqueued messages.

    def receive(self, msg: MsgT, topic: Any = None) -> None:
        if self._owner_loop.is_closed():
            self.close()
            return
        try:
            local = asyncio.get_running_loop() is self._owner_loop
        except RuntimeError:
            local = False
        with self._lock:
            while True:
                # A nested publish during either lookup or scheduling can take
                # the last slot. Check capacity immediately before reserving.
                capacity = self.maxsize
                if self._pending is None:
                    return
                if sys.version_info >= (3, 13) and self._shutdown_requested:
                    raise asyncio.QueueShutDown
                if capacity > 0 and self._occupied_slots >= capacity:
                    raise asyncio.QueueFull
                if local or self._wake_scheduled:
                    self._occupied_slots += 1
                    self._pending.append(msg)
                    break
                # Commit the first reservation only once the loop accepts its
                # wake. The drain takes this same lock before detaching work.
                try:
                    self._owner_loop.call_soon_threadsafe(self._drain, True)
                except RuntimeError:
                    if not self._owner_loop.is_closed():
                        raise
                    self.close()
                    return
                self._wake_scheduled = True

        if local:
            # A local publish must also deliver any earlier worker messages.
            self._drain()

    def _drain(self, scheduled: bool = False) -> None:
        # Only the owner loop drains. A recursive local publish must follow
        # the entire detached batch. Worker arrivals can wait for their wake.
        self._drain_requested = True
        if self._draining or self._direct_put:
            # A nested join or task_done can see zero native tasks mid-batch.
            # Give all callers in this drain the same completion event.
            if self._drained is None or self._drained.is_set():
                self._drained = asyncio.Event()
            return
        self._draining = True
        try:
            while self._drain_requested:
                self._drain_requested = False
                self._deliver_batch(scheduled)
                scheduled = False
            # A native put appends before incrementing its unfinished count.
            # Let it finish accounting before shutdown can discard that item.
            if self._pending_shutdown is not None and sys.version_info >= (3, 13):
                super().shutdown(immediate=self._pending_shutdown)
                self._pending_shutdown = None
        finally:
            self._draining = False
            if self._drained is not None:
                self._drained.set()

    def _delivery_stopped(self) -> bool:
        return self._pending is None or self._pending_shutdown is True

    def _deliver_batch(self, scheduled: bool) -> None:
        with self._lock:
            # Inline drains leave the queued wake available for the next batch.
            if scheduled:
                self._wake_scheduled = False
            if not self._pending:
                return
            batch, self._pending = self._pending, []
        try:
            for msg in batch:
                if self._delivery_stopped():
                    break
                super().put_nowait(msg)
        except self._delivery_errors:
            # Exit or immediate shutdown can retire the reservation inside put_nowait.
            if not self._delivery_stopped():
                raise

    def _put(self, item: MsgT) -> None:
        # Recheck at asyncio's insertion hook in case close() ran during the put.
        if self._delivery_stopped():
            if self._shutdown_requested and sys.version_info >= (3, 13):
                raise asyncio.QueueShutDown
            if not self._direct_put:
                raise asyncio.QueueFull
        super()._put(item)

    def full(self) -> bool:
        # Queue.put_nowait() checks this when inserting the detached batch,
        # so don't count that batch against its own reserved slots.
        capacity = self.maxsize
        return capacity > 0 and self.qsize() + len(self._pending or ()) >= capacity

    def put_nowait(self, item: MsgT) -> None:
        if self._pending is None:
            if sys.version_info >= (3, 13) and self._shutdown_requested:
                raise asyncio.QueueShutDown
            previous, self._direct_put = self._direct_put, True
            try:
                super().put_nowait(item)
            finally:
                self._direct_put = previous
                if self._drain_requested and not previous and not self._draining:
                    self._drain()
        else:
            self.receive(item)

    async def put(self, item: MsgT) -> None:
        # A worker can reserve the last slot between Queue.put's full() check
        # and put_nowait(). Retry admission when capacity becomes available.
        while True:
            try:
                self.put_nowait(item)
                return
            except asyncio.QueueFull:
                pass
            # Register before rechecking: even creating the future can release
            # a slot. Native get and shutdown wake this queue's putters.
            async with self._put_lock:
                putter = self._owner_loop.create_future()
                self._putters.append(putter)
                try:
                    capacity = self.maxsize
                    used = self.qsize() if self._pending is None else self._occupied_slots
                    if 0 < capacity <= used and not self._shutdown_requested:
                        await putter
                finally:
                    # Cancellation or an already free slot can leave it registered.
                    if self._putters and self._putters[0] is putter:
                        self._putters.popleft()

    def get_nowait(self) -> MsgT:
        # asyncio.Queue.get() also takes the item through get_nowait().
        if self._pending_shutdown and sys.version_info >= (3, 13):
            raise asyncio.QueueShutDown
        msg = super().get_nowait()
        with self._lock:
            if self._pending is not None:
                self._occupied_slots -= 1
        return msg

    async def join(self) -> None:
        # Count completed publishes even if the scheduled drain hasn't run yet.
        self._drain()
        while True:
            drained = self._drained
            if drained is not None:
                await drained.wait()
            await super().join()
            # A reentrant task_done may have woken an earlier join before
            # asyncio counted the rest of that batch. Recheck in that case.
            if drained is self._drained:
                return

    def task_done(self) -> None:
        # An earlier join may already be waiting for the last outstanding task.
        self._drain()
        super().task_done()

    if sys.version_info >= (3, 13):

        def shutdown(self, immediate: bool = False) -> None:
            with self._lock:
                if self._shutdown_requested and not immediate:
                    return
                self._shutdown_requested = True
                self._pending_shutdown = immediate
            if immediate and (self._draining or self._direct_put):
                # Stop empty get() calls from waiting, but leave the in-flight
                # item in place until its native put finishes accounting.
                super().shutdown()
            self._drain()

    def close(self) -> None:
        with self._lock:
            pending, self._pending = self._pending, None
        # Context exit drops scheduled messages, leaving the queue usable directly.
        if (pending or self._draining) and not self._owner_loop.is_closed():
            self._wakeup_next(self._putters)


class PubSubBaseMixin(Generic[TopicT, MsgT]):
    """Mixin class providing sugar methods for PubSub implementations.
    Depends on the basic publish and subscribe methods being implemented.
    """

    def subscribe(
        self, topic: TopicT, callback: Callable[[MsgT, TopicT], None]
    ) -> Callable[[], None]:
        """Subscribe to a topic. Implemented by subclasses."""
        raise NotImplementedError

    @dataclass(slots=True)
    class _Subscription:
        _bus: "PubSubBaseMixin[Any, Any]"
        _topic: Any
        _cb: Callable[[Any, Any], None]
        _unsubscribe_fn: Callable[[], None]

        def unsubscribe(self) -> None:
            self._unsubscribe_fn()

        def __enter__(self) -> "PubSubBaseMixin._Subscription":
            return self

        def __exit__(self, *exc: Any) -> None:
            self.unsubscribe()

    def sub(self, topic: TopicT, cb: Callable[[MsgT, TopicT], None]) -> "_Subscription":
        unsubscribe_fn = self.subscribe(topic, cb)
        return self._Subscription(self, topic, cb, unsubscribe_fn)

    async def aiter(self, topic: TopicT, *, max_pending: int | None = None) -> AsyncIterator[MsgT]:
        # Keep cleanup in this async generator. GC can finalize a nested synchronous
        # generator on a publisher's thread while it holds the subscription lock.
        queue = _SubscriptionQueue[MsgT](max_pending or 0)
        with self.sub(topic, queue.receive), closing(queue):
            while True:
                yield await queue.get()

    @asynccontextmanager
    async def queue(
        self, topic: TopicT, *, max_pending: int | None = None
    ) -> AsyncIterator[asyncio.Queue[MsgT]]:
        """Count scheduled deliveries toward max_pending and raise QueueFull on overflow."""
        queue = _SubscriptionQueue[MsgT](max_pending or 0)
        with self.sub(topic, queue.receive), closing(queue):
            yield queue


class PubSub(PubSubBaseMixin[TopicT, MsgT], ABC):
    """Abstract base class for pub/sub implementations with sugar methods."""

    @abstractmethod
    def publish(self, topic: TopicT, message: MsgT) -> None:
        """Publish a message to a topic."""
        ...

    @abstractmethod
    def subscribe(
        self, topic: TopicT, callback: Callable[[MsgT, TopicT], None]
    ) -> Callable[[], None]:
        """Subscribe to a topic with a callback. returns unsubscribe function

        The unsubscribe function must not block waiting for an in-flight
        callback (callers may hold an event loop the backend needs for
        progress), must be callable from within the callback itself, and once
        it returns no further deliveries start (a callback already executing
        may still complete).
        """
        ...


# AllPubSub and DiscoveryPubSub are complementary mixins:
#
# AllPubsub supports subscribing to all topics (Redis, LCM, MQTT)
# DiscoveryPubSub supports discovering new topics (ROS)
#
# These capabilities are orthogonal but they can implement one another.
# Implementations should subclass whichever matches their native capability.
# The other method will be synthesized automatically.
#
# - AllPubSub: Native support for subscribing to all topics at once.
#   Provides a default subscribe_new_topics() by tracking seen topics.
#
# - DiscoveryPubSub: Native support for discovering new topics as they appear.
#   Provides a default subscribe_all() by subscribing to each discovered topic.
class AllPubSub(PubSub[TopicT, MsgT], ABC):
    """Mixin for PubSub that supports subscribing to all topics.

    Subclass from this if you support native subscribe-all (e.g. MQTT #, Redis *).
    Provides a default subscribe_new_topics() implementation.
    """

    @abstractmethod
    def subscribe_all(self, callback: Callable[[MsgT, TopicT], Any]) -> Callable[[], None]:
        """Subscribe to all topics."""
        ...

    def subscribe_new_topics(self, callback: Callable[[TopicT], Any]) -> Callable[[], None]:
        """Discover new topics by tracking seen topics from subscribe_all."""
        import threading

        seen: set[TopicT] = set()
        lock = threading.Lock()

        def on_msg(msg: MsgT, topic: TopicT) -> None:
            with lock:
                if topic not in seen:
                    seen.add(topic)
                    callback(topic)

        return self.subscribe_all(on_msg)


# This is for ros for now
class DiscoveryPubSub(PubSub[TopicT, MsgT], ABC):
    """Mixin for PubSub that supports discovery of topics.

    Subclass from this if you support topic discovery (e.g. MQTT, Redis, NATS, RabbitMQ).
    """

    @abstractmethod
    def subscribe_new_topics(self, callback: Callable[[TopicT], Any]) -> Callable[[], None]:
        """Get notified when new topics are discovered."""
        ...

    def subscribe_all(self, callback: Callable[[MsgT, TopicT], Any]) -> Callable[[], None]:
        """Subscribe to all topics by subscribing to each discovered topic."""
        import threading

        subscriptions: list[Callable[[], None]] = []
        lock = threading.Lock()

        def on_new_topic(topic: TopicT) -> None:
            unsub = self.subscribe(topic, callback)
            with lock:
                subscriptions.append(unsub)

        discovery_unsub = self.subscribe_new_topics(on_new_topic)

        def unsubscribe_all() -> None:
            discovery_unsub()
            with lock:
                subs = subscriptions.copy()
            for unsub in subs:
                unsub()

        return unsubscribe_all


@runtime_checkable
class SubscribeAllCapable(Protocol[MsgT_co, TopicT_co]):
    """Protocol for pubsubs that support subscribe_all.

    Both AllPubSub (native) and DiscoveryPubSub (synthesized) satisfy this.
    """

    def subscribe_all(self, callback: Callable[[Any, Any], Any]) -> Callable[[], None]:
        """Subscribe to all messages on all topics."""
        ...
