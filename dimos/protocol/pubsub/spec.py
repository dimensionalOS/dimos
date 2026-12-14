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
from contextlib import asynccontextmanager
from dataclasses import dataclass
import sys
from threading import Lock, get_ident
from typing import Any, Generic, Protocol, TypeVar, runtime_checkable

MsgT = TypeVar("MsgT")
TopicT = TypeVar("TopicT")
MsgT_co = TypeVar("MsgT_co", covariant=True)
TopicT_co = TypeVar("TopicT_co", covariant=True)


class _SubscriptionQueue(asyncio.Queue[MsgT]):
    """Reserve capacity on publish and deliver each batch on the owning loop."""

    def __init__(self, maxsize: int) -> None:
        super().__init__(maxsize)
        self._owner = get_ident()
        self._owner_loop = asyncio.get_running_loop()
        self._lock = Lock()
        self._pending: list[MsgT] | None = []
        self._wake_scheduled = False
        self._put_lock = asyncio.Lock()
        self._space = asyncio.Event()
        self._shutdown_requested = False
        self._outstanding = 0  # Includes both pending and already enqueued messages.

    def receive(self, msg: MsgT) -> None:
        if self._owner_loop.is_closed():
            self.close()
            return
        local = get_ident() == self._owner
        with self._lock:
            if self._pending is None:
                return
            if sys.version_info >= (3, 13) and self._shutdown_requested:
                raise asyncio.QueueShutDown
            if self.maxsize > 0 and self._outstanding >= self.maxsize:
                raise asyncio.QueueFull
            self._outstanding += 1
            self._pending.append(msg)
            if not local:
                if self._wake_scheduled:
                    return
                self._wake_scheduled = True

        if local:
            # A local publish must also deliver any earlier worker messages.
            self._drain()
            return
        try:
            self._owner_loop.call_soon_threadsafe(self._drain, True)
        except RuntimeError:
            if self._owner_loop.is_closed():
                self.close()
                return
            with self._lock:
                self._wake_scheduled = False
            raise

    def _drain(self, scheduled: bool = False) -> None:
        with self._lock:
            # Inline drains leave the queued wake available for the next batch.
            if scheduled:
                self._wake_scheduled = False
            if not self._pending:
                return
            batch, self._pending = self._pending, []
        for msg in batch:
            super().put_nowait(msg)

    def full(self) -> bool:
        # On the loop, pending messages also occupy slots for direct queue.put().
        return self.maxsize > 0 and self.qsize() + len(self._pending or ()) >= self.maxsize

    def put_nowait(self, item: MsgT) -> None:
        if self._pending is None:
            super().put_nowait(item)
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
            # Only one blocked writer needs to wake per get. Recheck after
            # acquiring the lock since another waiter may have been cancelled.
            async with self._put_lock:
                if self.full() and not self._shutdown_requested:
                    self._space.clear()
                    await self._space.wait()

    def get_nowait(self) -> MsgT:
        # asyncio.Queue.get() also takes the item through get_nowait().
        msg = super().get_nowait()
        with self._lock:
            if self._pending is not None:
                self._outstanding -= 1
        self._space.set()
        return msg

    async def join(self) -> None:
        # Count completed publishes even if the scheduled drain hasn't run yet.
        self._drain()
        await super().join()

    def task_done(self) -> None:
        # An earlier join may already be waiting for the last outstanding task.
        self._drain()
        super().task_done()

    if sys.version_info >= (3, 13):

        def shutdown(self, immediate: bool = False) -> None:
            # Stop admission before handing the final batch to asyncio's shutdown.
            with self._lock:
                self._shutdown_requested = True
            self._drain()
            super().shutdown(immediate=immediate)
            self._space.set()

    def close(self) -> None:
        with self._lock:
            pending, self._pending = self._pending, None
            self._outstanding = 0
            self._wake_scheduled = False
        # Context exit drops scheduled messages, leaving the queue usable directly.
        if pending and not self._owner_loop.is_closed():
            self._space.set()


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
        async with self.queue(topic, max_pending=max_pending) as queue:
            while True:
                yield await queue.get()

    @asynccontextmanager
    async def queue(
        self, topic: TopicT, *, max_pending: int | None = None
    ) -> AsyncIterator[asyncio.Queue[MsgT]]:
        """Count scheduled deliveries toward max_pending and raise QueueFull on overflow."""
        queue = _SubscriptionQueue[MsgT](max_pending or 0)
        unsubscribe_fn = self.subscribe(topic, lambda msg, _: queue.receive(msg))
        try:
            yield queue
        finally:
            queue.close()
            unsubscribe_fn()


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
