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

from __future__ import annotations

from collections.abc import Callable, Hashable, Iterator, Mapping
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
from functools import lru_cache
import re
import threading
from typing import Any, Literal

import zenoh
import zenoh.ext

from dimos.msgs.helpers import resolve_msg_type
from dimos.protocol.pubsub.encoders import CborEncoderMixin, LCMEncoderMixin
from dimos.protocol.pubsub.impl.lcmpubsub import Topic as LCMTopic
from dimos.protocol.pubsub.spec import AllPubSub
from dimos.protocol.service.zenohservice import ZenohService
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_raise_on_error = ContextVar("zenoh_raise_on_error", default=False)


@contextmanager
def raise_on_publish_error() -> Iterator[None]:
    """Let a caller retry a failed put without changing the publisher's congestion policy."""
    token = _raise_on_error.set(True)
    try:
        yield
    finally:
        _raise_on_error.reset(token)


# Every stream lives under `dimos/`, or under `dimos-domains/<domain>/` for a domain-scoped run.
KEY_PREFIX = re.compile(r"^(?:dimos|dimos-domains/[^/]+)/")

_RELIABILITY = {
    "reliable": zenoh.Reliability.RELIABLE,
    "best_effort": zenoh.Reliability.BEST_EFFORT,
}
_CONGESTION_CONTROL = {
    "drop": zenoh.CongestionControl.DROP,
    "block": zenoh.CongestionControl.BLOCK,
}


@dataclass(frozen=True)
class ZenohQoS:
    """Publisher QoS for one topic. Unset fields use zenoh's defaults (reliable, drop)."""

    reliability: Literal["reliable", "best_effort"] | None = None
    congestion_control: Literal["drop", "block"] | None = None

    def publisher_kwargs(self) -> dict[str, Any]:
        """`declare_publisher` kwargs for this QoS."""
        kwargs: dict[str, Any] = {}
        if self.reliability is not None:
            kwargs["reliability"] = _RELIABILITY[self.reliability]
        if self.congestion_control is not None:
            kwargs["congestion_control"] = _CONGESTION_CONTROL[self.congestion_control]
        return kwargs

    def to_wire(self) -> dict[str, str]:
        """Serializable QoS sent to native modules over stdin. Only set fields."""
        wire: dict[str, str] = {}
        if self.reliability is not None:
            wire["reliability"] = self.reliability
        if self.congestion_control is not None:
            wire["congestion_control"] = self.congestion_control
        return wire


# The two delivery classes used across DimOS. Everything else keeps zenoh's
# publisher defaults (reliable, drop under congestion).
QOS_NEVER_DROP = ZenohQoS(reliability="reliable", congestion_control="block")
QOS_LATEST_WINS = ZenohQoS(reliability="best_effort", congestion_control="drop")


@dataclass
class Topic(LCMTopic):
    """LCM-compatible Topic plus Zenoh per-topic settings.

    `qos` applies to the publisher declared for this topic (subscribing ignores
    it). A latched topic publishes one retained sample or subscribes with history.
    Plain lcmpubsub Topics can be published too; they get default QoS.
    """

    qos: ZenohQoS | None = None
    # A separate publisher on the same key keeps ordinary traffic out of history.
    latched: bool = False

    @property
    def key_expr(self) -> str:
        """The Zenoh key expression for this topic, embedding lcm_type after a '/'.

        Examples:
            Topic("dimos/cmd_vel", Twist) -> "dimos/cmd_vel/geometry_msgs.Twist"
            Topic("dimos/data")           -> "dimos/data"
        """
        if self.lcm_type is not None:
            return f"{self.pattern}/{self.lcm_type.msg_name}"
        return self.pattern


def _topic_to_key_expr(topic: LCMTopic) -> str:
    """Convert any LCM-compatible Topic to a Zenoh key expression."""
    if isinstance(topic, Topic):
        return topic.key_expr
    return Topic(topic=topic.topic, lcm_type=topic.lcm_type).key_expr


@lru_cache(maxsize=1024)
def _key_expr_to_topic(key_expr: str, default_lcm_type: type | None = None) -> Topic:
    """Reconstruct a Topic from a Zenoh key expression.

    Parses the last '/' segment and attempts to resolve it as a DimosMsg
    type via resolve_msg_type(). If resolution succeeds, the segment is
    treated as the type suffix and the remainder as the base topic.

    Results are cached; callers must treat the returned Topic as immutable.

    Examples:
        "dimos/cmd_vel/geometry_msgs.Twist" -> Topic("dimos/cmd_vel", Twist)
        "dimos/data"                        -> Topic("dimos/data", default_lcm_type)
        "dimos/data/unknown.Foo"            -> Topic("dimos/data/unknown.Foo", default_lcm_type)
    """
    # Try to resolve the last segment as a message type
    parts = key_expr.rsplit("/", 1)
    if len(parts) == 2:
        base, maybe_type = parts
        lcm_type = resolve_msg_type(maybe_type)
        if lcm_type is not None:
            return Topic(topic=base, lcm_type=lcm_type)
    return Topic(topic=key_expr, lcm_type=default_lcm_type)


class ZenohPubSubBase(ZenohService, AllPubSub[Topic, bytes]):
    """Raw bytes pub/sub over Zenoh.

    Publishers are cached per-topic to avoid re-declaring on every publish.
    Subscribers are tracked for cleanup on stop().
    """

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._publishers: dict[str, zenoh.Publisher] = {}
        self._latched: dict[str, zenoh.ext.AdvancedPublisher] = {}
        self._publisher_lock = threading.Lock()
        self._subscribers: list[Callable[[], None]] = []
        self._drain_stops: list[Callable[[], None]] = []
        self._subscriber_lock = threading.Lock()
        self._stopped = False

    def _get_publisher(self, key_expr: str, qos: ZenohQoS | None) -> zenoh.Publisher:
        """Get or declare the cached publisher for a key expression.

        The publisher is declared with the first publish's QoS; the cache is
        keyed by key expression, so a different QoS on a later publish to the
        same key is ignored.

        The caller must hold _publisher_lock through the subsequent put().
        """
        if key_expr not in self._publishers:
            kwargs = qos.publisher_kwargs() if qos is not None else {}
            self._publishers[key_expr] = self.session.declare_publisher(key_expr, **kwargs)
        return self._publishers[key_expr]

    def _latched_publisher(self, key: str, qos: ZenohQoS | None) -> zenoh.ext.AdvancedPublisher:
        if key not in self._latched:
            self._latched[key] = zenoh.ext.declare_advanced_publisher(
                self.session,
                key,
                cache=zenoh.ext.CacheConfig(max_samples=1),
                publisher_detection=True,
                sample_miss_detection=zenoh.ext.MissDetectionConfig(
                    heartbeat=None, sporadic_heartbeat=None
                ),
                **(qos.publisher_kwargs() if qos else {}),
            )
        return self._latched[key]

    def publish(self, topic: Topic, message: bytes) -> None:
        """Publish bytes, logging transport errors by default."""
        self.publish_bytes(topic, message)

    def publish_bytes(
        self, topic: Topic, message: bytes, cancelled: Callable[[], bool] | None = None
    ) -> None:
        key_expr = _topic_to_key_expr(topic)
        qos = topic.qos if isinstance(topic, Topic) else None
        try:
            # put() releases the GIL while borrowing the native publisher. Keep
            # stop() from undeclaring it until that borrow has been released.
            with self._publisher_lock:
                # A stop may have overtaken this command during encoding. Check
                # inside the same critical section that orders the puts.
                publisher = (
                    self._latched_publisher(key_expr, qos)
                    if isinstance(topic, Topic) and topic.latched
                    else self._get_publisher(key_expr, qos)
                )
                if cancelled is None or not cancelled():
                    publisher.put(message)
        except Exception:
            if _raise_on_error.get():
                raise
            logger.error(f"Error publishing to {key_expr}", exc_info=True)

    def subscribe(
        self, topic: Topic, callback: Callable[[bytes, Topic], None]
    ) -> Callable[[], None]:
        """Subscribe to a Zenoh key expression."""
        key_expr = _topic_to_key_expr(topic)

        def on_sample(sample: zenoh.Sample) -> None:
            try:
                data = sample.payload.to_bytes()
            except Exception:
                logger.error(f"Error reading payload from {key_expr}", exc_info=True)
                return
            # Concrete subscriptions only ever receive their own key, so the
            # subscribed topic can be passed through without re-parsing.
            sample_key = str(sample.key_expr)
            if sample_key == key_expr:
                recv_topic = topic
            else:
                recv_topic = _key_expr_to_topic(sample_key, topic.lcm_type)
            callback(data, recv_topic)

        if isinstance(topic, Topic) and topic.latched:
            sub: zenoh.ext.AdvancedSubscriber[Any] | zenoh.Subscriber[Any]
            sub = zenoh.ext.declare_advanced_subscriber(
                self.session,
                key_expr,
                on_sample,
                history=zenoh.ext.HistoryConfig(detect_late_publishers=True, max_samples=1),
            )
        else:
            sub = self.session.declare_subscriber(key_expr, on_sample)
        return self._track_subscription(sub.undeclare)

    def _track_subscription(self, undeclare: Callable[[], None]) -> Callable[[], None]:
        with self._subscriber_lock:
            if self._stopped:
                undeclare()
                return lambda: None
            self._subscribers.append(undeclare)

        def unsubscribe() -> None:
            with self._subscriber_lock:
                if undeclare not in self._subscribers:
                    return  # Already removed by stop() or a concurrent unsubscribe
                self._subscribers.remove(undeclare)
            undeclare()

        return unsubscribe

    def subscribe_all(
        self,
        callback: Callable[[bytes, Topic], Any],
        keyed: Mapping[str, Callable[[bytes], Hashable]] | None = None,
        *,
        prefix: str | None = None,
    ) -> Callable[[], None]:
        """Subscribe to dimos topics, delivering only the latest per topic.

        When *prefix* is ``None``, watches every domain (``dimos/**`` and
        ``dimos-domains/**``). When *prefix* is provided (e.g. from
        ``zenoh_prefix()``), subscribes only under ``<prefix>**``.

        Unlike `subscribe`, this is best effort. If it's done otherwise, rerun lags behind.
        A channel in `keyed` delivers the latest message per key instead, in the order
        each key first arrived, so a burst of distinct keys loses none of them.
        """
        latest: dict[str, tuple[bytes, Topic]] = {}
        pending: dict[tuple[str, Hashable], tuple[bytes, Topic]] = {}
        key_of = {name.strip("/"): key for name, key in (keyed or {}).items()}
        lock = threading.Lock()
        wake = threading.Event()
        stop = threading.Event()

        def collect(msg: bytes, topic: Topic) -> None:
            # Fast path on the Zenoh delivery thread: keep only the newest per topic,
            # or per key on a keyed channel.
            name = topic.topic
            key = key_of.get(KEY_PREFIX.sub("", name)) if isinstance(name, str) else None
            with lock:
                if key is None:
                    latest[str(topic)] = (msg, topic)
                else:
                    pending[(str(topic), key(msg))] = (msg, topic)
            wake.set()

        def drain() -> None:
            while not stop.is_set():
                wake.wait()
                wake.clear()
                with lock:
                    batch = list(pending.values())
                    pending.clear()
                    batch.extend(latest.values())
                    latest.clear()
                for msg, topic in batch:
                    if stop.is_set():
                        return
                    try:
                        callback(msg, topic)
                    except Exception:
                        logger.error("Error in subscribe_all callback", exc_info=True)

        thread = threading.Thread(target=drain, name="zenoh-subscribe-all", daemon=True)

        def stop_drain() -> None:
            stop.set()
            wake.set()  # unblock the drain so it observes the stop flag
            if threading.current_thread() is not thread:
                thread.join(timeout=2.0)

        # Register the stop callback and launch the drain thread under the lock so
        # stop() can't run between them and miss the thread. If stop() already ran,
        # bail without starting anything.
        with self._subscriber_lock:
            if self._stopped:
                return lambda: None
            self._drain_stops.append(stop_drain)
            thread.start()

        keys = (f"{prefix}**",) if prefix is not None else ("dimos/**", "dimos-domains/**")
        inner_unsubs = [self.subscribe(Topic(key), collect) for key in keys]

        def unsubscribe() -> None:
            with self._subscriber_lock:
                if stop_drain not in self._drain_stops:
                    return  # Already removed by stop() or a concurrent unsubscribe
                self._drain_stops.remove(stop_drain)
            for inner_unsub in inner_unsubs:
                inner_unsub()
            stop_drain()

        return unsubscribe

    def stop(self) -> None:
        with self._subscriber_lock:
            self._stopped = True
            drain_stops = list(self._drain_stops)
            self._drain_stops.clear()
        for stop_drain in drain_stops:
            stop_drain()
        with self._subscriber_lock:
            for undeclare in self._subscribers:
                undeclare()
            self._subscribers.clear()
        with self._publisher_lock:
            for publisher in self._publishers.values():
                publisher.undeclare()
            self._publishers.clear()
            for latch in self._latched.values():
                latch.undeclare()
            self._latched.clear()
        super().stop()


class Zenoh(  # type: ignore[misc]
    LCMEncoderMixin,
    ZenohPubSubBase,
):
    """Zenoh pub/sub with LCM encoding for typed DimosMsg."""

    ...


class CborZenoh(
    CborEncoderMixin,  # type: ignore[type-arg]
    ZenohPubSubBase,
):
    """Zenoh pub/sub with CBOR encoding for Python values without an LCM form."""

    ...
