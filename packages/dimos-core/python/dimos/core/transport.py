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

from __future__ import annotations

from abc import abstractmethod
import copy
from dataclasses import replace
import importlib.util
import threading
import time
from typing import (
    TYPE_CHECKING,
    Any,
    TypeVar,
    cast,
)

import numpy as np

from dimos.core.stream import Out, Stream, Transport
from dimos.msgs.protocol import DimosMsg
from dimos.protocol.pubsub.impl.lcmpubsub import LCM, CborLCM, Topic as LCMTopic
from dimos.protocol.pubsub.impl.webrtc.providers.broker import BrokerConfig
from dimos.protocol.pubsub.impl.webrtc.providers.spec import AudioProvider, ProviderConfig
from dimos.protocol.pubsub.impl.webrtc.webrtcpubsub import WebRTCPubSub
from dimos.protocol.pubsub.impl.zenohpubsub import (
    CborZenoh,
    Topic as ZenohTopic,
    Zenoh,
    ZenohQoS,
)
from dimos.stream.audio.base import AudioEvent
from dimos.utils import colors
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.protocol.pubsub.impl.rospubsub import DimosROS

T = TypeVar("T")

# TODO
# Transports need to be rewritten and simplified,
#
# there is no need for them to get a reference to "a stream" on publish/subscribe calls
# this is a legacy from dask transports.
#
# new transport should literally have 2 functions (next to start/stop)
# "send(msg)" and "receive(callback)" and that's all
#
# we can also consider pubsubs conforming directly to Transport specs
# and removing PubSubTransport glue entirely
#
# Why not ONLY pubsubs without Transport abstraction?
#
# General idea for transports (and why they exist at all)
# is that they can be * anything * like
#
# a web camera rtsp stream for Image, audio stream from mic, etc
# http binary streams, tcp connections etc


class PubSubTransport(Transport[T]):
    topic: Any

    def __init__(self, topic: Any) -> None:
        self.topic = topic

    def __str__(self) -> str:
        return (
            colors.green(f"{self.__class__.__name__}(")
            + colors.blue(self.topic)
            + colors.green(")")
        )

    @property
    def channel(self) -> str:
        """The channel string this transport publishes and subscribes on."""
        return str(self.topic)

    # Transports cross process boundaries as their constructor kwargs, never as the
    # live pubsub: cbor_encode() returns a dict with the plain "topic" string plus
    # whatever else cls(**kwargs) needs, and StreamDescriptor carries the same dict as
    # a TransportSpec so that listing streams builds nothing.
    @abstractmethod
    def cbor_encode(self) -> dict[str, Any]: ...

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> PubSubTransport[Any]:
        return cls(**data)

    def _copy_kwargs(self) -> dict[str, Any]:
        kwargs = self.cbor_encode()
        # Workers need the resolved address. Local copies still follow the build domain.
        if (
            isinstance(self, (LCMTransport, pLCMTransport))
            and "url" not in self.lcm.config.model_fields_set
        ):
            kwargs.pop("url", None)
        return kwargs

    def __deepcopy__(self, memo: dict[int, Any]) -> PubSubTransport[T]:
        # A fresh instance from the same settings, never a copy of the live pubsub:
        # blueprint config values are deep-copied before deployment.
        return cast(
            "PubSubTransport[T]", type(self).cbor_decode(copy.deepcopy(self._copy_kwargs(), memo))
        )

    def with_topic(self, topic: str) -> PubSubTransport[T]:
        """A copy of this transport on another topic, keeping every other setting."""
        return cast(
            "PubSubTransport[T]", type(self).cbor_decode({**self._copy_kwargs(), "topic": topic})
        )


class pLCMTransport(PubSubTransport[T]):
    _started: bool = False

    def __init__(self, topic: str, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(topic)
        self.lcm = CborLCM(**kwargs)

    def cbor_encode(self) -> dict[str, Any]:
        return {"topic": self.topic, **self.lcm.config.model_dump(exclude={"lcm"})}

    def broadcast(self, _: Stream[T] | None, msg: T) -> None:
        if not self._started:
            self.start()

        self.lcm.publish(self.topic, msg)

    def subscribe(
        self, callback: Callable[[T], Any], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        return self.lcm.subscribe(LCMTopic(self.topic), lambda msg, topic: callback(msg))

    def start(self) -> None:
        self.lcm.start()
        self._started = True

    def stop(self) -> None:
        self.lcm.stop()
        self._started = False


class LCMTransport(PubSubTransport[T]):
    _started: bool = False

    def __init__(self, topic: str, type: type, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(LCMTopic(topic, type))
        if not hasattr(self, "lcm"):
            self.lcm = LCM(**kwargs)

    def start(self) -> None:
        self.lcm.start()
        self._started = True

    def stop(self) -> None:
        self.lcm.stop()
        self._started = False

    def cbor_encode(self) -> dict[str, Any]:
        return {
            "topic": self.topic.topic,
            "type": self.topic.lcm_type,
            **self.lcm.config.model_dump(exclude={"lcm"}),
        }

    def broadcast(self, _, msg) -> None:  # type: ignore[no-untyped-def]
        if not self._started:
            self.start()

        self.lcm.publish(self.topic, msg)

    def broadcast_if_current(self, stream: Out[T], value: T, cancelled: Callable[[], bool]) -> None:
        # A slow drive encoder must not hold up the watchdog's stop.
        encoded = self.lcm.encode(cast("DimosMsg", value), self.topic)
        with stream._send_lock:
            if not self._started:
                self.start()
            if not cancelled():
                self.lcm.publish_bytes(self.topic, encoded)

    def subscribe(
        self, callback: Callable[[T], Any], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        return self.lcm.subscribe(self.topic, lambda msg, topic: callback(msg))  # type: ignore[arg-type]


class JpegLcmTransport(LCMTransport):  # type: ignore[type-arg]
    def __init__(self, topic: str, type: type, **kwargs) -> None:  # type: ignore[no-untyped-def]
        from dimos.protocol.pubsub.impl.jpeg_lcm import (
            JpegLCM,
        )  # ~330ms: deferred to avoid pulling in Image/cv2/rerun

        self.lcm = JpegLCM(**kwargs)  # type: ignore[assignment]
        super().__init__(topic, type)

    def start(self) -> None:
        self.lcm.start()
        self._started = True

    def stop(self) -> None:
        self.lcm.stop()
        self._started = False


class ROSTransport(PubSubTransport[DimosMsg]):
    _ros: DimosROS | None = None

    def __init__(self, topic: str, msg_type: type[DimosMsg]) -> None:
        # rclpy (about 0.1 s with rospubsub): only loaded when a ROSTransport exists.
        from dimos.protocol.pubsub.impl.rospubsub import ROSTopic

        super().__init__(ROSTopic(topic, msg_type))

    def cbor_encode(self) -> dict[str, Any]:
        return {"topic": self.topic.topic, "msg_type": self.topic.msg_type}

    def broadcast(self, _: Stream[DimosMsg] | None, msg: DimosMsg) -> None:
        if self._ros is None:
            self.start()
            assert self._ros is not None  # for type narrowing
        self._ros.publish(self.topic, msg)

    def subscribe(
        self, callback: Callable[[DimosMsg], Any], selfstream: Stream[DimosMsg] | None = None
    ) -> Callable[[], None]:
        if self._ros is None:
            self.start()
            assert self._ros is not None  # for type narrowing
        return self._ros.subscribe(self.topic, lambda msg, topic: callback(msg))

    def start(self) -> None:
        if self._ros is None:
            from dimos.protocol.pubsub.impl.rospubsub import DimosROS  # rclpy: see __init__

            self._ros = DimosROS()
            self._ros.start()

    def stop(self) -> None:
        if self._ros is not None:
            self._ros.stop()
            self._ros = None


# find_spec instead of importing: cyclonedds (the optional dds extra) is only
# imported when a DDSTransport is built.
DDS_AVAILABLE = importlib.util.find_spec("cyclonedds") is not None


class DDSTransport(PubSubTransport[T]):
    def __init__(self, topic: str, type: type, qos: Any = None, **kwargs) -> None:  # type: ignore[no-untyped-def]
        # cyclonedds: see DDS_AVAILABLE.
        from cyclonedds.qos import Qos

        from dimos.protocol.pubsub.impl.ddspubsub import DDS, Topic as DDSTopic

        super().__init__(DDSTopic(topic, type))
        if isinstance(qos, dict):  # the wire form cbor_encode() produces
            qos = Qos.fromdict(qos)
        self.dds = DDS(qos=qos, **kwargs)
        self._started: bool = False
        self._start_lock = threading.RLock()

    def cbor_encode(self) -> dict[str, Any]:
        qos = self.dds.qos
        return {
            "topic": self.topic.name,
            "type": self.topic.data_type,
            "qos": qos.asdict() if qos is not None else None,  # type: ignore[no-untyped-call]
            **self.dds.config.model_dump(),
        }

    def start(self) -> None:
        with self._start_lock:
            if not self._started:
                self.dds.start()
                self._started = True

    def stop(self) -> None:
        with self._start_lock:
            if self._started:
                self.dds.stop()
                self._started = False

    def broadcast(self, _, msg) -> None:  # type: ignore[no-untyped-def]
        if not self._started:
            self.start()
        self.dds.publish(self.topic, msg)

    def subscribe(
        self, callback: Callable[[T], None], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        return self.dds.subscribe(self.topic, lambda msg, topic: callback(msg))


M = TypeVar("M", bound=DimosMsg)


class WebRTCTransport(PubSubTransport[M]):
    """Transport over WebRTC DataChannels.

    Subclasses bind a backend by setting ``_config_cls``; the base class can
    also be used directly with an explicit ``config``. Two modes:

    * **Raw bytes** (``msg_type=None``): messages pass through as ``bytes``.
    * **Typed LCM** (``msg_type=SomeMsg``): LCM-encoded on ``broadcast()``,
      LCM-decoded on ``subscribe()`` (foreign types on the shared channel are skipped) — so multiple
      transports sharing one multiplexed DataChannel each receive only
      their own message type.

    The transport itself holds no connection: the ``config`` (a pydantic model
    that crosses process boundaries as data) resolves to a per-process
    singleton provider on first use, so transports survive the trip into module
    worker processes and all transports in a process share one session.
    ``stop()`` intentionally leaves the shared provider running (it is
    process-scoped).
    """

    _config_cls: type[ProviderConfig]
    _config: ProviderConfig
    _started: bool = False

    def __init__(
        self,
        topic: str,
        msg_type: type[M] | None = None,
        *,
        config: ProviderConfig | None = None,
        **config_kwargs: Any,
    ) -> None:
        super().__init__(topic)
        self._msg_type = msg_type
        self._config = config or self._config_cls(**config_kwargs)
        self._pubsub: WebRTCPubSub | None = None
        # Guards first-use init: concurrent subscribe()/broadcast() must not
        # construct two WebRTCPubSub wrappers (one would silently orphan any
        # subscribe_all state). Never serialized: cbor_decode rebuilds via the
        # constructor.
        self._init_lock = threading.Lock()

    def cbor_encode(self) -> dict[str, Any]:
        return {"topic": self.topic, "msg_type": self._msg_type, "config": self._config}

    def broadcast(self, _: Stream[M] | None, msg: M) -> None:
        if not self._started:
            self.start()
        assert self._pubsub is not None
        data = msg.lcm_encode() if self._msg_type is not None else msg
        self._pubsub.publish(self.topic, data)  # type: ignore[arg-type]

    def subscribe(
        self, callback: Callable[[M], None], selfstream: Stream[M] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        assert self._pubsub is not None

        if self._msg_type is not None:
            msg_type = self._msg_type

            def _typed_cb(data: bytes, _topic: str) -> None:
                # The channel is multiplexed (e.g. the browser sends Twists and
                # Poses on cmd_unreliable); lcm_decode verifies the wire
                # fingerprint and raises on other types — skip those.
                try:
                    msg = msg_type.lcm_decode(data)
                except ValueError:
                    return
                callback(msg)  # type: ignore[arg-type]

            return self._pubsub.subscribe(self.topic, _typed_cb)
        return self._pubsub.subscribe(self.topic, lambda msg, _topic: callback(msg))  # type: ignore[arg-type]

    def start(self) -> None:
        with self._init_lock:
            if self._pubsub is None:
                self._pubsub = WebRTCPubSub(provider=self._config.provider())
            self._pubsub.start()
            self._started = True

    def stop(self) -> None:
        self._started = False


class CloudflareTransport(WebRTCTransport[M]):
    """WebRTC via the hosted teleop broker + Cloudflare Realtime SFU.

    Config kwargs flow into :class:`BrokerConfig`; unset fields fall back to
    the blueprint config flow (``--transports.broker.<field>=...`` or the
    ``TRANSPORTS__BROKER__<FIELD>=...`` env form).

    Blueprint usage::

        unitree_go2_hosted = unitree_go2_basic.transports({
            ("cmd_vel", Twist): CloudflareTransport.spec("cmd_unreliable", TwistStamped),
            ("color_image", Image): CloudflareVideoTransport.spec(),
        })
    """

    _config_cls = BrokerConfig


class _ProviderTransport(Transport[T]):
    """Shared plumbing for media transports backed by a WebRTC provider.

    Subclasses bind a backend by setting ``_config_cls``; a class can also be
    used directly with an explicit ``config``.
    """

    _config_cls: type[ProviderConfig]
    _config: ProviderConfig

    def __init__(self, *, config: ProviderConfig | None = None, **config_kwargs: Any) -> None:
        self._config = config or self._config_cls(**config_kwargs)

    # Constructor kwargs, like PubSubTransport.cbor_encode.
    def cbor_encode(self) -> dict[str, Any]:
        return {"config": self._config}

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> _ProviderTransport[Any]:
        return cls(**data)

    def stop(self) -> None:
        pass  # shared provider is process-scoped (see WebRTCTransport.stop)


class WebRTCVideoTransport(_ProviderTransport[Any]):
    """Robot camera → remote viewer as a WebRTC video track (provider-agnostic).

    ``broadcast()`` feeds each Image into the shared provider's sendonly media
    track — the same provider/PeerConnection the DataChannel transports use
    (identical config resolves to the same per-process singleton). Session
    negotiation of the track is the provider's job; any provider exposing
    ``set_video_frame()`` works. The remote side consumes RTP (e.g. the teleop
    web client pulling the track), so there is nothing to ``subscribe()`` to
    locally and subscribers get a no-op.
    """

    def start(self) -> None:
        pass  # provider starts lazily on first broadcast

    def broadcast(self, _: Stream[Any] | None, msg: Any) -> None:
        provider = self._config.provider()
        set_frame = getattr(provider, "set_video_frame", None)
        if set_frame is None:
            raise NotImplementedError(f"{type(provider).__name__} does not support media tracks")
        if not provider.is_connected:
            provider.start()
        set_frame(msg)

    def subscribe(
        self, callback: Callable[[Any], None], selfstream: Stream[Any] | None = None
    ) -> Callable[[], None]:
        logger.warning(
            "%s is publish-only on the robot; local subscriber gets no frames",
            type(self).__name__,
        )
        return lambda: None


class CloudflareVideoTransport(WebRTCVideoTransport):
    """Camera → teleop web client via the hosted broker (see WebRTCVideoTransport)."""

    _config_cls = BrokerConfig


class WebRTCAudioTransport(_ProviderTransport[AudioEvent]):
    """Remote operator audio received as decoded PCM audio events."""

    def start(self) -> None:
        provider = self._config.provider()
        if not provider.is_connected:
            provider.start()

    def broadcast(self, _: Stream[AudioEvent] | None, msg: AudioEvent) -> None:
        logger.warning("%s is subscribe-only; dropping local audio", type(self).__name__)

    def subscribe(
        self,
        callback: Callable[[AudioEvent], None],
        selfstream: Stream[AudioEvent] | None = None,
    ) -> Callable[[], None]:
        provider = self._config.provider()
        if not isinstance(provider, AudioProvider):
            raise NotImplementedError(f"{type(provider).__name__} does not support audio tracks")

        def _on_frame(pcm: bytes, sample_rate: int, channels: int) -> None:
            callback(
                AudioEvent(
                    data=np.frombuffer(pcm, dtype=np.int16).copy(),
                    sample_rate=sample_rate,
                    timestamp=time.time(),
                    channels=channels,
                )
            )

        provider.set_audio_frame_callback(_on_frame)
        try:
            if not provider.is_connected:
                provider.start()
        except BaseException:
            provider.set_audio_frame_callback(None)
            raise
        return lambda: provider.set_audio_frame_callback(None)


class CloudflareAudioTransport(WebRTCAudioTransport):
    """Operator microphone audio received through the hosted broker."""

    _config_cls = BrokerConfig


class ZenohTransport(PubSubTransport[T]):
    """Zenoh transport with LCM encoding for typed DimosMsg.

    Accepts either a plain topic string plus message type, or a full
    `ZenohTopic` carrying per-topic settings: `ZenohTransport(ZenohTopic("bla",
    Image, qos=...))`.
    """

    _started: bool = False

    def __init__(
        self,
        topic: str | ZenohTopic,
        type: type | None = None,
        qos: ZenohQoS | None = None,
        latched: bool = False,
        **kwargs: Any,
    ) -> None:
        if isinstance(topic, str):
            topic = ZenohTopic(topic, type, qos=qos, latched=latched)
        super().__init__(topic)
        self.zenoh = Zenoh(**kwargs)
        self._start_lock = threading.RLock()

    @property
    def channel(self) -> str:
        return cast("str", self.topic.key_expr)

    @property
    def publish_qos(self) -> dict[str, str] | None:
        qos = self.topic.qos
        return qos.to_wire() if qos is not None else None

    def cbor_encode(self) -> dict[str, Any]:
        return {
            "topic": self.topic.topic,
            "type": self.topic.lcm_type,
            "qos": self.topic.qos,
            "latched": self.topic.latched,
        }

    def start(self) -> None:
        with self._start_lock:
            if not self._started:
                self.zenoh.start()
                self._started = True

    def stop(self) -> None:
        with self._start_lock:
            if self._started:
                self.zenoh.stop()
                self._started = False

    def broadcast(self, _: Stream[T] | None, msg: T) -> None:
        if not self._started:
            self.start()
        self.zenoh.publish(self.topic, cast("DimosMsg", msg))

    def broadcast_latched(self, stream: Out[T], value: T) -> None:
        if not self._started:
            self.start()
        self.zenoh.publish(replace(self.topic, latched=True), cast("DimosMsg", value))

    def subscribe_latched(self, callback: Callable[[T], None]) -> Callable[[], None]:
        """Receive the last retained value and all live traffic on the same key."""
        if not self._started:
            self.start()
        return self.zenoh.subscribe(
            replace(self.topic, latched=True), lambda msg, topic: callback(cast("T", msg))
        )

    def broadcast_if_current(self, stream: Out[T], value: T, cancelled: Callable[[], bool]) -> None:
        if not self._started:
            self.start()
        encoded = self.zenoh.encode(cast("DimosMsg", value), self.topic)
        self.zenoh.publish_bytes(self.topic, encoded, cancelled)

    def subscribe(
        self, callback: Callable[[T], None], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        return self.zenoh.subscribe(self.topic, lambda msg, topic: callback(cast("T", msg)))


class pZenohTransport(PubSubTransport[T]):
    """Zenoh transport for values without an LCM form, CBOR-encoded.

    Accepts either a plain topic string or a full `ZenohTopic` carrying
    per-topic settings (QoS). `self.topic` stays the plain string.
    """

    _started: bool = False

    def __init__(
        self,
        topic: str | ZenohTopic,
        qos: ZenohQoS | None = None,
        latched: bool = False,
        **kwargs: Any,
    ) -> None:
        self._zenoh_topic = (
            ZenohTopic(topic, qos=qos, latched=latched) if isinstance(topic, str) else topic
        )
        super().__init__(self._zenoh_topic.pattern)
        self.zenoh = CborZenoh(**kwargs)
        self._start_lock = threading.RLock()

    @property
    def channel(self) -> str:
        return self._zenoh_topic.key_expr

    @property
    def publish_qos(self) -> dict[str, str] | None:
        qos = self._zenoh_topic.qos
        return qos.to_wire() if qos is not None else None

    def cbor_encode(self) -> dict[str, Any]:
        return {
            "topic": self._zenoh_topic.topic,
            "qos": self._zenoh_topic.qos,
            "latched": self._zenoh_topic.latched,
        }

    def start(self) -> None:
        with self._start_lock:
            if not self._started:
                self.zenoh.start()
                self._started = True

    def stop(self) -> None:
        with self._start_lock:
            if self._started:
                self.zenoh.stop()
                self._started = False

    def broadcast(self, _: Stream[T] | None, msg: T) -> None:
        if not self._started:
            self.start()
        self.zenoh.publish(self._zenoh_topic, msg)

    def broadcast_latched(self, stream: Out[T], value: T) -> None:
        if not self._started:
            self.start()
        self.zenoh.publish(replace(self._zenoh_topic, latched=True), value)

    def subscribe(
        self, callback: Callable[[T], None], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        if not self._started:
            self.start()
        return self.zenoh.subscribe(self._zenoh_topic, lambda msg, topic: callback(msg))
