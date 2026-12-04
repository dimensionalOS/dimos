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

"""aioquic session internals for the relay bridge.

The quirks this module works around are documented in docs/web/protocol.md: the v5
robot hello rides an @control data frame on a one-shot bidi stream, the
relay's handshake and teleop replies ride datagrams (the relay may never
write on our bidi streams), subs snapshots arrive as @control frames on the
relay-opened robot control carrier (one reliable uni stream per session),
outgoing data frames are one-shot bidi streams, delivery pacing uses
`sender.is_finished` (ACK-based), and reset_stream is only ever called on ids
still present in `_quic._streams` within one event-loop turn (resetting a
discarded id corrupts aioquic's stream-id allocator).

Upgrade audit for the aioquic==1.3.0 pin:
* ``_quic._loss._pacer`` is replaced to bound bursts after window growth.
* ``_quic._streams_finished`` must only need ``add`` and membership tests.
* Completed HTTP/3 records are removed from ``h3._stream``.
* Sender ``_buffer_start``/``_buffer_stop`` track ACK progress and byte bounds.
* Reset releases ``sender._buffer``; ``on_data_delivery`` must ignore reset senders.
* ``datagram_received``/``transmit`` overrides batch flushes while preserving timers.
Re-audit these together and run the real relay suites before changing the pin.
The aiortc==1.14.0 pin has its own audit list in topic_video.py (the private
sender keyframe hook and the pre-encoded packet path).
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable, Iterable, Iterator, MutableSet
import ssl
import time
from typing import cast

from aioquic.asyncio.protocol import QuicConnectionProtocol
from aioquic.h3.connection import H3_ALPN, ErrorCode, FrameType, H3Connection, StreamType
from aioquic.h3.events import (
    DatagramReceived,
    H3Event,
    HeadersReceived,
    WebTransportStreamDataReceived,
)
from aioquic.quic.configuration import QuicConfiguration
from aioquic.quic.events import ConnectionTerminated, QuicEvent, StreamDataReceived, StreamReset
from aioquic.quic.rangeset import RangeSet
from aioquic.quic.recovery import QuicPacketPacer

from dimos.utils.logging_config import setup_logger
from dimos.web.relay_bridge.protocol import (
    CONTROL_CHANNEL,
    MAX_CONTROL_PAYLOAD_BYTES,
    MAX_PUB_DATA_BYTES,
    MAX_RPC_BODY_BYTES,
    RPC_CHANNEL,
    ControlFrameReader,
    DataFrame,
    DataFrameStreamError,
    DataFrameStreamReader,
    Error,
    FrameHeader,
    Manifest,
    Msg,
    Pong,
    ProtocolError,
    Subs,
    Welcome,
    decode_datagram,
    encode_control_frame,
    encode_data_frame,
    encode_datagram,
)
from dimos.web.relay_bridge.topic_protocol import (
    MAX_TOPIC_GUARD_BYTES,
    MAX_TOPIC_PAYLOAD_BYTES,
    MAX_TOPIC_ROUTES,
    TOPIC_GUARD_CHANNEL,
    TOPIC_PUBLISH_CHANNEL,
)

logger = setup_logger()

# Received data frames waiting for the consumer; drop-oldest beyond either
# bound. The byte bound is what matters against a hostile/compromised relay:
# 256 frames of near-MAX_DATA_FRAME_BYTES would otherwise retain ~16 GiB.
_FRAME_QUEUE_MAX = 256
_FRAME_QUEUE_MAX_BYTES = 128 * 1024 * 1024

# Realistic payload caps for channels whose encoding is known from the
# watched robot's manifest (frames themselves carry no encoding);
# MAX_DATA_FRAME_BYTES stays the outer bound for everything else. Generous:
# a 4K quality-90 JPEG is ~4 MiB, a pose JSON object ~100 B, a compressed
# long-run costmap ~10-30 KB and a compressed office-sized voxel map ~100 KB
# (the caps leave room for pathological grids and clouds).
_MAX_PAYLOAD_BYTES = {
    "jpeg.v1": 8 * 1024 * 1024,
    "pose.json.v1": 64 * 1024,
    "costmap.zlib.v1": 8 * 1024 * 1024,
    "voxels.zlib.v1": 8 * 1024 * 1024,
}

# Relay-pushed control messages (subs snapshots, robots, manifest) waiting for
# the consumer; drop-oldest beyond this, except the one queued subs snapshot
# (see _queue_control_msg: since the carrier removed the periodic resend, an
# evicted snapshot would freeze subscriptions until the next set mutation).
_CONTROL_QUEUE_MAX = 64

# The relay's abort of its send half surfaces as a stream reset; also used
# when this side resets a stale latest-wins stream.
STALE_STREAM_ERROR_CODE = 0x01

# QUIC idle timeout offered by this side. Both peers take the minimum, so
# this also bounds how long the relay keeps a dead robot's id registered
# (aioquic's default of 60 s left a killed bridge locked out for the relay's
# 30 s). The relay's keepalive (3 s) keeps an idle session alive, and the
# application ping in wt_client notices a dead relay sooner than this.
IDLE_TIMEOUT_S = 10.0


class _FrameQueue:
    """Drop-oldest frame buffer bounded by frame count and total payload bytes.

    Single event loop only (put from the protocol callback, get from the
    consumer task), so the plain byte counter is safe.
    """

    def __init__(self, max_frames: int, max_bytes: int, *, drop_oldest: bool = True) -> None:
        self._queue: asyncio.Queue[DataFrame] = asyncio.Queue()
        self._max_frames = max_frames
        self._max_bytes = max_bytes
        self._drop_oldest = drop_oldest
        self.bytes = 0
        self.dropped = 0

    def qsize(self) -> int:
        return self._queue.qsize()

    def put_nowait(self, frame: DataFrame) -> None:
        """Enqueue, evicting oldest frames until both bounds hold (a single
        frame over the byte bound still enqueues once it is alone)."""
        frame.received_at = time.monotonic()
        size = len(frame.payload)
        if not self._drop_oldest and (
            self._queue.qsize() >= self._max_frames or self.bytes + size > self._max_bytes
        ):
            raise BufferError("reliable publication queue overflow")
        while self._queue.qsize() > 0 and (
            self._queue.qsize() >= self._max_frames or self.bytes + size > self._max_bytes
        ):
            self.bytes -= len(self._queue.get_nowait().payload)
            self.dropped += 1
        self._queue.put_nowait(frame)
        self.bytes += size

    async def get(self) -> DataFrame:
        frame = await self._queue.get()
        self.bytes -= len(frame.payload)
        return frame


def make_quic_configuration(insecure: bool, cafile: str | None = None) -> QuicConfiguration:
    config = QuicConfiguration(
        is_client=True,
        alpn_protocols=H3_ALPN,
        # Required: without it the relay's H3_DATAGRAM setting kills the
        # session at SETTINGS time.
        max_datagram_frame_size=65536,
        idle_timeout=IDLE_TIMEOUT_S,
    )
    if insecure:
        config.verify_mode = ssl.CERT_NONE
    if cafile is not None:
        # Replaces certifi's bundle (aioquic loads that only when no location
        # is given): the relay's private CA, e.g. mkcert's root.
        config.load_verify_locations(cafile=cafile)
    return config


class _FinishedStreams(MutableSet[int]):
    """Compact aioquic's closed-stream tombstones without forgetting any ID.

    QUIC assigns four interleaved monotonic ID families. Completed runs in
    each family occupy one interval; holes correspond to unfinished streams,
    which are already bounded by QUIC flow control. aioquic 1.3 only adds to
    and checks membership in this set. A normal Python set grew per video
    frame for the entire connection lifetime.
    """

    def __init__(self, values: Iterable[int] = ()) -> None:
        self._families = [RangeSet() for _ in range(4)]
        self._count = 0
        for value in values:
            self.add(value)

    def __contains__(self, value: object) -> bool:
        return isinstance(value, int) and value >= 0 and value // 4 in self._families[value % 4]

    def __iter__(self) -> Iterator[int]:
        for family, intervals in enumerate(self._families):
            for interval in intervals:
                for ordinal in interval:
                    yield ordinal * 4 + family

    def __len__(self) -> int:
        return self._count

    @property
    def range_count(self) -> int:
        return sum(len(family) for family in self._families)

    def add(self, value: int) -> None:
        if value < 0:
            raise ValueError("negative QUIC stream ID")
        if value not in self:
            self._families[value % 4].add(value // 4)
            self._count += 1

    def discard(self, value: int) -> None:
        if value in self:
            self._families[value % 4].subtract(value // 4, value // 4 + 1)
            self._count -= 1


class _PacketPacer(QuicPacketPacer):
    """Keep aioquic 1.3's burst budget consistent with its packet-time floor.

    Upstream floors packet_time at one microsecond but computes bucket_max
    from the unfloored rate. On a low-RTT link, a growing congestion window
    therefore shrinks the burst from sixteen packets towards zero. A healthy
    long-lived media connection progressively stalls despite ample credit.
    Use the actual packet time for burst credit. Non-loopback connections keep
    the upstream sixteen-packet cap; loopback can use thirty-two to avoid
    splitting small event batches across native send wake-ups. The window's
    quarter-window limit, congestion control and per-packet pacing still apply.
    """

    def __init__(self, *, max_datagram_size: int, max_burst_packets: int = 16) -> None:
        super().__init__(max_datagram_size=max_datagram_size)
        self._max_burst_packets = max_burst_packets

    def update_rate(self, congestion_window: int, smoothed_rtt: float) -> None:
        credit = self.bucket_time
        super().update_rate(congestion_window, smoothed_rtt)
        assert self.packet_time is not None
        packets = max(
            2.0, min(congestion_window // 4 / self._max_datagram_size, self._max_burst_packets)
        )
        self.bucket_max = packets * self.packet_time
        # super() clamps against its temporary, unfloored bucket. Preserve
        # already-earned credit, bounded by our corrected allowance instead.
        self.bucket_time = min(credit, self.bucket_max)


class SessionProtocol(QuicConnectionProtocol):
    """One WebTransport session (CONNECT + datagram control + data streams)."""

    def __init__(self, *args: object, packet_burst: int = 16, **kwargs: object) -> None:
        super().__init__(*args, **kwargs)  # type: ignore[arg-type]
        self._quic._loss._pacer = _PacketPacer(
            max_datagram_size=self._quic._max_datagram_size, max_burst_packets=packet_burst
        )
        self.finished_streams = _FinishedStreams(self._quic._streams_finished)
        # Pinned aioquic 1.3 declares a concrete set, but uses only the set
        # operations above. Keep its late-packet rejection semantics intact.
        self._quic._streams_finished = cast("set[int]", self.finished_streams)
        self.h3 = H3Connection(self._quic, enable_webtransport=True)
        self.session_ready = asyncio.Event()
        self.welcomed = asyncio.Event()
        # Set when the QUIC connection terminates. Public mirror of the
        # base class's private _closed (see wait_closed()); producers and the
        # delivery waiters consult it so they stop the moment the relay dies.
        self.closed = asyncio.Event()
        self.relay_error: Error | None = None
        self.frames = _FrameQueue(_FRAME_QUEUE_MAX, _FRAME_QUEUE_MAX_BYTES)
        self.topic_publications = _FrameQueue(64, 32 * 1024 * 1024, drop_oldest=False)
        self.topic_guard_frames = _FrameQueue(512, 6 * 1024 * 1024, drop_oldest=False)
        self.frames_oversized = 0
        # Control messages plus, on the robot leg, forwarded publish frames
        # (tx DataFrames from the carrier) - one ordered consumer queue.
        self.control_msgs: asyncio.Queue[Msg | DataFrame] = asyncio.Queue(
            maxsize=_CONTROL_QUEUE_MAX
        )
        self.control_dropped = 0
        self.control_invalid = 0
        # Robot role (set by RelayClient.connect): incoming uni streams are
        # the relay-opened control carrier, a control dependency - corruption,
        # reset, or an end of one fails the session instead of poisoning or
        # dropping the stream (see _carrier_stream).
        self.incoming_is_carrier: bool = False
        # Robot role: receives every @rpc frame (a page's module call) as it
        # arrives. Not queued with control: a call is never dropped.
        self.on_rpc: Callable[[DataFrame], None] | None = None
        self.control_must_not_drop = False
        self.session_id: int | None = None
        self._pong_waiters: dict[int | float, asyncio.Future[Pong]] = {}
        self._frame_readers: dict[int, DataFrameStreamReader | None] = {}
        # ch -> encoding, learned from manifest messages; arms the
        # per-encoding payload caps in _MAX_PAYLOAD_BYTES.
        self._encodings: dict[str, str] = {}
        # Woken on every received datagram (ACKs move stream delivery
        # forward only then): the latest-wins pump waits here instead of
        # polling. See wait_delivery_progress.
        self._delivery_waiters: list[asyncio.Future[None]] = []
        self._delivery_listeners: set[Callable[[], None]] = set()
        self._control_stream: int | None = None
        self._control_reader = ControlFrameReader()

    @property
    def has_control_stream(self) -> bool:
        return self._control_stream is not None

    def open_control_stream(self) -> int:
        """The viewer's persistent control stream, the browser SDK's lane.

        Its hello and every later control message ride it, and the relay
        answers on it. Datagrams cap control at one packet, which a
        topic_sources snapshot carrying profile options already exceeds.
        """
        assert self.session_id is not None
        if self._control_stream is None:
            self._control_stream = self.h3.create_webtransport_stream(
                self.session_id, is_unidirectional=False
            )
        return self._control_stream

    def send_control(self, msg: Msg) -> None:
        if self._control_stream is None:
            raise ConnectionError("viewer control stream not open")
        self._quic.send_stream_data(self._control_stream, encode_control_frame(msg))
        self.transmit()

    def open_session(self, authority: str, path: str) -> None:
        self.session_id = self._quic.get_next_available_stream_id()
        self.h3.send_headers(
            self.session_id,
            [
                (b":method", b"CONNECT"),
                (b":protocol", b"webtransport"),
                (b":scheme", b"https"),
                (b":authority", authority.encode()),
                (b":path", path.encode()),
            ],
            end_stream=False,
        )
        self.transmit()

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:  # type: ignore[override]
        # Process inbound control immediately, then build outgoing packets
        # once for the datagrams delivered in this event-loop turn. aioquic's
        # default builds packets after every ACK, including empty builds.
        self._quic.receive_datagram(data, addr, now=self._loop.time())
        self._process_events()
        self._transmit_soon()
        self._wake_delivery_waiters()

    def transmit(self) -> None:
        # An explicit control/media flush can precede the scheduled ACK flush.
        # Cancel that callback so it cannot repeat the same packet build.
        if self._transmit_task is not None:
            self._transmit_task.cancel()
        super().transmit()

    def error_received(self, exc: Exception) -> None:
        """Fail immediately on connection refusal from the connected UDP socket.

        Other socket errors can be transient; keepalive and the idle timeout
        decide whether the relay is still reachable. Guard against re-entry
        when transmitting the close reports another socket error.
        """
        if self.closed.is_set():
            return
        if not isinstance(exc, ConnectionRefusedError):
            logger.warning("relay UDP socket error", error=str(exc))
            return
        self.fail_session(f"socket error: {exc}")
        self.transmit()  # emits the close and arms the drain timer

    def quic_event_received(self, event: QuicEvent) -> None:
        if isinstance(event, ConnectionTerminated):
            self.closed.set()
            self._wake_delivery_waiters()
        elif isinstance(event, StreamReset):
            # aioquic's H3 layer ignores resets, and the relay ends every
            # latest stream with one (reap, dispose, or teardown): without
            # this pop the reader map grows by one entry per latest stream.
            # A partial frame in that reader is stale by definition.
            self._frame_readers.pop(event.stream_id, None)
            # aioquic 1.3 also leaves its HTTP/3 parser record behind on a
            # reset. The receive direction is terminal; no future bytes can
            # need that parser, even if our send direction is still draining.
            self.h3._stream.pop(event.stream_id, None)
            if self._carrier_stream(event.stream_id):
                self.fail_session(f"carrier stream {event.stream_id} reset")
        elif isinstance(event, StreamDataReceived) and event.stream_id == self._control_stream:
            # The relay answers on the bidi stream this client opened. aioquic's
            # H3 layer never surfaces the receive half of such a stream as
            # WebTransport data, so the control frames are read here directly.
            try:
                messages = self._control_reader.push(event.data)
            except ProtocolError as error:
                self.fail_session(f"control stream framing: {error}")
                return
            for message in messages:
                self._control_msg_received(message)
            return
        for h3_event in self.h3.handle_event(event):
            self._h3_event_received(h3_event)
        if isinstance(event, StreamDataReceived) and event.end_stream:
            stream = self.h3._stream.get(event.stream_id)
            if (
                stream is not None
                and event.stream_id != self.session_id
                and (
                    stream.stream_type == StreamType.WEBTRANSPORT
                    or stream.frame_type == FrameType.WEBTRANSPORT_STREAM
                    # Our outbound bidi streams carry one-way WT frames. Deno
                    # FINs their unused receive half, sometimes with no preamble.
                    or event.stream_id % 4 == 0
                )
            ):
                # H3Stream.is_ended requires both HTTP send/receive flags;
                # raw WebTransport writes never set its HTTP send flag.
                # Retire after handle_event's context manager has finished.
                self.h3._stream.pop(event.stream_id, None)

    def _carrier_stream(self, stream_id: int) -> bool:
        """True when `stream_id` is the relay-opened control carrier.

        On the robot leg the only server-initiated uni streams (id % 4 == 3)
        are the carrier, and the relay never replaces one: corruption, reset,
        or an end while the connection lives has no recovery path, so it must
        fail the session (a half-alive session would keep stale subscriptions
        forever). Never true for the robot's own bidi streams, whose receive
        half the relay routinely aborts (RESET) on accept, nor on viewer
        legs, where relay-opened uni data streams end routinely.
        """
        return self.incoming_is_carrier and stream_id % 4 == 3

    def _h3_event_received(self, event: H3Event) -> None:
        if isinstance(event, HeadersReceived) and event.stream_id == self.session_id:
            status = dict(event.headers).get(b":status")
            if status == b"200":
                self.session_ready.set()
            else:
                logger.warning(f"WebTransport CONNECT rejected: {event.headers}")
        elif isinstance(event, DatagramReceived):
            msg = decode_datagram(event.data)
            if msg is not None:
                self._control_msg_received(msg)
        elif isinstance(event, WebTransportStreamDataReceived):
            self._stream_data_received(event.stream_id, event.data, event.stream_ended)

    @property
    def frames_dropped(self) -> int:
        return self.frames.dropped

    def _control_msg_received(self, msg: Msg) -> None:
        if isinstance(msg, Welcome):
            self.welcomed.set()
        elif isinstance(msg, Error) and msg.requestId is not None:
            # Correlated publish failure: addressed to one request, not the
            # session, so it joins the consumer queue - it must neither
            # overwrite the handshake error slot nor unblock a hello() waiter.
            self._queue_control_msg(msg)
        elif isinstance(msg, Error):
            logger.warning(f"relay error: {msg.code}: {msg.message}")
            self.relay_error = msg
            self.welcomed.set()  # unblock hello() waiters; they check relay_error
        elif isinstance(msg, Pong):
            waiter = self._pong_waiters.pop(msg.n, None)
            if waiter is not None and not waiter.done():
                waiter.set_result(msg)
        else:
            if isinstance(msg, Manifest) and msg.manifest is not None:
                # The nested manifest is an opaque raw record at this layer;
                # pick the encodings out defensively (payload caps are a
                # safety net, not a validator).
                channels = msg.manifest.get("channels")
                if isinstance(channels, list):
                    self._encodings.update(
                        {
                            c["ch"]: c["encoding"]
                            for c in channels
                            if isinstance(c, dict)
                            and isinstance(c.get("ch"), str)
                            and isinstance(c.get("encoding"), str)
                        }
                    )
            # Session messages (subs snapshots, robots, manifest, ...) go to
            # the consumer queue; see RelayClient.control_messages().
            self._queue_control_msg(msg)

    def enable_topic_provider(self) -> None:
        """Reserve the bounded reconnect burst before sending a provider hello.

        The relay can reopen every route at once, followed by activations while
        Zenoh declarations are still pending. Keep room for both plus unrelated
        control traffic, without changing the legacy bridge's drop-oldest queue.
        """
        if self.control_must_not_drop:
            return
        queued = self._drain_control_msgs()
        self.control_msgs = asyncio.Queue(maxsize=2 * MAX_TOPIC_ROUTES + _CONTROL_QUEUE_MAX)
        for message in queued:
            self.control_msgs.put_nowait(message)
        self.control_must_not_drop = True

    def _queue_control_msg(self, msg: Msg | DataFrame) -> None:
        """Bounded drop-oldest enqueue that never loses subscription state.

        A subs snapshot is full state with no resend since the carrier: a new
        one supersedes any queued one (so at most one is ever queued, not
        counted as a drop), and overflow eviction skips it - evicting the
        snapshot under a teleop flood would freeze subscriptions until the
        next set mutation. Forwarded publish frames (DataFrames) are ordinary
        eviction victims: the relay's publish_timeout settles an evicted one.
        All same-loop and await-free, so getters cannot observe the
        drain-and-requeue.
        """
        if isinstance(msg, Subs):
            for queued in self._drain_control_msgs():
                if not isinstance(queued, Subs):
                    self.control_msgs.put_nowait(queued)
        if self.control_msgs.full():
            if self.control_must_not_drop:
                self.fail_session("topic provider control queue overflow")
                return
            msgs = self._drain_control_msgs()
            # A victim always exists: at most one queued Subs (coalesced
            # above) among _CONTROL_QUEUE_MAX messages.
            del msgs[next(i for i, m in enumerate(msgs) if not isinstance(m, Subs))]
            self.control_dropped += 1
            for queued in msgs:
                self.control_msgs.put_nowait(queued)
        self.control_msgs.put_nowait(msg)

    def _drain_control_msgs(self) -> list[Msg | DataFrame]:
        msgs: list[Msg | DataFrame] = []
        while not self.control_msgs.empty():
            msgs.append(self.control_msgs.get_nowait())
        return msgs

    def _stream_data_received(self, stream_id: int, data: bytes, ended: bool) -> None:
        # A latest stream carries one frame; a reliable channel's persistent
        # stream carries them back to back, so frames dispatch on byte count
        # (the peer's FIN can be seconds late). None poisons a stream that
        # produced a bad frame: framing is unrecoverable mid-stream.
        if self.control_must_not_drop:
            # A topic provider receives only two persistent uni streams.
            # Include all partial readers, before extending a bytearray.
            buffered = sum(r.buffered_bytes for r in self._frame_readers.values() if r is not None)
            if (len(self._frame_readers) >= 8 and stream_id not in self._frame_readers) or (
                buffered + len(data) > 16 * 1024 * 1024
            ):
                self.fail_session("topic ingress limit")
                return
        reader = self._frame_readers.get(stream_id)
        if stream_id not in self._frame_readers:
            if self.control_must_not_drop:
                reader = DataFrameStreamReader(MAX_TOPIC_PAYLOAD_BYTES)
            elif self.incoming_is_carrier:
                # RPC arguments are the largest payload the relay can send to a robot.
                reader = DataFrameStreamReader(MAX_RPC_BODY_BYTES)
            else:
                reader = DataFrameStreamReader()
        if reader is not None:
            self._frame_readers[stream_id] = reader
            corrupt = False
            try:
                frames = reader.push(data)
            except DataFrameStreamError as e:
                # Frames decoded before the corruption still count; the
                # stream itself is unrecoverable.
                logger.warning(f"bad data frame on stream {stream_id}: {e}")
                frames = e.frames
                self._frame_readers[stream_id] = None
                corrupt = True
            except Exception:
                # Network ingress: no decoder bug may escape into aioquic's
                # datagram callback and tear down the whole session.
                logger.exception(f"unexpected error decoding data frame on stream {stream_id}")
                frames = []
                self._frame_readers[stream_id] = None
            for frame in frames:
                if frame.header.ch in (TOPIC_PUBLISH_CHANNEL, TOPIC_GUARD_CHANNEL):
                    guarded = frame.header.ch == TOPIC_GUARD_CHANNEL
                    if not self.control_must_not_drop or len(frame.payload) > (
                        MAX_TOPIC_GUARD_BYTES if guarded else MAX_TOPIC_PAYLOAD_BYTES
                    ):
                        self.fail_session("unauthorized or oversized topic publication")
                        return
                    try:
                        queue = self.topic_guard_frames if guarded else self.topic_publications
                        queue.put_nowait(frame)
                    except BufferError:
                        self.fail_session("topic publication queue overflow")
                        return
                    continue
                if frame.header.ch == RPC_CHANNEL and self.on_rpc is not None:
                    try:
                        self.on_rpc(frame)
                    except Exception:
                        # Network ingress, as above: one call must not end the session.
                        logger.exception("unexpected error handling an RPC frame")
                    continue
                if frame.header.ch == CONTROL_CHANNEL:
                    # Robot control carrier frames feed the control consumer,
                    # never the data-frame queue (nothing drains it on the
                    # robot leg).
                    self._control_frame_received(frame)
                    continue
                if self._carrier_stream(stream_id):
                    # A non-control carrier frame is a forwarded publish (tx
                    # channel data); it joins the same ordered consumer. The
                    # relay caps serialized publish data, so an over-cap
                    # payload means a broken control path.
                    if len(frame.payload) > MAX_PUB_DATA_BYTES:
                        self.fail_session(
                            f"carrier tx payload is {len(frame.payload)} B (over the publish cap)"
                        )
                        return
                    self._queue_control_msg(frame)
                    continue
                limit = _MAX_PAYLOAD_BYTES.get(self._encodings.get(frame.header.ch, ""))
                if limit is not None and len(frame.payload) > limit:
                    self.frames_oversized += 1
                    logger.warning(
                        f"dropping {frame.header.ch} frame: {len(frame.payload)} B over "
                        f"the {limit} B cap for its encoding"
                    )
                    continue
                self.frames.put_nowait(frame)
            if corrupt and self._carrier_stream(stream_id):
                # The carrier is a control dependency: a poisoned carrier must
                # not leave a half-alive session with frozen subscriptions.
                self.fail_session(f"corrupt carrier framing on stream {stream_id}")
        if ended:
            self._frame_readers.pop(stream_id, None)
            if self._carrier_stream(stream_id):
                # Deno aborts, never FINs; an ended carrier is equally
                # unreplaceable (complete frames above dispatched first).
                self.fail_session(f"carrier stream {stream_id} ended")

    def _control_frame_received(self, frame: DataFrame) -> None:
        """One @control frame from the relay-opened control carrier: the
        payload reuses the datagram encoding and joins the normal control
        dispatch."""
        if len(frame.payload) > MAX_CONTROL_PAYLOAD_BYTES:
            # A compliant relay never sends one; the control path is broken.
            self.fail_session(f"@control payload is {len(frame.payload)} B (over the control cap)")
            return
        msg = decode_datagram(frame.payload)
        if msg is None:
            # Mirrors the relay's post-registration junk-control handling:
            # drop and count, keep the session.
            self.control_invalid += 1
            logger.warning("dropping undecodable @control payload")
            return
        self._control_msg_received(msg)

    def fail_session(self, reason: str) -> None:
        """Terminate the session (a control-path protocol violation, an
        unanswered keepalive, a socket error); the module's supervisor sees
        the close and reconnects.

        No transmit() here: the enclosing datagram_received transmits after
        event processing (the pattern aioquic's own H3 layer uses for
        ProtocolError closes). Callers outside that path must transmit the
        close themselves to arm the drain timer.
        Consumers gated on wait_closed() exit when ConnectionTerminated lands
        (<= ~3x PTO after a local close); the public `closed` event stops
        producers immediately.
        """
        if self.closed.is_set():
            return
        logger.error(f"failing relay session: {reason}")
        self._quic.close(error_code=ErrorCode.H3_GENERAL_PROTOCOL_ERROR, reason_phrase=reason)
        self.closed.set()
        self._wake_delivery_waiters()

    def send_msg(self, msg: Msg) -> None:
        assert self.session_id is not None
        self.h3.send_datagram(self.session_id, encode_datagram(msg))
        self.transmit()

    def register_pong_waiter(self, n: int) -> asyncio.Future[Pong]:
        waiter: asyncio.Future[Pong] = asyncio.get_running_loop().create_future()
        self._pong_waiters[n] = waiter
        return waiter

    def discard_pong_waiter(self, n: int) -> None:
        """Drop a pong waiter whose ping timed out (else it leaks forever)."""
        self._pong_waiters.pop(n, None)

    def send_frame(self, header: FrameHeader, payload: bytes) -> int:
        """One-shot bidi stream: whole frame + FIN in one call. Returns the stream id."""
        return self.send_frame_bytes(encode_data_frame(header, payload))

    def send_frame_bytes(self, frame: bytes) -> int:
        """Send a pre-encoded bounded frame on an independent latest stream."""
        assert self.session_id is not None
        stream_id = self.h3.create_webtransport_stream(self.session_id, is_unidirectional=False)
        self._quic.send_stream_data(stream_id, frame, end_stream=True)
        self.transmit()
        return stream_id

    def stream_in_flight(self, stream_id: int) -> bool:
        """True until every byte and the FIN (or a reset) is ACKed.

        `sender.is_finished` is the precise per-stream delivery signal; the
        stream's presence in `_streams` lags actual delivery by hundreds of ms
        (discard also waits on the receive direction).
        """
        stream = self._quic._streams.get(stream_id)
        if stream is None:
            return False
        return not bool(stream.sender.is_finished)

    def open_ordered_stream(self) -> int:
        """A topic route owns this stream until unsubscribe/session loss."""
        assert self.session_id is not None
        return self.h3.create_webtransport_stream(self.session_id, is_unidirectional=False)

    def write_ordered_stream(self, stream_id: int, frame: bytes) -> int:
        """Append without FIN. Returns end offset for cumulative ACK accounting."""
        stream = self._quic._streams.get(stream_id)
        if stream is None or stream.sender.is_finished or self.closed.is_set():
            raise ConnectionError("ordered topic stream closed")
        self._quic.send_stream_data(stream_id, frame, end_stream=False)
        return int(stream.sender._buffer_stop)

    def ordered_stream_offsets(self, stream_id: int) -> tuple[int, int]:
        """Contiguously ACKed / written offsets in pinned aioquic 1.3.

        Sender storage retains bytes until contiguous ACK, including lost and
        flow-control-blocked bytes. Merely calling send_stream_data is not drain.
        """
        stream = self._quic._streams.get(stream_id)
        if stream is None or stream.sender.is_finished or self.closed.is_set():
            raise ConnectionError("ordered topic stream closed")
        return int(stream.sender._buffer_start), int(stream.sender._buffer_stop)

    def reset_ordered_stream(self, stream_id: int) -> None:
        """Cancel and discard topic bytes even before the RESET is ACKed.

        aioquic 1.3 retains sender payload storage on reset. Its delivery
        callback ignores data ACK/loss after reset, so the unused buffer can
        be released without changing offsets or RESET retransmission state.
        """
        stream = self._quic._streams.get(stream_id)
        if stream is None:
            return
        self._quic.reset_stream(stream_id, STALE_STREAM_ERROR_CODE)
        stream.sender._buffer.clear()
        self.transmit()

    def add_delivery_listener(self, listener: Callable[[], None]) -> None:
        self._delivery_listeners.add(listener)

    def remove_delivery_listener(self, listener: Callable[[], None]) -> None:
        self._delivery_listeners.discard(listener)

    def reset_if_in_flight(self, stream_id: int) -> bool:
        """Reset a stale stream. Membership check and reset happen in the same
        event-loop turn: aioquic's reset_stream() on a discarded id re-creates
        the stream and rewinds the stream-id allocator (see docs/web/protocol.md)."""
        if stream_id not in self._quic._streams:
            return False
        self._quic.reset_stream(stream_id, STALE_STREAM_ERROR_CODE)
        self.transmit()
        return True

    def _wake_delivery_waiters(self) -> None:
        for listener in tuple(self._delivery_listeners):
            listener()
        waiters, self._delivery_waiters = self._delivery_waiters, []
        for waiter in waiters:
            if not waiter.done():
                waiter.set_result(None)

    async def wait_delivery_progress(self, timeout: float | None) -> None:
        """Return once another datagram has been processed (so stream
        delivery may have advanced), the session closed, or `timeout` passed.
        Event-driven replacement for polling stream_in_flight()."""
        if self.closed.is_set():
            return
        waiter: asyncio.Future[None] = asyncio.get_running_loop().create_future()
        self._delivery_waiters.append(waiter)
        try:
            await asyncio.wait_for(waiter, timeout)
        except asyncio.TimeoutError:
            pass
        finally:
            if waiter in self._delivery_waiters:
                self._delivery_waiters.remove(waiter)

    async def wait_delivered(self, stream_id: int, timeout: float | None) -> bool:
        deadline = None if timeout is None else time.monotonic() + timeout
        while self.stream_in_flight(stream_id):
            remaining = None if deadline is None else deadline - time.monotonic()
            if self.closed.is_set() or (remaining is not None and remaining <= 0):
                return False
            await self.wait_delivery_progress(remaining)
        return True
