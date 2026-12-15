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

"""Wire-protocol mirror of web/shared/protocol.ts.

Pinned by the golden vectors in web/shared/fixtures/ (tested from both pytest
and deno test). Validation runs on pydantic; nothing here needs aioquic or the
rest of the [web] extra.

Framing (see docs/web/protocol.md for the upstream-bug rationale):
- Control stream frame: u32-LE length | UTF-8 JSON.
- Datagram: raw UTF-8 JSON, no length prefix.
- Data frame: u32-LE headerLen | u32-LE payloadLen | header JSON | payload.
  Latest channels send one frame per stream; a reliable channel packs its
  frames back to back on one persistent stream. Receivers count bytes and
  must never treat stream EOF as a message boundary (Deno 2.6.x delays FIN
  by up to ~1 s, and a persistent stream has no EOF between frames).
  Channel ids beginning with "@" are reserved for protocol control: the
  robot's hello rides an @control frame (datagram-encoded payload) on a
  one-shot bidi stream, and @-frames are never forwarded to viewers.

Validation policy (mirrored in protocol.ts): decoders validate shape strictly,
and receivers drop invalid or unknown messages -- a peer's bytes must never
kill a session. Framing-level corruption (absurd length prefixes) raises
ProtocolError and kills only the affected stream.
"""

from dataclasses import dataclass, field
import json
import struct
from typing import Annotated, Any, Literal

from pydantic import (
    BaseModel,
    BeforeValidator,
    ConfigDict,
    Field,
    TypeAdapter,
    ValidationError,
    ValidationInfo,
    field_validator,
    model_serializer,
)

from dimos.utils.logging_config import setup_logger

# Channel/manifest domain types live in manifest.py; re-exported here (the
# redundant aliases mark them as such for mypy) so protocol consumers keep a
# single import surface, mirroring protocol.ts.
from dimos.web.relay_bridge.manifest import (
    MAX_MANIFEST_ID_LEN as MAX_MANIFEST_ID_LEN,
    RESERVED_CHANNEL_PREFIX as RESERVED_CHANNEL_PREFIX,
    ChannelSpec as ChannelSpec,
    Delivery as Delivery,
    Dir as Dir,
    PanelSpec as PanelSpec,
    Publish as Publish,
)
from dimos.web.relay_bridge.topic_protocol import (
    MAX_MID_LEN as MAX_MID_LEN,
    MAX_SDP_LEN as MAX_SDP_LEN,
    TopicCapabilities,
    TopicCount,
    TopicMsg,
    TopicSource,
    TopicVersion,
)

logger = setup_logger()

# v7: WebRTC video signaling (rtc_ice, rtc_offer, rtc_answer) and
# video.webrtc.v1 track channels. An older peer would drop the unknown
# messages and show a video panel that never draws, hence the bump.
# v6 (amended, T12d): hello gains an optional `token` (a robot key or viewer
# token for a relay started with --auth-file) and the relay answers
# auth_failed; no bump: an older peer omits the field and an auth-on relay
# rejects it, an auth-off relay ignores it.
# v6: /api/info.wtUrl is a WebTransport base URL; clients append their role
# path. v5 advertised the complete /viewer endpoint.
# v5: the robot hello leaves datagrams (and their ~1100 B budget) and rides
# an @control data frame on a robot-opened one-shot bidi stream; channel ids
# beginning with "@" are reserved for protocol control; a robot datagram
# hello is rejected. Generic publish (amended into v5 pre-release):
# pub/pub_ack/pub_nack and the error requestId correlation; an older v5 peer
# drops the unknown messages, so a publish times out instead of misparsing.
# v4: the twist datagram gains vy (strafe) and the teleop
# lease messages (teleop_start/teleop_started/teleop_stop) enter the control
# plane; robot-bound twist/stop/teleop_start/teleop_stop carry the
# relay-stamped lease generation `gen` (amended into v4 pre-release: an
# older v4 peer without gen gets dead teleop, never unsafe motion). v3: the
# manifest travels as one opaque record nested in hello/manifest messages
# (v2 carried flat channels/panels fields, which a v2 peer would silently
# misread in both directions). v2: a reliable channel packs all its frames
# onto one persistent stream. Bump on any change an old peer would silently
# misparse.
# v8: authenticated topic sources, dynamic routes and ordered upstream streams.
# v9: module RPC. @rpc frames on their own persistent streams, hello.rpc.
PROTOCOL_VERSION = 9

# The reserved data-frame channel carrying robot-leg control messages (v5+:
# the robot's hello; the relay never forwards @-prefixed frames to viewers).
# The payload reuses the datagram encoding (raw UTF-8 JSON).
CONTROL_CHANNEL = "@control"

# Cap for an @control frame's payload, far below MAX_DATA_FRAME_BYTES: the
# relay enforces it before buffering the payload (pre-authentication frames
# must not allocate unbounded state) and the robot client refuses to send
# beyond it.
MAX_CONTROL_PAYLOAD_BYTES = 64 * 1024

# Cap for a pub message's serialized `data` JSON. The SDK checks it before
# sending; the relay enforces it independently (callers can bypass the SDK).
MAX_PUB_DATA_BYTES = 32 * 1024

# Module RPC (docs/web/rpc.md): a call and its result are @rpc data frames whose
# payload is CBOR, on persistent streams of their own. The viewer opens one
# that starts with the magic ("DIMR").
RPC_CHANNEL = "@rpc"
RPC_STREAM_MAGIC = 0x524D4944
MAX_RPC_BODY_BYTES = 16 * 1024 * 1024
MAX_RPC_METHOD_LEN = 256
# Bound for the id the relay gives a call on the robot leg: the viewer's own
# request id behind the viewer it came from.
MAX_RPC_TOKEN_LEN = 96
# The coordinator runs a module with these. No page may call them, declared or not:
# a module that a page stopped cannot be started again.
LIFECYCLE_METHODS = frozenset(
    {"build", "start", "stop", "on_system_modules", "on_system_modules_ready"}
)

# Bound for pub request ids (and the error requestId correlating a failure
# to its publish). Ids are opaque: the SDK sends random-prefix + counter,
# the relay forwards its own per-robot token robot-ward.
MAX_REQUEST_ID_LEN = 64

# Bound for hello.token (a robot key or viewer token, see web/relay/auth.ts).
MAX_TOKEN_LEN = 256

# MAX_SDP_LEN and MAX_MID_LEN live in topic_protocol.py, which the direct
# topic video signaling shares with the SFU messages here.
MAX_RTC_TRACKS = 8

# Reject absurd header lengths before allocating (mirrors protocol.ts).
MAX_HEADER_LEN = 65536

# Upper bound for a whole data frame; guards receivers against buffering a
# hostile/corrupt payloadLen (same constant as the relay's ingress cap).
MAX_DATA_FRAME_BYTES = 64 * 1024 * 1024

Role = Literal["robot", "viewer"]


class ProtocolError(ValueError):
    pass


class _WireModel(BaseModel):
    # strict: no coercion, so a bool or "1" is not a protocol number (mirrors
    # the typeof checks in protocol.ts). allow_inf_nan=False: Python's JSON
    # parser accepts NaN/Infinity where JSON.parse errors, so the mirror must
    # reject them explicitly -- and must refuse to encode them locally.
    model_config = ConfigDict(strict=True, allow_inf_nan=False)


# Number fields are `int | float`, not `float`: JSON has a single number type
# (booleans excluded above), and plain `float` would coerce ints and serialize
# seq=1 as 1.0, breaking byte-exact encoding against the golden fixtures.


class RobotInfo(_WireModel):
    id: str
    name: str
    model: str


# The manifest rides the wire as one opaque record: the transport checks
# only record-ness, and parse_manifest (manifest.py) is the single owner of
# its structure. Additive manifest changes therefore never touch the
# protocol or the relay, and a structurally-alien future manifest still
# reaches the domain parser (which reports unsupported_version) instead of
# being silently dropped here.
RobotManifest = dict[str, Any]


# Sentinel validation context passed by every wire-decode path: lets Hello
# tell wire input apart from local construction, mirroring `robot?: RobotInfo`
# in protocol.ts -- absent is fine, but neither encoder ever emits null, so an
# explicit null on the wire is a protocol violation. Locally, robot=None just
# means absent (and encoders omit None fields).
_WIRE_CTX: dict[str, Any] = {}


def _optional_reject_wire_null(value: Any, info: ValidationInfo) -> Any:
    if value is None and info.context is _WIRE_CTX:
        raise ValueError("explicit null (absent optional fields are omitted)")
    return value


# Optional wire scalars (teleop gen, pub clientTs, error requestId, hello
# token): absent is fine, never null on the wire (mirrors the absent-or-typed
# validators in protocol.ts).
_WireOptNumber = Annotated[int | float | None, BeforeValidator(_optional_reject_wire_null)]
_WireOptRequestId = Annotated[
    str | None,
    BeforeValidator(_optional_reject_wire_null),
    Field(min_length=1, max_length=MAX_REQUEST_ID_LEN),
]
# The bound sits on the str member: a constrained `str | None` rejects an
# explicit None (the client passes token=None when there is no key).
_WireOptToken = Annotated[
    Annotated[str, Field(max_length=MAX_TOKEN_LEN)] | None,
    BeforeValidator(_optional_reject_wire_null),
]


class RpcAccess(_WireModel):
    """What a robot lets pages call: the declared "Instance.method" names, or
    with `local` every RPC of every module (honoured by a loopback relay only)."""

    methods: list[Annotated[str, Field(min_length=1, max_length=MAX_RPC_METHOD_LEN)]]
    local: bool = False


class Hello(_WireModel):
    t: Literal["hello"] = "hello"
    v: int | float
    role: Role
    # role=robot only: identity + channel manifest, registered by the relay.
    robot: RobotInfo | None = None
    manifest: RobotManifest | None = None
    # Robot key or viewer token for a relay started with --auth-file.
    token: _WireOptToken = None
    topicSource: Annotated[TopicSource | None, BeforeValidator(_optional_reject_wire_null)] = None
    topicsVersion: Annotated[TopicVersion | None, BeforeValidator(_optional_reject_wire_null)] = (
        None
    )
    topicCapabilities: Annotated[
        TopicCapabilities | None, BeforeValidator(_optional_reject_wire_null)
    ] = None
    # role=robot only: the module RPCs a page may call.
    rpc: Annotated[RpcAccess | None, BeforeValidator(_optional_reject_wire_null)] = None

    @field_validator("robot", "manifest", mode="before")
    @classmethod
    def _reject_wire_null(cls, value: Any, info: ValidationInfo) -> Any:
        if value is None and info.context is _WIRE_CTX:
            raise ValueError("explicit null (absent optional fields are omitted)")
        return value


class Welcome(_WireModel):
    t: Literal["welcome"] = "welcome"
    v: int | float


class Ping(_WireModel):
    t: Literal["ping"] = "ping"
    n: int | float
    ts: int | float


class Pong(_WireModel):
    t: Literal["pong"] = "pong"
    n: int | float
    ts: int | float
    aborted: Annotated[TopicCount | None, BeforeValidator(_optional_reject_wire_null)] = None


class Error(_WireModel):
    t: Literal["error"] = "error"
    code: str
    message: str
    # Correlates a publish failure to its request (the viewer's own pub id);
    # absent on session-level errors.
    requestId: _WireOptRequestId = None


# Session messages (T2): robot registration, viewer watch + per-channel
# subscriptions, and the relay->robot subscription snapshot.
class Robots(_WireModel):
    t: Literal["robots"] = "robots"
    robots: list[RobotInfo]


class Watch(_WireModel):
    t: Literal["watch"] = "watch"
    robotId: str


class Manifest(_WireModel):
    t: Literal["manifest"] = "manifest"
    robotId: str
    # Absent = the robot registered without a manifest.
    manifest: RobotManifest | None = None

    @field_validator("manifest", mode="before")
    @classmethod
    def _reject_wire_null(cls, value: Any, info: ValidationInfo) -> Any:
        if value is None and info.context is _WIRE_CTX:
            raise ValueError("explicit null (absent optional fields are omitted)")
        return value


class Sub(_WireModel):
    t: Literal["sub"] = "sub"
    ch: str


class Unsub(_WireModel):
    t: Literal["unsub"] = "unsub"
    ch: str


class Subs(_WireModel):
    """Relay->robot: the full set of channels with >= 1 subscribed viewer.

    Sent as an @control frame on the reliable robot control carrier. Still a
    snapshot (not a delta): any single delivery heals the state after a
    reconnect. `n` is monotonic per robot registration; receivers ignore
    stale/reordered snapshots.
    """

    t: Literal["subs"] = "subs"
    chs: list[str]
    n: int | float


# Teleop (T6). twist/stop ride datagrams viewer->relay->robot (loss-tolerant:
# commands repeat and the bridge deadman covers silence). The lease messages
# ride the viewer's control stream so they are ordered after watch:
# teleop_start requests the per-robot exclusive lease (relay acks with
# teleop_started, or replies error code "teleop_held"), teleop_stop releases
# it. Robot-bound teleop messages are datagrams stamped with `gen`, the
# relay-issued lease generation: teleop_start announces a granted lease,
# teleop_stop means "the lease ended" (holder gone), twist/stop are the
# forwarded holder commands. The bridge permanently rejects generations
# below its floor, so a released holder's delayed datagrams cannot move the
# robot after a stop. Viewer-authored messages never carry gen.


# `gen` is the relay-stamped lease generation: optional because
# viewer-authored messages omit it.
class Twist(_WireModel):
    t: Literal["twist"] = "twist"
    vx: int | float
    vy: int | float
    wz: int | float
    seq: int | float
    ts: int | float
    gen: _WireOptNumber = None


class Stop(_WireModel):
    t: Literal["stop"] = "stop"
    seq: int | float
    ts: int | float
    gen: _WireOptNumber = None


class TeleopStart(_WireModel):
    t: Literal["teleop_start"] = "teleop_start"
    gen: _WireOptNumber = None


class TeleopStarted(_WireModel):
    t: Literal["teleop_started"] = "teleop_started"


class TeleopStop(_WireModel):
    t: Literal["teleop_stop"] = "teleop_stop"
    gen: _WireOptNumber = None


# Generic publish (W7), for tx channels declared publish="shared". A viewer's
# pub rides its control stream; the relay validates it, then forwards the
# JSON `data` as a tx-channel data frame on the robot control carrier with
# provenance in the frame meta (id there is a relay-authored token, never the
# viewer's request id). The bridge acknowledges on a robot-opened one-shot
# @control stream -- pub_ack after Out.publish() returned, pub_nack for a
# decode/publish failure -- and the relay routes pub_ack (or a correlated
# error carrying requestId) to the originating viewer.
class Pub(_WireModel):
    t: Literal["pub"] = "pub"
    id: str = Field(min_length=1, max_length=MAX_REQUEST_ID_LEN)
    ch: str
    # Required, spanning all of JSON -- null included (mirrors JsonValue).
    data: Any
    clientTs: _WireOptNumber = None

    @model_serializer(mode="plain")
    def _serialize(self) -> dict[str, Any]:
        # Hand-rolled so the encoders' exclude_none cannot eat a null data
        # value; clientTs keeps the absent-optional convention.
        out: dict[str, Any] = {"t": self.t, "id": self.id, "ch": self.ch, "data": self.data}
        if self.clientTs is not None:
            out["clientTs"] = self.clientTs
        return out


class PubAck(_WireModel):
    t: Literal["pub_ack"] = "pub_ack"
    # Robot leg: the relay token; viewer leg: the viewer's pub id.
    id: str = Field(min_length=1, max_length=MAX_REQUEST_ID_LEN)
    ch: str
    relayTs: int | float
    bridgeTs: int | float


class PubNack(_WireModel):
    """Robot->relay only; the relay maps it to a correlated viewer error."""

    t: Literal["pub_nack"] = "pub_nack"
    id: str = Field(min_length=1, max_length=MAX_REQUEST_ID_LEN)
    code: str
    message: str


# WebRTC video signaling (v7; the legs are documented in protocol.ts).
_WireOptStr = Annotated[str | None, BeforeValidator(_optional_reject_wire_null)]


class IceServer(_WireModel):
    urls: list[str] = Field(min_length=1)
    username: _WireOptStr = None
    credential: _WireOptStr = None


class RtcIce(_WireModel):
    t: Literal["rtc_ice"] = "rtc_ice"
    iceServers: list[IceServer]


class RtcTrack(_WireModel):
    ch: str = Field(min_length=1, max_length=MAX_MANIFEST_ID_LEN)
    mid: str = Field(min_length=1, max_length=MAX_MID_LEN)


_WireSdp = Annotated[str, Field(min_length=1, max_length=MAX_SDP_LEN)]
_WireOptTracks = Annotated[
    Annotated[list[RtcTrack], Field(max_length=MAX_RTC_TRACKS)] | None,
    BeforeValidator(_optional_reject_wire_null),
]


class RtcOffer(_WireModel):
    t: Literal["rtc_offer"] = "rtc_offer"
    sdp: _WireSdp
    tracks: _WireOptTracks = None
    # Relay-sent pulls only: the robot whose tracks these are.
    robotId: _WireOptStr = None


class RtcAnswer(_WireModel):
    t: Literal["rtc_answer"] = "rtc_answer"
    sdp: _WireSdp


# Robot to relay: track `ch` carried no media for the SFU's track lifetime
# (30 s) and does again; the relay closes its pulls and pulls it afresh.
class RtcStalled(_WireModel):
    t: Literal["rtc_stalled"] = "rtc_stalled"
    ch: str = Field(min_length=1, max_length=MAX_MANIFEST_ID_LEN)


Msg = (
    Hello
    | Welcome
    | Ping
    | Pong
    | Error
    | Robots
    | Watch
    | Manifest
    | Sub
    | Unsub
    | Subs
    | Twist
    | Stop
    | TeleopStart
    | TeleopStarted
    | TeleopStop
    | Pub
    | PubAck
    | PubNack
    | RtcIce
    | RtcOffer
    | RtcAnswer
    | RtcStalled
    | TopicMsg
)

# One pydantic-core pass takes raw peer bytes to a validated message: UTF-8
# decoding, JSON parsing, and shape checks together, discriminated on "t".
_MSG_TA: TypeAdapter[Msg] = TypeAdapter(Annotated[Msg, Field(discriminator="t")])


class FrameHeader(_WireModel):
    """Data-plane frame header.

    `delivery` applies to authorized topic routes; declared channels use
    manifest delivery. Unknown channels are never forwarded.
    `meta` carries encoding-specific extras.
    """

    # Bounded like manifest channel ids: the relay drops frames with oversize
    # undeclared names, so local construction fails fast instead of emitting
    # a frame the relay cannot route (the file's encode-fail-fast policy).
    ch: str = Field(max_length=MAX_MANIFEST_ID_LEN)
    seq: int | float
    ts: int | float
    delivery: Delivery
    meta: dict[str, Any] | None = None


@dataclass
class DataFrame:
    header: FrameHeader
    payload: bytes
    # Local monotonic ingress time, never serialized or trusted from the wire.
    received_at: float | None = field(default=None, compare=False, repr=False)


def msg_from_dict(data: dict[str, Any]) -> Msg:
    # Through JSON, not validate_python: strict python-mode validation wants
    # model instances for nested fields (hello.robot), but callers hold
    # parsed-JSON dicts.
    try:
        return _MSG_TA.validate_json(json.dumps(data), context=_WIRE_CTX)
    except ValidationError as e:
        raise ProtocolError(f"invalid message: {e}") from e


def _msg_from_json(data: bytes) -> Msg:
    try:
        return _MSG_TA.validate_json(data, context=_WIRE_CTX)
    except ValidationError as e:
        raise ProtocolError(f"invalid message: {e}") from e


def encode_control_frame(msg: Msg) -> bytes:
    # exclude_none: absent optional fields are omitted, matching
    # JSON.stringify dropping undefined (no field is ever null on the wire).
    body = msg.model_dump_json(exclude_none=True).encode()
    return struct.pack("<I", len(body)) + body


class ControlFrameReader:
    """Incremental parser for a control stream (frames may split across chunks).

    Malformed or unknown messages are dropped with a log line (the length
    prefix keeps framing intact); framing errors still raise ProtocolError.
    """

    def __init__(self) -> None:
        self._buf = bytearray()

    def push(self, chunk: bytes) -> list[Msg]:
        self._buf += chunk
        msgs: list[Msg] = []
        while len(self._buf) >= 4:
            (length,) = struct.unpack_from("<I", self._buf, 0)
            if length == 0 or length > MAX_HEADER_LEN:
                raise ProtocolError(f"invalid control frame length: {length}")
            if len(self._buf) < 4 + length:
                break
            body = bytes(self._buf[4 : 4 + length])
            del self._buf[: 4 + length]
            try:
                msgs.append(_msg_from_json(body))
            except ProtocolError as e:
                logger.warning(f"dropping bad control message: {e}")
        return msgs


def encode_datagram(msg: Msg) -> bytes:
    return msg.model_dump_json(exclude_none=True).encode()


def decode_datagram(data: bytes) -> Msg | None:
    """Returns None for datagrams that are not our JSON messages."""
    try:
        return _MSG_TA.validate_json(data, context=_WIRE_CTX)
    except ValidationError:
        return None


def encode_data_frame(header: FrameHeader, payload: bytes) -> bytes:
    hdr = header.model_dump_json(exclude_none=True).encode()
    return struct.pack("<II", len(hdr), len(payload)) + hdr + payload


def peek_data_frame_lengths(buf: bytes | bytearray | memoryview) -> tuple[int, int, int] | None:
    """(headerLen, payloadLen, total) or None if fewer than 8 bytes are available."""
    if len(buf) < 8:
        return None
    header_len, payload_len = struct.unpack_from("<II", buf, 0)
    if header_len > MAX_HEADER_LEN:
        raise ProtocolError(f"data frame header too large: {header_len}")
    total = 8 + header_len + payload_len
    if total > MAX_DATA_FRAME_BYTES:
        raise ProtocolError(f"data frame too large: {total} bytes")
    return header_len, payload_len, total


def decode_data_frame(frame: bytes | bytearray | memoryview) -> DataFrame:
    lens = peek_data_frame_lengths(frame)
    if lens is None or len(frame) < lens[2]:
        raise ProtocolError(f"truncated data frame: {len(frame)} bytes")
    header_len, _, total = lens
    view = memoryview(frame)
    try:
        header = FrameHeader.model_validate_json(bytes(view[8 : 8 + header_len]))
    except ValidationError as e:
        raise ProtocolError(f"bad data frame header: {e}") from e
    # The payload slice is the only whole-payload copy on the receive path.
    return DataFrame(header=header, payload=bytes(view[8 + header_len : total]))


class DataFrameStreamError(ProtocolError):
    """Framing/header corruption on a data-frame stream.

    `frames` carries the frames decoded before the corrupt one so the caller
    can still deliver them before dropping the stream (framing is
    unrecoverable mid-stream).
    """

    def __init__(self, message: str, frames: list[DataFrame]) -> None:
        super().__init__(message)
        self.frames = frames


class DataFrameStreamReader:
    """Incremental reader for a stream carrying sequential data frames.

    Mirrors DataFrameStreamReader in protocol.ts: a reliable channel's
    persistent stream packs frames back-to-back (a latest stream is the
    one-frame case). Frames are returned as soon as their bytes have arrived;
    EOF is never a boundary.

    The buffer keeps a read cursor and is compacted once per push, so a
    completed frame's bytes are copied out exactly once (in decode). On
    corruption push() raises DataFrameStreamError (with the frames decoded
    before it) and the reader rejects all further input.
    """

    def __init__(self, max_payload_bytes: int = MAX_DATA_FRAME_BYTES) -> None:
        self._buf = bytearray()
        self._failed: str | None = None
        self._max_payload_bytes = max_payload_bytes

    @property
    def buffered_bytes(self) -> int:
        return len(self._buf)

    def push(self, chunk: bytes) -> list[DataFrame]:
        if self._failed is not None:
            raise DataFrameStreamError(self._failed, [])
        self._buf += chunk
        frames: list[DataFrame] = []
        pos = 0
        with memoryview(self._buf) as view:
            try:
                while True:
                    lens = peek_data_frame_lengths(view[pos:])
                    if lens is not None and lens[1] > self._max_payload_bytes:
                        raise ProtocolError("data payload exceeds stream bound")
                    if lens is None or len(view) - pos < lens[2]:
                        break
                    frames.append(decode_data_frame(view[pos : pos + lens[2]]))
                    pos += lens[2]
            except ProtocolError as e:
                # Keep only the message: a stored exception would keep
                # traceback frames (and their memoryview locals) alive and
                # block the buffer resize below with a BufferError.
                self._failed = str(e)
        del self._buf[:pos]
        if self._failed is not None:
            raise DataFrameStreamError(self._failed, frames)
        return frames
