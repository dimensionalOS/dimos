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

"""Read-only memory store backed by an mcap file.

Generic and robot-independent. Native DimOS LCM, LZ4+LCM, JPEG and JSON
channels decode automatically from their encoding and built-in type metadata.
With ``decode_metadata=True``, trusted metadata may also import external payload
types. Other formats use a caller-supplied ``codecs`` map (wire
topic -> codec), while ``streams`` may map friendly stream names to topics. See
``dimos.robot.unitree.go2.dds.store.Go2McapStore`` for the Go2 DDS wiring.

Channels published by dimos itself need neither: a dimos topic carries its
message type in its own name, so it is decoded and named from the wire with no
registry at all (``_dimos_wire``). Neither do ROS 2 (CDR) channels whose type
has a dimos twin: the mcap embeds their schema (``_Ros2Codec``). An injected
codec still wins where these apply.

Read-only: no append, blobs, vectors, or embeddings. Payloads decode lazily on
``obs.data``; ts, counts and sizes are cheap (counts and sizes come from the mcap index).
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Iterable, Iterator, Mapping
from dataclasses import dataclass, replace
from functools import cached_property, partial
import io
from math import inf, isfinite
import os
import re
import shlex
import struct
from typing import TYPE_CHECKING, Any, BinaryIO, Protocol, cast, runtime_checkable
import warnings

from dimos.memory.backend import Backend
from dimos.memory.codecs.base import codec_for, codec_from_id
from dimos.memory.codecs.jpeg import JpegCodec
from dimos.memory.codecs.json import JsonCodec
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.codecs.lz4 import Lz4Codec
from dimos.memory.errors import InvalidDatasetError
from dimos.memory.notifier.subject import SubjectNotifier
from dimos.memory.observationstore.base import ObservationStore, ObservationStoreConfig
from dimos.memory.store.base import Store, StoreConfig
from dimos.memory.type.filter import BeforeFilter, NearFilter, StreamQuery, TimeRangeFilter
from dimos.memory.type.observation import Observation
from dimos.msgs.helpers import lcm_msg_type, resolve_msg_type
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.rospubsub_conversion import get_dimos_type

if TYPE_CHECKING:
    from mcap.records import Channel, ChunkIndex, Message, Schema, Statistics
    from mcap.summary import Summary


@runtime_checkable
class StreamCodec(Protocol):
    """What the store needs to turn a channel's stored bytes into a payload."""

    @property
    def payload_type(self) -> type: ...

    def decode(self, data: bytes) -> Any: ...


class _BytesCodec:
    """Identity codec: hands back a codecless channel's stored bytes as ``Stream[bytes]``."""

    payload_type = bytes

    def decode(self, data: bytes) -> bytes:
        return data


_BYTES_CODEC = _BytesCodec()


@dataclass(frozen=True)
class _DimosCodec:
    """Decodes a dimos wire channel through its own message type."""

    payload_type: type

    def decode(self, data: bytes) -> Any:
        return self.payload_type.lcm_decode(data)  # type: ignore[attr-defined]


_LCM_PRIMITIVES = {
    "int8_t",
    "int16_t",
    "int32_t",
    "int64_t",
    "float",
    "double",
    "string",
    "boolean",
    "byte",
}


def _ros_to_lcm(ros: Any, lcm_type: Any) -> Any:
    """Copy a decoded ROS 2 message into its generated LCM twin, which shares its field names."""
    out = lcm_type()
    package = lcm_type.__module__.split(".")[-2]  # dimos.msgs.raw.sensor_msgs.PointCloud2
    for name, kind, dims in zip(
        lcm_type.__slots__, lcm_type.__typenames__, lcm_type.__dimensions__, strict=True
    ):
        ros_name = "nanosec" if name == "nsec" else name
        value = getattr(ros, ros_name, getattr(ros, ros_name.lower(), None))
        if value is None:  # a `_length` field, or one ROS 2 dropped (Header.seq)
            continue
        if kind not in _LCM_PRIMITIVES:
            sub = lcm_msg_type(kind if "." in kind else f"{package}.{kind}")
            value = [_ros_to_lcm(v, sub) for v in value] if dims else _ros_to_lcm(value, sub)
        elif dims:
            value = bytes(value) if kind == "byte" else list(value)
        setattr(out, name, value)
        if dims and isinstance(dims[0], str):  # variable length: LCM carries the count
            setattr(out, dims[0], len(value))
    return out


@dataclass(frozen=True)
class _Ros2Codec:
    """Decodes a ROS 2 channel with the schema the mcap embeds, then into its dimos type."""

    payload_type: type
    msg_type: type
    decode_ros: Callable[[bytes], Any]
    # A flat dimos type that is its own LCM struct is filled directly: an LCM round
    # trip would push ROS's unsigned ints through signed ones (a uint32 of 3e9 fails)
    direct: bool = False

    def decode(self, data: bytes) -> Any:
        ros = self.decode_ros(data)
        if self.direct:
            return _ros_to_lcm(ros, self.msg_type)
        twin = lcm_msg_type(self.msg_type.msg_name)  # type: ignore[attr-defined]
        msg = self.msg_type.lcm_decode(_ros_to_lcm(ros, twin).lcm_encode())  # type: ignore[attr-defined]
        return msg if self.payload_type is self.msg_type else msg.decode()


def _ros2_codec(schema: Any) -> _Ros2Codec | None:
    """A codec for a ``ros2msg`` schema with a dimos twin, else None."""
    package, _, name = schema.name.partition("/msg/")  # sensor_msgs/msg/PointCloud2
    msg_type = get_dimos_type(f"{package}.{name}") if name else None
    if msg_type is None:
        return None
    from mcap_ros2.decoder import DecoderFactory  # optional mcap dependency

    decode_ros = DecoderFactory().decoder_for("cdr", schema)
    if decode_ros is None:
        return None
    # A compressed frame decodes to an Image, as the jpeg channels do
    payload = Image if msg_type.msg_name == "sensor_msgs.CompressedImage" else msg_type
    twin = lcm_msg_type(msg_type.msg_name)
    direct = issubclass(msg_type, twin) and set(twin.__typenames__) <= _LCM_PRIMITIVES
    return _Ros2Codec(payload, msg_type, decode_ros, direct)


def _lcm_type(channel: Any, schema: Any) -> type | None:
    """The dimos message type an LCM channel names, in its metadata or its schema, if any.

    A writer that is not dimos itself can still say what it put on a channel: dim-controller's
    recorder stamps ``lcm_type: foxglove_msgs.CompressedVideo`` on the h264 camera channels of
    the ros2-profile mcaps it writes, where the mcap *schema* is empty (LCM has no ros2msg
    schema to give) and the topic is a plain ``/front_camera`` that describes nothing. Other
    LCM recorders (the R1's) name the type as an ``lcm``-encoded schema instead:
    ``sensor_msgs.CompressedImage``. Without this the frames read back as raw bytes, which is
    why those recordings had no preview. Only a built-in dimos message type is picked.
    """
    name = channel.metadata.get("lcm_type") or (
        schema.name if schema is not None and schema.encoding == "lcm" else ""
    )
    if not re.fullmatch(r"[a-z][a-z0-9_]*_msgs\.[A-Z][A-Za-z0-9]*", name):
        return None
    return get_dimos_type(name)


@dataclass(frozen=True)
class _CompressedImageCodec:
    """An LCM ``CompressedImage`` channel, decoded to an ``Image`` as the jpeg channels are."""

    payload_type: type = Image

    def decode(self, data: bytes) -> Any:
        return CompressedImage.lcm_decode(data).decode()


def _dimos_wire(topic: str) -> tuple[str, type] | None:
    """Split a dimos wire topic into its port name and message type.

    A dimos topic embeds the type in its last segment,
    ``dimos/<port>/<msg_name>`` (built by ``zenohpubsub.Topic.key_expr``), so
    every dimos channel describes itself and no per-topic registry is needed.
    None for anything that is not one, which leaves DDS and app channels to
    the injected codecs.
    """
    prefix, _, rest = topic.partition("/")
    port, _, msg_name = rest.rpartition("/")
    if prefix != "dimos" or not port:
        return None
    # The transport reads this segment the same way. A type with no dimos class is its generated one.
    msg_type = resolve_msg_type(msg_name)
    return (port, msg_type) if msg_type is not None else None


def _slug(topic: str) -> str:
    """Auto stream name from a topic: drop the ``rt/`` prefix and the ROS 2 leading ``/``,
    then ``/`` -> ``_``.

    ``rt/`` is the ROS2-over-DDS topic prefix; ``removeprefix`` only strips it
    where present (e.g. app-level ``control_log`` is left alone). A dimos topic
    names itself by its port, dropping the type segment: the dot in
    ``nav_msgs.Path`` is not attribute-addressable on ``store.streams``.
    """
    wire = _dimos_wire(topic)
    if wire is not None:
        return wire[0].replace("/", "_")
    return topic.removeprefix("rt/").strip("/").replace("/", "_")


def _stream_topics(
    topics: Iterable[str], streams: Mapping[str, str] | None = None
) -> tuple[dict[str, str], dict[str, str]]:
    """Map stream names to topics in declaration order and report unresolved collisions."""
    name_of = {topic: name for name, topic in (streams or {}).items()}
    unique_topics = dict.fromkeys(topics)
    # ROS topics folding to one slug (`a/b_c`, `a_b/c`) keep their `/` as `__` instead.
    folded = Counter(_slug(topic) for topic in unique_topics if _dimos_wire(topic) is None)
    stream_topic: dict[str, str] = {}
    ambiguous: dict[str, str] = {}
    for topic in unique_topics:
        name = name_of.get(topic) or _slug(topic)
        if topic not in name_of and folded[name] > 1 and _dimos_wire(topic) is None:
            name = topic.removeprefix("rt/").strip("/").replace("/", "__")
        taken = stream_topic.get(name)
        if taken is not None:
            # One port carrying two types can be disambiguated by the type name.
            wire, had = _dimos_wire(topic), _dimos_wire(taken)
            if wire is not None and had is not None and wire[0] == had[0]:
                name = f"{name}_{wire[1].__name__}"
            if name in stream_topic:
                ambiguous[name] = (
                    f"stream {name!r} would name both {taken!r} and {topic!r};"
                    " pass streams= to name them apart"
                )
                continue
        stream_topic[name] = topic
    return stream_topic, ambiguous


class InvalidMcapError(InvalidDatasetError):
    """The file exists and cannot be opened as an mcap store."""


class MissingMcapSummaryError(InvalidMcapError):
    """A closed MCAP can omit its summary and still be scanned sequentially."""


def read_summary(path: str) -> tuple[Summary, Statistics]:
    """Read the index of the mcap at *path*, or raise :class:`InvalidMcapError`."""
    from mcap.reader import FOOTER_SIZE, make_reader  # optional mcap dependency
    from mcap.writer import MCAP0_MAGIC

    recover = (
        "rebuild it with the mcap CLI (https://mcap.dev/guides/cli):\n"
        f"mcap recover {shlex.quote(path)} -o recovered.mcap"
    )
    magic_size = len(MCAP0_MAGIC)
    with open(path, "rb") as f:
        size = f.seek(0, os.SEEK_END)
        if size == 0:
            raise InvalidMcapError(f"{path} is empty")
        f.seek(0)
        if f.read(magic_size) != MCAP0_MAGIC:
            raise InvalidMcapError(f"{path} is not an mcap file")
        # A file holding only the leading magic also ends with the magic
        closed = size >= 2 * magic_size + FOOTER_SIZE
        if closed:
            f.seek(-magic_size, os.SEEK_END)
            closed = f.read(magic_size) == MCAP0_MAGIC
        if not closed:
            raise InvalidMcapError(
                f"{path} has no index: it is still being recorded, or its recorder was killed "
                f"before closing it. If the recorder is gone, {recover}"
            )
        f.seek(0)
        try:
            summary = make_reader(f).get_summary()
        # Damaged records fail as mcap errors, bad strings, bad lengths and bad seeks
        except Exception as exc:
            raise InvalidMcapError(f"{path} has a damaged index. To repair it, {recover}") from exc
    if summary is None:
        raise MissingMcapSummaryError(f"{path} was written without an index (no summary section)")
    if summary.statistics is None:
        raise InvalidMcapError(f"{path} was written without an index (no statistics)")
    return summary, summary.statistics


# channel id, sequence, log time, publish time
_MESSAGE_FIELDS_BYTES = 2 + 4 + 8 + 8
# opcode, record length
_RECORD_PREFIX_BYTES = 1 + 8


def _timing_records(source: BinaryIO) -> Iterator[Channel | Schema | Message]:
    """Read data declarations and messages, enforcing record bounds inside each chunk."""
    from mcap.opcode import Opcode
    from mcap.records import Channel, Chunk, DataEnd, Message, Schema
    from mcap.stream_reader import StreamReader, get_chunk_data_stream

    for record in StreamReader(source, emit_chunks=True, validate_crcs=True).records:
        if isinstance(record, DataEnd):
            return
        if isinstance(record, Channel | Schema | Message):
            yield record
        elif isinstance(record, Chunk):
            records, size = get_chunk_data_stream(record, validate_crc=True)
            if size != record.uncompressed_size:
                raise ValueError("MCAP chunk size mismatch")
            while records.count < size:
                opcode, length = records.read1(), records.read8()
                end = records.count + length
                # ReadDataStream can return a nonempty prefix of the last payload.
                if end > size:
                    raise ValueError("MCAP record extends past the end of its chunk")
                if opcode == Opcode.MESSAGE:
                    if length < _MESSAGE_FIELDS_BYTES:
                        raise ValueError("Short MCAP message header")
                    yield Message.read(records, length)
                elif opcode == Opcode.CHANNEL:
                    yield Channel.read(records)
                elif opcode == Opcode.SCHEMA:
                    yield Schema.read(records)
                else:
                    records.read(length)
                if records.count != end:
                    raise ValueError("MCAP record length mismatch")
    raise ValueError("Missing MCAP data end")


def _check_topic_definition(
    signatures: dict[str, tuple[Any, ...]], channel: Channel, schema: Schema | None
) -> None:
    """Different channel IDs can share a topic if their definitions agree."""
    schema_signature = (schema.name, schema.encoding, schema.data) if schema else None
    signature = (channel.message_encoding, schema_signature, channel.metadata)
    if signatures.setdefault(channel.topic, signature) != signature:
        raise ValueError(f"MCAP topic {channel.topic!r} has conflicting channel definitions")


def _uses_publish_time(channel: Channel) -> bool:
    return channel.metadata.get("dimos.observation_time") == "publish_time"


def _scan_observation_times_ns(
    path: str,
    *,
    indexed_channels: Mapping[int, Channel] | None = None,
    indexed_schemas: Mapping[int, Schema] | None = None,
    statistics: Statistics | None = None,
) -> dict[str, tuple[str, list[int]]]:
    """Check each channel against the index before merging timestamps by topic."""
    from mcap import stream_reader
    from mcap.exceptions import McapError
    from mcap.records import Channel, Schema

    zstd = getattr(stream_reader, "zstandard", None)
    zstd_errors = (zstd.ZstdError,) if zstd is not None else ()
    channels: dict[int, Channel] = {}
    schemas: dict[int, Schema] = {}
    signatures: dict[str, tuple[Any, ...]] = {}
    by_channel: dict[int, tuple[str, list[int]]] = {}
    try:
        with open(path, "rb") as source:
            for record in _timing_records(source):
                if isinstance(record, Schema):
                    if schemas.setdefault(record.id, record) != record:
                        raise ValueError(f"Conflicting definitions for MCAP schema {record.id}")
                elif isinstance(record, Channel):
                    if indexed_channels is not None and indexed_channels.get(record.id) != record:
                        raise ValueError(
                            f"MCAP channel {record.id} ({record.topic!r}) disagrees with the index"
                        )
                    if channels.setdefault(record.id, record) != record:
                        raise ValueError(f"Conflicting definitions for MCAP channel {record.id}")
                    schema = schemas.get(record.schema_id)
                    if record.schema_id and schema is None:
                        raise ValueError(f"Missing schema for MCAP channel {record.id}")
                    _check_topic_definition(signatures, record, schema)
                    clock = "publish_time" if _uses_publish_time(record) else "log_time"
                    by_channel.setdefault(record.id, (clock, []))
                else:
                    timing = by_channel.get(record.channel_id)
                    if timing is None:
                        raise ValueError(f"Undefined MCAP channel {record.channel_id}")
                    clock, stamps = timing
                    stamps.append(getattr(record, clock))
        # Repeating schemas is optional. Check every supplied ID, even if no channel names it.
        if indexed_schemas:
            for schema_id, indexed_schema in indexed_schemas.items():
                if schemas.get(schema_id) != indexed_schema:
                    raise ValueError(f"MCAP schema {schema_id} disagrees with the index")
        if statistics is not None:
            # A skipped message changes the total. A changed channel ID can preserve it.
            scanned = sum(len(stamps) for _, stamps in by_channel.values())
            if scanned != statistics.message_count:
                raise ValueError(
                    "MCAP message count mismatch "
                    f"(scanned {scanned}, expected {statistics.message_count})"
                )
            for channel_id, expected in statistics.channel_message_counts.items():
                timing = by_channel.get(channel_id)
                actual = len(timing[1]) if timing is not None else 0
                if actual != expected:
                    raise ValueError(
                        f"MCAP channel {channel_id} message count mismatch "
                        f"(scanned {actual}, expected {expected})"
                    )
    except (
        McapError,
        stream_reader.CRCValidationError,
        OSError,
        ValueError,
        OverflowError,
        MemoryError,
        struct.error,
        *zstd_errors,
        RuntimeError,
    ) as exc:
        # lz4.frame reports frame failures as plain RuntimeError with the LZ4F function name.
        if isinstance(exc, RuntimeError) and "LZ4F_" not in str(exc):
            raise
        detail = str(exc) or type(exc).__name__
        raise InvalidMcapError(f"Cannot read timing from {path}: {detail}") from exc
    times: dict[str, tuple[str, list[int]]] = {}
    for channel_id, channel in channels.items():
        timing = by_channel.pop(channel_id)
        if channel.topic in times:
            times[channel.topic][1].extend(timing[1])
        else:
            times[channel.topic] = timing
    for _, stamps in times.values():
        stamps.sort()
    return times


def unindexed_observation_times_ns(path: str) -> dict[str, tuple[str, list[int]]]:
    """Name streams from their data channels when the file has no summary section."""
    times = _scan_observation_times_ns(path)
    stream_topic, ambiguous = _stream_topics(times)
    if ambiguous:
        raise InvalidMcapError(f"Cannot read timing from {path}: ambiguous MCAP stream names")
    return {name: times[topic] for name, topic in sorted(stream_topic.items())}


def _payload_bytes(path: str) -> dict[str, int]:
    """Payload bytes per topic, opening chunks only to look for schema or channel records.

    The index sizes a message as the gap to the next one, which such a record would inflate.
    """
    from mcap.data_stream import ReadDataStream, RecordBuilder  # optional mcap dependency
    from mcap.opcode import Opcode
    from mcap.reader import make_reader
    from mcap.records import Chunk, Message, MessageIndex
    from mcap.stream_reader import StreamReader, get_chunk_data_stream

    def indexed(chunk: ChunkIndex) -> tuple[Counter[int], int]:
        """Sizes per channel and the bytes before the first message, from the index."""
        f.seek(min(chunk.message_index_offsets.values()))
        records = ReadDataStream(io.BytesIO(f.read(chunk.message_index_length)))
        starts: list[tuple[int, int]] = []
        while records.count < chunk.message_index_length:
            opcode, length = records.read1(), records.read8()
            if opcode == Opcode.MESSAGE_INDEX:
                index = MessageIndex.read(records)
                starts += [(offset, index.channel_id) for _, offset in index.records]
            else:
                records.read(length)
        starts.sort()
        ends = [offset for offset, _ in starts[1:]] + [chunk.uncompressed_size]
        sizes: Counter[int] = Counter()
        for (start, channel_id), end in zip(starts, ends, strict=True):
            sizes[channel_id] += end - start - _RECORD_PREFIX_BYTES - _MESSAGE_FIELDS_BYTES
        return sizes, starts[0][0] if starts else chunk.uncompressed_size

    def walked(chunk: ChunkIndex) -> tuple[Counter[int], int]:
        """Sizes per channel and the non-message bytes, from the chunk itself."""
        f.seek(chunk.chunk_start_offset)
        header = ReadDataStream(f)
        header.read(_RECORD_PREFIX_BYTES)
        records, other = get_chunk_data_stream(Chunk.read(header))
        sizes: Counter[int] = Counter()
        while records.count < chunk.uncompressed_size:
            opcode, length = records.read1(), records.read8()
            if opcode == Opcode.MESSAGE:
                sizes[records.read2()] += length - _MESSAGE_FIELDS_BYTES
                records.read(length - 2)
                other -= _RECORD_PREFIX_BYTES + length
            else:
                records.read(length)
        return sizes, other

    with open(path, "rb") as f:
        summary = make_reader(f).get_summary()
        if summary is None:
            return {}
        sizes: Counter[int] = Counter()
        if not summary.chunk_indexes:
            f.seek(0)
            for record in StreamReader(f).records:
                if isinstance(record, Message):
                    sizes[record.channel_id] += len(record.data)
        described = RecordBuilder()
        for declaration in (*summary.schemas.values(), *summary.channels.values()):
            declaration.write(described)
        unplaced = described.count
        seen: set[int] = set()
        first_uses: list[ChunkIndex] = []
        others: list[ChunkIndex] = []
        for chunk in summary.chunk_indexes:
            if not chunk.message_index_offsets:
                exact, other = walked(chunk)
                sizes.update(exact)
                unplaced -= other
                continue
            estimate, leading = indexed(chunk)
            sizes.update(estimate)
            unplaced -= leading
            (others if seen.issuperset(chunk.message_index_offsets) else first_uses).append(chunk)
            seen.update(chunk.message_index_offsets)
        for chunk in first_uses + others:
            if unplaced == 0:
                break
            estimate, leading = indexed(chunk)
            exact, other = walked(chunk)
            sizes.subtract(estimate)
            sizes.update(exact)
            unplaced -= other - leading
    by_topic: Counter[str] = Counter()
    for channel_id, size in sizes.items():
        by_topic[summary.channels[channel_id].topic] += size
    return dict(by_topic)


# The mcap reader cuts at whole nanoseconds and observation times are float seconds. Reading
# this far past a time bound keeps rounding from dropping a match. The exact filters still run.
_END_SLACK_NS = 1_000_000


class McapObservationStoreConfig(ObservationStoreConfig):
    name: str = "<mcap>"


class McapObservationStore(ObservationStore[Any]):
    """Read-only metadata/query over one mcap channel. Payloads load lazily."""

    config: McapObservationStoreConfig

    def __init__(
        self,
        *,
        name: str,
        path: str,
        topic: str,
        codec: StreamCodec,
        count: int,
        size_bytes: Callable[[], int],
        observation_uses_publish_time: bool,
    ) -> None:
        super().__init__(name=name)
        self._path = path
        self._topic = topic
        self._codec = codec
        self._count = count
        self._size_bytes = size_bytes
        # Immutable channel metadata: this store never writes and each iterator
        # owns its own file reader, so timestamp selection has no async state.
        self._observation_uses_publish_time = observation_uses_publish_time

    @property
    def name(self) -> str:
        return self.config.name

    def _iter(
        self, reverse: bool = False, end_time: int | None = None
    ) -> Iterator[Observation[Any]]:
        from mcap.reader import make_reader  # optional mcap dependency

        decode, dtype, n = self._codec.decode, self._codec.payload_type, self._count
        with open(self._path, "rb") as f:
            msgs = make_reader(f).iter_messages(
                topics=[self._topic], end_time=end_time, reverse=reverse
            )
            for i, (_schema, _channel, message) in enumerate(msgs):
                observation_time = (
                    message.publish_time
                    if self._observation_uses_publish_time
                    else message.log_time
                )
                yield Observation(
                    id=(n - 1 - i) if reverse else i,
                    ts=observation_time / 1e9,
                    data_type=dtype,
                    _loader=partial(decode, message.data),
                )

    def warn_if_unposed(self, q: StreamQuery) -> None:
        if any(isinstance(f, NearFilter) for f in q.filters):
            # No stacklevel reaches the caller: the depth differs per query path.
            warnings.warn(
                f"Stream {self.name!r} is read from MCAP, which stores no poses, so near() "
                "cannot return results. dimos map pose-fill needs a --record sqlite recording.",
                stacklevel=1,
            )

    def _end_time(self, q: StreamQuery) -> int | None:
        """Log time (ns) after which no message can match ``q``, if its filters bound the time.

        The mcap index is by log time, so a bounded read skips the rest of the file.
        publish_time has no index: a channel observed by it is read whole.
        """
        if self._observation_uses_publish_time:
            return None
        latest = min(
            (
                f.t2 if isinstance(f, TimeRangeFilter) else f.t
                for f in q.filters
                if isinstance(f, (TimeRangeFilter, BeforeFilter))
            ),
            default=inf,
        )
        end = latest * 1e9
        return int(end) + _END_SLACK_NS if isfinite(end) else None

    def query(self, q: StreamQuery) -> Iterator[Observation[Any]]:
        end_time = self._end_time(q)
        # MCAP is natively log-time ordered, so id ordering never needs a sort.
        # Native DimOS recordings expose publish_time as observation ts; source
        # time can differ from log/reception order and must use the generic sort.
        if q.order_field == "id" or (
            q.order_field == "ts" and not self._observation_uses_publish_time
        ):
            # A reversed read numbers ids back from the channel's last message: read it whole.
            it = self._iter(reverse=q.order_desc, end_time=None if q.order_desc else end_time)
            q = replace(q, order_field=None, order_desc=False)
            return q.apply(it)
        return q.apply(self._iter(end_time=end_time))

    def count(self, q: StreamQuery) -> int:
        if not q.filters and q.search_text is None and q.search_vec is None:
            n = self._count
            if q.offset_val:
                n = max(0, n - q.offset_val)
            if q.limit_val is not None:
                n = min(n, q.limit_val)
            return n
        return sum(1 for _ in self.query(q))

    def size_bytes(self) -> int | None:
        return self._size_bytes()

    def fetch_by_ids(self, ids: list[int]) -> list[Observation[Any]]:
        want = set(ids)
        return [o for o in self._iter() if o.id in want]

    def insert(self, obs: Observation[Any]) -> int:
        raise NotImplementedError("McapStore is read-only")


class McapStoreConfig(StoreConfig):
    path: str = ""


class McapStore(Store):
    """A memory store backed by an mcap file (read-only).

    Every channel present in the file with a codec is exposed. Names default to
    the slugified topic (see :func:`_slug`); ``streams`` (friendly name -> topic)
    overrides the name for specific topics.
    """

    config: McapStoreConfig

    def __init__(
        self,
        *,
        codecs: Mapping[str, StreamCodec] | None = None,
        decode_metadata: bool = False,
        streams: dict[str, str] | None = None,
        **kwargs: Any,
    ) -> None:
        super().__init__(**kwargs)
        self._codecs = dict(codecs or {})
        summary, statistics = read_summary(self.config.path)
        self._indexed_channels = summary.channels
        self._indexed_schemas = summary.schemas
        self._statistics = statistics
        self._stream_topic, self._ambiguous = _stream_topics(
            (channel.topic for channel in summary.channels.values()), streams
        )
        name_of = {topic: name for name, topic in self._stream_topic.items()}
        self._available: dict[str, int] = {}  # stream name -> message count
        self._observation_uses_publish_time: dict[str, bool] = {}
        self._metadata_indexes = summary.metadata_indexes
        # Channels with no registered codec are still exposed, as Stream[bytes] via
        # _BYTES_CODEC — reachable but undecoded. _raw maps their stream name to the
        # source schema so summary() can flag them [raw bytes: <schema>].
        self._raw: dict[str, str | None] = {}  # raw stream name -> source schema
        signatures: dict[str, tuple[Any, ...]] = {}
        for cid, ch in summary.channels.items():
            _check_topic_definition(signatures, ch, summary.schemas.get(ch.schema_id))
            count = statistics.channel_message_counts.get(cid, 0)
            name = name_of.get(ch.topic)
            if name is None:
                continue
            payload_type = ch.metadata.get("dimos.payload_type")
            if (
                decode_metadata
                and ch.topic not in self._codecs
                and payload_type
                and ch.message_encoding
                in {
                    "jpeg",
                    "lcm",
                    "lz4+lcm",
                }
            ):
                try:
                    self._codecs[ch.topic] = cast(
                        "StreamCodec", codec_from_id(ch.message_encoding, payload_type)
                    )
                except (ImportError, AttributeError) as exc:
                    raise ImportError(
                        f"Cannot decode MCAP stream {ch.topic!r}: install the package "
                        f"providing {payload_type!r} in the dataset reader environment"
                    ) from exc
            if ch.topic not in self._codecs and ch.message_encoding == "lcm":
                named = _lcm_type(ch, summary.schemas.get(ch.schema_id))
                if named is CompressedImage:
                    self._codecs[ch.topic] = _CompressedImageCodec()
                elif named is not None:
                    self._codecs[ch.topic] = _DimosCodec(named)
            if ch.topic not in self._codecs and ch.message_encoding == "jpeg":
                self._codecs[ch.topic] = JpegCodec()
            if ch.topic not in self._codecs and ch.message_encoding in {"lcm", "lz4+lcm"}:
                # Artifact metadata may select only a built-in message class,
                # never an arbitrary Python module or pickle decoder.
                # dimos_lcm is where older recordings name the generated classes.
                match = re.fullmatch(
                    r"(dimos\.msgs|dimos\.msgs\.raw|dimos_lcm)\.([a-z][a-z0-9_]*_msgs)\.([A-Z][A-Za-z0-9]*)\.\3",
                    ch.metadata.get("dimos.payload_type", ""),
                )
                kind = None
                if match:
                    msg_name = f"{match[2]}.{match[3]}"
                    if match[1] == "dimos.msgs":
                        kind = get_dimos_type(msg_name)
                    else:
                        try:
                            kind = lcm_msg_type(msg_name)
                        except (ImportError, AttributeError):
                            pass
                if kind is not None and hasattr(kind, "lcm_decode"):
                    codec = LcmCodec(kind)
                    self._codecs[ch.topic] = (
                        Lz4Codec(codec) if ch.message_encoding == "lz4+lcm" else codec
                    )
            if ch.topic not in self._codecs and ch.message_encoding == "json":
                kind = JsonCodec.payload_type
                if (
                    ch.metadata.get("dimos.payload_type")
                    == f"{kind.__module__}.{kind.__qualname__}"
                ):
                    self._codecs[ch.topic] = JsonCodec()
            sch = summary.schemas.get(ch.schema_id)
            if (
                ch.topic not in self._codecs
                and ch.message_encoding == "cdr"
                and sch is not None
                and sch.encoding == "ros2msg"
                and (ros2 := _ros2_codec(sch)) is not None
            ):
                self._codecs[ch.topic] = ros2
            self._available[name] = self._available.get(name, 0) + count
            self._observation_uses_publish_time[name] = _uses_publish_time(ch)
            if ch.topic not in self._codecs and _dimos_wire(ch.topic) is None:
                self._raw[name] = sch.name if sch else None

    def list_streams(self) -> list[str]:
        return sorted((set(self._available) | set(self._streams)) - set(self._ambiguous))

    def observation_times_ns(self) -> dict[str, tuple[str, list[int]]]:
        """Observation clock and sorted nanoseconds per stream, in one pass over the file."""
        times = _scan_observation_times_ns(
            self.config.path,
            indexed_channels=self._indexed_channels,
            indexed_schemas=self._indexed_schemas,
            statistics=self._statistics,
        )
        rows: dict[str, tuple[str, list[int]]] = {}
        for name in self.list_streams():
            clock = "publish_time" if self._observation_uses_publish_time[name] else "log_time"
            rows[name] = times.pop(self._stream_topic[name], (clock, []))
        if times:
            raise InvalidMcapError(
                f"Cannot report timing for all streams. MCAP topic {next(iter(times))!r} "
                "does not map to a unique stream."
            )
        return rows

    def ambiguous_streams(self) -> dict[str, str]:
        """Stream names two topics fold to (name -> error), left out of :meth:`list_streams`."""
        return dict(self._ambiguous)

    def pose_counts(self) -> dict[str, int]:
        """Zero for every stream: the mcap reader attaches no poses."""
        return dict.fromkeys(self.list_streams(), 0)

    def raw_schemas(self) -> dict[str, str | None]:
        return dict(self._raw)

    @cached_property
    def recorder_drops(self) -> int | None:
        """Messages the recorder rejected, if the file has one valid indexed report."""
        from mcap.data_stream import ReadDataStream, RecordBuilder  # optional mcap dependency
        from mcap.exceptions import McapError
        from mcap.records import Metadata

        reports = [
            metadata_index
            for metadata_index in self._metadata_indexes
            if metadata_index.name == "dimos.recorder"
        ]
        # A single decimal count fits easily. Bound the read even for a damaged index.
        if len(reports) != 1 or reports[0].length > 1024:
            return None
        index = reports[0]
        try:
            with open(self.config.path, "rb") as mcap_file:
                mcap_file.seek(index.offset)
                raw = mcap_file.read(index.length)
            report = Metadata.read(ReadDataStream(io.BytesIO(raw[_RECORD_PREFIX_BYTES:])))
        except (McapError, OSError, OverflowError, ValueError, struct.error):
            return None
        # Metadata.read accepts short strings and collapses duplicate keys. Check that
        # the decoded record, including its opcode and lengths, matches the indexed bytes.
        encoded = RecordBuilder()
        report.write(encoded)
        record_bytes: Callable[[], bytes] = encoded.end
        if report.name != index.name or len(raw) != index.length or record_bytes() != raw:
            return None
        dropped = report.metadata.get("dropped", "")
        if not re.fullmatch(r"[0-9]{1,20}", dropped):
            return None
        count = int(dropped)
        return count if count < 2**64 else None

    @cached_property
    def _topic_bytes(self) -> dict[str, int]:
        return _payload_bytes(self.config.path)

    def summary(self) -> str:
        """Base summary, tagging codecless streams with ``[raw bytes: <schema>]``."""
        lines = []
        for name, stream in self.streams.items():
            line = stream.summary()  # "Stream(\"name\"): ..."
            if name in self._raw:
                head = str(stream)  # "Stream(\"name\")"
                line = f"{head} [raw bytes: {self._raw[name] or '?'}]{line[len(head) :]}"
            lines.append(line)
        return "\n".join(lines)

    def _create_backend(
        self, name: str, payload_type: type | None = None, **config: Any
    ) -> Backend[Any]:
        if name in self._ambiguous:
            raise ValueError(self._ambiguous[name])
        if name not in self._available:
            raise KeyError(f"No stream {name!r}. Available: {sorted(self._available)}")
        topic = self._stream_topic[name]
        # Injected codecs win; a dimos channel decodes itself; the rest stay bytes.
        wire = _dimos_wire(topic)
        fallback: StreamCodec = _DimosCodec(wire[1]) if wire is not None else _BYTES_CODEC
        codec = self._codecs.get(topic) or fallback
        ptype = codec.payload_type
        obs = McapObservationStore(
            name=name,
            path=self.config.path,
            topic=topic,
            codec=codec,
            count=self._available[name],
            size_bytes=lambda: self._topic_bytes.get(topic, 0),
            observation_uses_publish_time=self._observation_uses_publish_time[name],
        )
        return Backend(
            metadata_store=obs,
            codec=codec_for(ptype),  # storage codec, unused (blob_store=None)
            data_type=ptype,
            blob_store=None,
            vector_store=None,
            notifier=SubjectNotifier(),
        )
