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
``obs.data``. Without usable indexes, ordering and sizes require scanning the file.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Generator, Iterable, Iterator, Mapping
from contextlib import ExitStack, contextmanager, nullcontext
from dataclasses import dataclass, replace
from functools import cached_property, partial
import heapq
import io
from itertools import islice, pairwise
from math import inf, isfinite
import os
from pathlib import Path
import re
import shlex
from struct import Struct
from tempfile import SpooledTemporaryFile
from typing import IO, TYPE_CHECKING, Any, Protocol, cast, runtime_checkable
import warnings

from dimos.memory.backend import Backend, closing_rows
from dimos.memory.codecs.base import codec_for, codec_from_id
from dimos.memory.codecs.jpeg import JpegCodec
from dimos.memory.codecs.json import JsonCodec
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.codecs.lz4 import Lz4Codec
from dimos.memory.errors import InvalidDatasetError
from dimos.memory.notifier.subject import SubjectNotifier
from dimos.memory.observationstore.base import ObservationStore, ObservationStoreConfig
from dimos.memory.store.base import Store, StoreConfig
from dimos.memory.type.filter import (
    BeforeFilter,
    NearFilter,
    PredicateFilter,
    StreamQuery,
    TimeRangeFilter,
)
from dimos.memory.type.observation import Observation
from dimos.msgs.helpers import lcm_msg_type, resolve_msg_type
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.rospubsub_conversion import get_dimos_type

if TYPE_CHECKING:
    from mcap.records import ChunkIndex, McapRecord, Message, MessageIndex, Statistics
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


class InvalidMcapError(InvalidDatasetError):
    """The file exists and cannot be opened as an mcap store."""


# opcode, record length
_RECORD_PREFIX_BYTES = 1 + 8


def _check_section_crcs(source: IO[bytes], size: int, *, validate_data: bool) -> None:
    """SeekingReader checks only chunk CRCs. DataEnd and Footer have fixed sizes."""
    from mcap.data_stream import ReadDataStream
    from mcap.opcode import Opcode
    from mcap.reader import FOOTER_SIZE
    from mcap.records import Footer
    from mcap.stream_reader import MAGIC_SIZE

    def check(section: str, start: int, end: int, expected: int) -> None:
        if not expected:
            return
        source.seek(start)
        data = ReadDataStream(source, calculate_crc=True)
        while data.count < end - start:
            data.read(min(1024 * 1024, end - start - data.count))
        if data.checksum() != expected:
            raise InvalidMcapError(f"{source.name} failed the MCAP {section} CRC check")

    source.seek(size - MAGIC_SIZE - FOOTER_SIZE + _RECORD_PREFIX_BYTES)
    footer = Footer.read(ReadDataStream(source))
    if not footer.summary_start:
        return
    # The summary CRC includes the footer up to its own uint32 field.
    check("summary", footer.summary_start, size - MAGIC_SIZE - 4, footer.summary_crc)
    data_end = footer.summary_start - _RECORD_PREFIX_BYTES - 4
    source.seek(data_end)
    record = ReadDataStream(source)
    if record.read1() != Opcode.DATA_END or record.read8() != 4:
        raise InvalidMcapError(f"{source.name} has a damaged MCAP DataEnd record")
    if validate_data:
        # A short read (even first()) cannot verify this CRC by reading just its chunks.
        check("data section", 0, data_end, record.read4())


def read_summary(path: str, *, validate_data: bool = False) -> tuple[Summary, Statistics]:
    """Validate the index for codec selection. Only the store checks the entire data section."""
    summary, statistics, _ = _read_recording(path, validate_data=validate_data)
    return summary, statistics


def _check_recording(source: IO[bytes] | str, expected: os.stat_result) -> None:
    # Count-only answers never open a reader.
    actual = os.stat(source) if isinstance(source, str) else os.fstat(source.fileno())
    if (
        not os.path.samestat(actual, expected)
        or actual.st_size != expected.st_size
        or actual.st_mtime_ns != expected.st_mtime_ns
    ):
        name = source if isinstance(source, str) else source.name
        raise InvalidMcapError(f"{name} changed after opening the recording")


def _read_recording(
    path: str, *, validate_data: bool
) -> tuple[Summary, Statistics, os.stat_result]:
    from mcap.reader import FOOTER_SIZE, make_reader  # optional mcap dependency
    from mcap.writer import MCAP0_MAGIC

    recover = (
        "rebuild it with the mcap CLI (https://mcap.dev/guides/cli):\n"
        f"mcap recover {shlex.quote(path)} -o recovered.mcap"
    )
    magic_size = len(MCAP0_MAGIC)
    with open(path, "rb") as f:
        identity = os.fstat(f.fileno())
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
        try:
            _check_section_crcs(f, size, validate_data=validate_data)
            f.seek(0)
            summary = make_reader(f).get_summary()
            _check_recording(f, identity)
        except InvalidMcapError:
            raise
        # Damaged records fail as mcap errors, bad strings, bad lengths and bad seeks
        except Exception as exc:
            raise InvalidMcapError(f"{path} has a damaged index. To repair it, {recover}") from exc
    if summary is None or summary.statistics is None:
        raise InvalidMcapError(
            f"{path} was written without an index (no summary section or no statistics)"
        )
    if summary.statistics.channel_message_counts.keys() - summary.channels.keys():
        raise InvalidMcapError(f"{path} is missing channel definitions in the MCAP summary")
    return summary, summary.statistics, identity


# channel id, sequence, log time, publish time
_MESSAGE_FIELDS_BYTES = 2 + 4 + 8 + 8
# Each MessageIndex has a channel id, a byte length and (log time, offset) pairs.
_INDEX_HEADER_BYTES = _RECORD_PREFIX_BYTES + 2 + 4
_INDEX_ENTRY_BYTES = 8 + 8


def _chunk_counts(chunk: ChunkIndex) -> Counter[int] | None:
    """Per-channel message counts from a chunk's contiguous message indexes."""
    offsets = chunk.message_index_offsets
    start = chunk.chunk_start_offset + chunk.chunk_length
    end = start + chunk.message_index_length
    counts: Counter[int] = Counter()
    for channel_id in sorted(offsets, key=offsets.__getitem__, reverse=True):
        offset = offsets[channel_id]
        entries, remainder = divmod(end - offset - _INDEX_HEADER_BYTES, _INDEX_ENTRY_BYTES)
        if entries < 0 or remainder:
            return None
        counts[channel_id] += entries
        end = offset
    return counts if end == start else None


def _indexed_counts(summary: Summary) -> Counter[int] | None:
    """Check index coverage independently of the optional per-channel counts."""
    stats = summary.statistics
    chunks = summary.chunk_indexes
    if stats is None or len(chunks) != stats.chunk_count:
        return None
    # Message indexes immediately follow their chunk. A declaration-only
    # chunk contributes zero entries. Missing message indexes fail the total.
    inferred: Counter[int] = Counter()
    for chunk in chunks:
        offsets = chunk.message_index_offsets
        if offsets and not (
            stats.message_start_time
            <= chunk.message_start_time
            <= chunk.message_end_time
            <= stats.message_end_time
        ):
            return None
        counts = _chunk_counts(chunk)
        if counts is None:
            return None
        inferred.update(counts)
    if sum(inferred.values()) != stats.message_count:
        return None
    # Keep the scan's cross-check when a channel count contradicts its indexes.
    if any(inferred[channel] != count for channel, count in stats.channel_message_counts.items()):
        return None
    return inferred


def _message_indexes(source: IO[bytes], chunk: ChunkIndex) -> Iterator[MessageIndex]:
    from mcap.data_stream import ReadDataStream
    from mcap.opcode import Opcode
    from mcap.records import MessageIndex

    source.seek(min(chunk.message_index_offsets.values()))
    records = ReadDataStream(io.BytesIO(source.read(chunk.message_index_length)))
    while records.count < chunk.message_index_length:
        opcode, length = records.read1(), records.read8()
        if opcode == Opcode.MESSAGE_INDEX:
            yield MessageIndex.read(records)
        else:
            records.read(length)


def _payload_bytes(
    path: str, identity: os.stat_result, chunks: list[ChunkIndex] | None
) -> dict[str, int]:
    """Payload bytes per topic, opening chunks only to look for schema or channel records.

    The index sizes a message as the gap to the next one, which such a record would inflate.
    """
    from mcap.data_stream import ReadDataStream, RecordBuilder  # optional mcap dependency
    from mcap.opcode import Opcode
    from mcap.reader import make_reader
    from mcap.records import Chunk
    from mcap.stream_reader import get_chunk_data_stream

    def indexed(chunk: ChunkIndex) -> tuple[Counter[int], int]:
        """Sizes per channel and the bytes before the first message, from the index."""
        starts = sorted(
            (offset, index.channel_id)
            for index in _message_indexes(f, chunk)
            for _, offset in index.records
        )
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
        records, other = get_chunk_data_stream(Chunk.read(header), validate_crc=True)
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
        _check_recording(f, identity)
        summary = make_reader(f).get_summary()
        if summary is None:
            return {}
        sizes: Counter[int] = Counter()
        if chunks is None:
            f.seek(0)
            for _, record in _data_records(f):
                for message in _messages(record):
                    sizes[message.channel_id] += len(message.data)
            chunks = []
        described = RecordBuilder()
        for declaration in (*summary.schemas.values(), *summary.channels.values()):
            declaration.write(described)
        unplaced = described.count
        seen: set[int] = set()
        first_uses: list[ChunkIndex] = []
        others: list[ChunkIndex] = []
        for chunk in chunks:
            if not chunk.message_index_offsets:
                unplaced -= chunk.uncompressed_size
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


def _seconds(timestamp_ns: int) -> float:
    # A float divisor would round epoch nanoseconds before division.
    return timestamp_ns / 1_000_000_000


@dataclass(slots=True)
class _Location:
    log_time: int
    publish_time: int
    offset: int  # beginning of the containing record in the file
    position: int  # message within that record, zero for a flat message
    base: int = 0  # first slot of this record in the unordered replay spill


_ENTRY = Struct(">5Q")  # tick, log, file offset, message position, spill base
_SPAN = Struct(">2Q")  # offset, byte count
_SPOOL_BYTES = 256 * 1024


class _ReplayLocations:
    """Order clocks without a usable time index, once per replay, using bounded runs."""

    def __init__(self, stack: ExitStack) -> None:
        self.file = stack.enter_context(SpooledTemporaryFile(max_size=_SPOOL_BYTES))
        self.overflow = stack.enter_context(SpooledTemporaryFile(max_size=_SPOOL_BYTES))
        self.count = 0
        self.slots = 0
        self._offset = -1
        self._base = 0

    def add(self, tick: int, log: int, offset: int, pos: int) -> None:
        if offset != self._offset:
            self._offset, self._base = offset, self.slots
        self.file.write(_ENTRY.pack(tick, log, offset, pos, self._base))
        self.count += 1
        self.slots = max(self.slots, self._base + pos + 1)

    def _page(self, start: int, end: int, reverse: bool = False) -> Iterator[bytes]:
        # Independent cursors share the spool, including during the merge.
        while start < end:
            n = min(256, end - start)
            self.file.seek((end - n if reverse else start) * _ENTRY.size)
            block = self.file.read(n * _ENTRY.size)
            for i in reversed(range(n)) if reverse else range(n):
                yield block[i * _ENTRY.size : (i + 1) * _ENTRY.size]
            if reverse:
                end -= n
            else:
                start += n

    def order(self, stack: ExitStack, stopped: Callable[[], bool]) -> None:
        # Big-endian fields sort in exact observation order, breaking ties by
        # log time and then file order. Merge at most 16 runs at a time.
        run = 4096
        for start in range(0, self.count, run):
            if stopped():
                return
            page = sorted(self._page(start, min(start + run, self.count)))
            self.file.seek(start * _ENTRY.size)
            self.file.writelines(page)
        while run < self.count:
            dest = stack.enter_context(SpooledTemporaryFile(max_size=_SPOOL_BYTES))
            for first in range(0, self.count, 16 * run):
                end = min(first + 16 * run, self.count)
                pages = (self._page(i, min(i + run, end)) for i in range(first, end, run))
                merged = heapq.merge(*pages)
                while batch := list(islice(merged, 256)):
                    if stopped():
                        return
                    dest.writelines(batch)
            self.file.close()
            self.file = dest
            run *= 16

    def rows(self, reverse: bool) -> Iterator[_Location]:
        for entry in self._page(0, self.count, reverse):
            tick, log, offset, pos, base = _ENTRY.unpack(entry)
            yield _Location(log, tick, offset, pos, base)


@dataclass(slots=True)
class _PayloadLoader:
    """Load from a location until playback needs detached bytes for a loop."""

    read: Callable[[], bytes]
    decode: Callable[[bytes], Any]

    def __call__(self) -> Any:
        return self.decode(self.read())

    def repeat_loader(self) -> Callable[[], Any]:
        return partial(self.decode, self.read())


def _messages(record: McapRecord) -> Iterator[Message]:
    from mcap.records import Chunk, Message
    from mcap.stream_reader import breakup_chunk

    if isinstance(record, Message):
        yield record
    elif isinstance(record, Chunk):
        for member in breakup_chunk(record, validate_crc=True):
            if isinstance(member, Message):
                yield member


def _record_at(source: IO[bytes], offset: int) -> McapRecord:
    from mcap.stream_reader import StreamReader

    source.seek(offset)
    return next(StreamReader(source, skip_magic=True, emit_chunks=True).records)


def _data_records(
    source: IO[bytes], chunks: Iterable[ChunkIndex] | None = None
) -> Iterator[tuple[int, McapRecord]]:
    """The store checked DataEnd at open. _messages checks each chunk as it expands it."""
    from mcap.records import DataEnd
    from mcap.stream_reader import StreamReader

    if chunks is not None:
        for chunk in chunks:
            offset = chunk.chunk_start_offset
            yield offset, _record_at(source, offset)
        return

    offset = source.tell()
    for record in StreamReader(source, emit_chunks=True).records:
        if isinstance(record, DataEnd):
            break
        yield offset, record
        offset = source.tell()


class McapObservationStoreConfig(ObservationStoreConfig):
    name: str = "<mcap>"


class McapObservationStore(ObservationStore[Any]):
    """Read-only metadata/query over one mcap channel. Payloads load lazily."""

    config: McapObservationStoreConfig
    _replay_source: IO[bytes] | None = None
    _ordered: _ReplayLocations | None = None

    def __init__(
        self,
        *,
        name: str,
        path: str,
        identity: os.stat_result,
        topic: str,
        channel_ids: set[int],
        codec: StreamCodec,
        count: int | None,
        size_bytes: Callable[[], int],
        observation_uses_publish_time: bool,
        chunks: list[ChunkIndex] | None,
    ) -> None:
        super().__init__(name=name)
        self._path = path
        self._identity = identity
        self._topic = topic
        self._channel_ids = channel_ids
        self._codec = codec
        self._count = count
        self._chunks = chunks
        self._size_bytes = size_bytes
        # Immutable channel metadata: this store never writes and each iterator
        # owns its own file reader, so timestamp selection has no async state.
        self._observation_uses_publish_time = observation_uses_publish_time

    @property
    def name(self) -> str:
        return self.config.name

    def _chunk_channel_count(self, chunk: ChunkIndex) -> int | None:
        chunk_counts = _chunk_counts(chunk)
        if chunk_counts is None:
            return None
        return sum(chunk_counts[channel_id] for channel_id in self._channel_ids)

    def _chunk_locations(self, source: IO[bytes], chunk: ChunkIndex) -> list[_Location]:
        # Index offsets order all messages in a chunk, including other channels.
        entries = sorted(
            (offset, stamp, entry.channel_id)
            for entry in _message_indexes(source, chunk)
            for stamp, offset in entry.records
        )
        rows = [
            _Location(stamp, stamp, chunk.chunk_start_offset, position)
            for position, (_, stamp, channel) in enumerate(entries)
            if channel in self._channel_ids
        ]
        expected = self._chunk_channel_count(chunk)
        if expected is not None and len(rows) != expected:
            raise InvalidMcapError(
                f"{self._path} index lists {expected} messages for {self._topic}, found {len(rows)}"
            )
        rows.sort(key=lambda row: row.log_time)
        return rows

    def _load_reopened(self, row: _Location) -> bytes:
        from mcap.stream_reader import CRCValidationError

        # A predicate can retain even a rejected row. Its reader is gone, so
        # reopen only that record, verifying it still belongs to this recording.
        try:
            with open(self._path, "rb") as reopened:
                _check_recording(reopened, self._identity)
                record = _record_at(reopened, row.offset)
                for position, message in enumerate(_messages(record)):
                    if (
                        position == row.position
                        and message.channel_id in self._channel_ids
                        and message.log_time == row.log_time
                    ):
                        return message.data
        except CRCValidationError as exc:
            raise InvalidMcapError(f"{self._path}: {exc}") from exc
        raise InvalidMcapError(f"{self._path} no longer contains the selected message")

    def _locations(self, source: IO[bytes], chunks: list[ChunkIndex] | None) -> list[_Location]:
        """Scan once in file order. Keep the indexes of messages, never their data."""
        rows: list[_Location] = []
        if chunks is not None and not self._observation_uses_publish_time:
            # A disjoint tail after an overlap need not decode the whole prefix.
            for chunk in chunks:
                rows.extend(self._chunk_locations(source, chunk))
        else:
            for offset, record in _data_records(source, chunks):
                for position, message in enumerate(_messages(record)):
                    if message.channel_id in self._channel_ids:
                        rows.append(
                            _Location(message.log_time, message.publish_time, offset, position)
                        )
        if self._count is not None and len(rows) != self._count and chunks == self._chunks:
            raise InvalidMcapError(
                f"{self._path} lists {self._count} messages for {self._topic}, found {len(rows)}"
            )
        # A stable sort makes the row number the same log-time id as SeekingReader's.
        rows.sort(key=lambda row: row.log_time)
        return rows

    def _tick(self, record: _Location | Message) -> int:
        return record.publish_time if self._observation_uses_publish_time else record.log_time

    def _indexed_rows(
        self, source: IO[bytes], chunks: list[ChunkIndex], reverse: bool, query: StreamQuery
    ) -> Iterator[tuple[int, _Location]]:
        """Non-overlapping log indexes need only the current chunk in memory."""
        assert self._count is not None
        lower = max((f.t1 for f in query.filters if isinstance(f, TimeRangeFilter)), default=-inf)
        upper = min((f.t for f in query.filters if isinstance(f, BeforeFilter)), default=inf)
        row_id = self._count - 1 if reverse else 0
        for chunk in reversed(chunks) if reverse else chunks:
            if self._replay_source is not None:
                if chunk.message_end_time < lower or chunk.message_start_time >= upper:
                    if reverse == (chunk.message_end_time < lower):
                        break
                    count = self._chunk_channel_count(chunk)
                    assert count is not None
                    row_id += -count if reverse else count
                    continue
            rows = self._chunk_locations(source, chunk)
            for row in reversed(rows) if reverse else rows:
                yield row_id, row
                row_id += -1 if reverse else 1

    def _scan_records(
        self,
        source: IO[bytes],
        query: StreamQuery,
        chunks: list[ChunkIndex] | None,
        *,
        metadata_only: bool = False,
        tick_range: tuple[int | None, int | None] | None = None,
    ) -> Iterator[tuple[int, Observation[Any]]]:
        from mcap.stream_reader import CRCValidationError

        publish = self._observation_uses_publish_time
        ordered = self._ordered if metadata_only else None
        replay = metadata_only and self._replay_source is not None
        sort_publish = query.order_field == "ts" and publish and ordered is None
        descending = query.order_field in ("ts", "id") and query.order_desc
        filter_first = descending and any(isinstance(f, PredicateFilter) for f in query.filters)
        stream_index = (
            metadata_only
            and ordered is None
            and not publish
            and chunks is not None
            and not filter_first
            and all(a.message_end_time <= b.message_start_time for a, b in pairwise(chunks))
        )
        rows = [] if stream_index or ordered else self._locations(source, chunks)
        ids: Iterable[int] = range(len(rows))
        if tick_range is not None:
            start_ns, end_ns = tick_range
            ids = [
                index
                for index in ids
                if (start_ns is None or self._tick(rows[index]) >= start_ns)
                and (end_ns is None or self._tick(rows[index]) <= end_ns)
            ]
        if descending and not sort_publish and not filter_first:
            ids = range(len(rows) - 1, -1, -1)
        if query.order_field in ("id", "ts"):
            query = replace(query, order_field=None, order_desc=False)

        # Ordered playback normally needs just the current chunk. Interleaved time ranges can
        # alternate between chunks on every row. On a revisit, save that channel's bytes once
        # so even adversarial ordering cannot cause a full decompression per message.
        current = -1
        payloads: dict[int, tuple[int, bytes]] = {}
        visited: set[int] = set()
        saved: dict[tuple[int, int], tuple[int, int]] = {}
        base = 0
        spill_end = ordered.slots * _SPAN.size if ordered else 0
        # The last tie can outlive iterator exhaustion. Keep the source and
        # spill alive for that delivery, clearing old spans on each new pass.
        if ordered:
            ordered.overflow.seek(0)
            ordered.overflow.truncate()
        with (
            nullcontext(ordered.overflow)
            if ordered
            else SpooledTemporaryFile(max_size=_SPOOL_BYTES)
        ) as overflow:

            def spill() -> None:
                """Only unconsumed siblings of an evicted chunk need space on disk."""
                nonlocal spill_end
                if spill_end > _SPOOL_BYTES:
                    overflow.rollover()
                for pos, (_, data) in payloads.items():
                    overflow.seek((base + pos) * _SPAN.size)
                    overflow.write(_SPAN.pack(spill_end, len(data)))
                    overflow.seek(spill_end)
                    overflow.write(data)
                    spill_end += len(data)

            def payload(row: _Location) -> bytes:
                nonlocal current, payloads, base
                if current != row.offset:
                    span = saved.get((row.offset, row.position))
                    if ordered:
                        overflow.seek((row.base + row.position) * _SPAN.size)
                        entry = overflow.read(_SPAN.size)
                        if entry and any(entry):
                            span = _SPAN.unpack(entry)
                    if span is not None:
                        start, length = span
                        overflow.seek(start)
                        return overflow.read(length)
                    # Replay suspends one iterator per stream. Keep only this stream's bytes
                    # at their original positions, even when a camera shares the chunk.
                    record = _record_at(source, row.offset)
                    loaded = {
                        position: (message.log_time, message.data)
                        for position, message in enumerate(_messages(record))
                        if message.channel_id in self._channel_ids
                    }
                    if ordered and payloads:
                        spill()
                    if stream_index and row.offset < current and not descending:
                        # A single pending prior must not displace the boundary chunk.
                        prior = loaded.get(row.position)
                        if prior is None or prior[0] != row.log_time:
                            raise InvalidMcapError(f"{self._path} index does not match prior")
                        return prior[1]
                    payloads = loaded
                    base = row.base
                    current = row.offset
                    if current in visited and not overflow.closed:
                        overflow.seek(0, os.SEEK_END)
                        for position, (_, data) in payloads.items():
                            saved[current, position] = overflow.tell(), len(data)
                            overflow.write(data)
                    elif not replay and not stream_index and len(payloads) > 1:
                        visited.add(current)
                found = payloads.pop(row.position, None) if ordered else payloads.get(row.position)
                if found is None or found[0] != row.log_time:
                    raise InvalidMcapError(
                        f"{self._path} index does not match message for {self._topic}"
                    )
                return found[1]

            def read_payload(row: _Location) -> bytes:
                if not source.closed:
                    try:
                        return payload(row)
                    except CRCValidationError as exc:
                        raise InvalidMcapError(f"{self._path}: {exc}") from exc
                return self._load_reopened(row)

            def observations() -> Iterator[Observation[Any]]:
                entries: Iterable[tuple[int, _Location]]
                if ordered:
                    entries = enumerate(ordered.rows(descending))
                elif stream_index and chunks is not None:
                    entries = self._indexed_rows(source, chunks, descending, query)
                else:
                    entries = ((index, rows[index]) for index in ids)
                for index, row in entries:
                    yield Observation(
                        id=index,
                        ts=self._tick(row) if replay else _seconds(self._tick(row)),
                        data_type=self._codec.payload_type,
                        _loader=_PayloadLoader(partial(read_payload, row), self._codec.decode),
                    )

            if sort_publish or filter_first:
                # Predicates see log order on every page. Sort only matching IDs, not payloads.
                matching = replace(query, offset_val=None, limit_val=None)
                selected = [obs.id for obs in matching.apply(observations())]
                if sort_publish:
                    selected.sort(
                        key=lambda index: _seconds(rows[index].publish_time), reverse=descending
                    )
                else:
                    selected.reverse()
                ids = selected
                query = StreamQuery(offset_val=query.offset_val, limit_val=query.limit_val)

            for obs in query.apply(observations()):
                if metadata_only:
                    yield 0, obs
                    continue
                # A predicate may already have decoded the row. Otherwise detach only selected
                # bytes so the observation remains usable after the iterator closes.
                if obs._loader is not None:
                    obs._loader = partial(self._codec.decode, payload(rows[obs.id]))
                yield self._tick(rows[obs.id]), obs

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

    def _iter_records(
        self,
        q: StreamQuery,
        *,
        end_time: int | None,
        start_time: int | None = None,
        tick_range: tuple[int | None, int | None] | None = None,
    ) -> Generator[tuple[int, Observation[Any]], None, None]:
        from mcap.reader import make_reader
        from mcap.stream_reader import CRCValidationError

        native = q.order_field == "id" or (
            q.order_field == "ts" and not self._observation_uses_publish_time
        )
        reverse = native and q.order_desc
        chunks = self._chunks
        if chunks is not None:
            if end_time is not None:
                chunks = [chunk for chunk in chunks if chunk.message_start_time < end_time]
            if not chunks:
                return

        # A generic sort retains offset + limit payloads, or the whole stream without a limit.
        # Keep the fast indexed path when the sort can hold only the requested page.
        needs_sort = q.order_field is not None and not native
        try:
            with open(self._path, "rb") as source:
                _check_recording(source, self._identity)
                # Only overlaps inside the window can fill the reader's queue.
                if (
                    chunks is None
                    or (
                        reverse
                        and any(isinstance(condition, PredicateFilter) for condition in q.filters)
                    )
                    or (needs_sort and (q.limit_val is None or q.offset_val))
                    or any(
                        earlier.message_end_time > later.message_start_time
                        for earlier, later in pairwise(chunks)
                    )
                ):
                    yield from self._scan_records(source, q, chunks, tick_range=tick_range)
                    return

                # Preserve the original log IDs when seeking from either end.
                assert self._count is not None
                first_id = self._count - 1 if reverse else 0
                cutoff = end_time if reverse else start_time
                if cutoff is not None and self._chunks is not None:
                    for chunk in self._chunks:
                        if reverse and chunk.message_end_time < cutoff:
                            continue
                        if not reverse and chunk.message_start_time >= cutoff:
                            continue
                        if chunk.message_start_time >= cutoff or chunk.message_end_time < cutoff:
                            count = self._chunk_channel_count(chunk)
                            assert count is not None
                            first_id += -count if reverse else count
                            continue
                        for entry in _message_indexes(source, chunk):
                            if entry.channel_id in self._channel_ids:
                                if reverse:
                                    first_id -= sum(stamp >= cutoff for stamp, _ in entry.records)
                                else:
                                    first_id += sum(stamp < cutoff for stamp, _ in entry.records)
                    source.seek(0)
                messages = make_reader(source, validate_crcs=True).iter_messages(
                    topics=[self._topic], start_time=start_time, end_time=end_time, reverse=reverse
                )

                def build_observation(obs_id: int, tick: int, data: bytes) -> Observation[Any]:
                    return Observation(
                        id=obs_id,
                        ts=_seconds(tick),
                        data_type=self._codec.payload_type,
                        _loader=partial(self._codec.decode, data),
                    )

                if tick_range is not None:
                    start_ns, end_ns = tick_range
                    for index, (_, _, message) in enumerate(messages):
                        tick = self._tick(message)
                        if (start_ns is not None and tick < start_ns) or (
                            end_ns is not None and tick > end_ns
                        ):
                            continue
                        yield tick, build_observation(first_id + index, tick, message.data)
                    return

                def observations() -> Iterator[Observation[Any]]:
                    for index, (_, _, message) in enumerate(messages):
                        yield build_observation(
                            first_id - index if reverse else first_id + index,
                            self._tick(message),
                            message.data,
                        )

                selection = replace(q, order_field=None, order_desc=False) if native else q
                for obs in selection.apply(observations()):
                    yield 0, obs
        except CRCValidationError as exc:
            raise InvalidMcapError(f"{self._path}: {exc}") from exc

    def query(self, q: StreamQuery) -> Iterator[Observation[Any]]:
        if q.limit_val == 0:
            return
        records = self._iter_records(q, end_time=self._end_time(q))
        try:
            for _, obs in records:
                yield obs
        finally:
            records.close()

    def _read_tick_range(
        self, start_ns: int | None, end_ns: int | None
    ) -> Iterator[tuple[int, Observation[Any]]]:
        """Yield ``(wire_tick_ns, obs)`` in log order for ``start_ns <= tick <= end_ns``."""
        if (end_ns is not None and end_ns < 0) or (
            start_ns is not None and end_ns is not None and start_ns > end_ns
        ):
            return
        if self._observation_uses_publish_time:
            start_time = end_time = None
        else:
            # SeekingReader.iter_messages includes start_time and excludes end_time;
            # +1 keeps exact end_ns.
            start_time = start_ns if start_ns is not None and start_ns > 0 else None
            end_time = None if end_ns is None else end_ns + 1
        yield from self._iter_records(
            StreamQuery(),
            start_time=start_time,
            end_time=end_time,
            tick_range=(start_ns, end_ns),
        )

    def count(self, q: StreamQuery) -> int:
        if not q.filters and q.search_text is None and q.search_vec is None:
            if self._count is None:
                return sum(1 for _ in self.query(replace(q, order_field=None)))
            _check_recording(self._path, self._identity)
            n = self._count
            if q.offset_val:
                n = max(0, n - q.offset_val)
            if q.limit_val is not None:
                n = min(n, q.limit_val)
            return n
        return sum(1 for _ in self.query(q))

    def size_bytes(self) -> int | None:
        return self._size_bytes()

    def _query_metadata(self, q: StreamQuery) -> Iterator[Observation[Any]]:
        """Use the same selection as a scan but leave payloads at their locations."""
        from mcap.stream_reader import CRCValidationError

        if q.limit_val == 0:
            return
        try:
            with (
                nullcontext(self._replay_source)
                if self._replay_source is not None
                else open(self._path, "rb")
            ) as source:
                _check_recording(source, self._identity)
                records = self._scan_records(source, q, self._chunks, metadata_only=True)
                with closing_rows(records):
                    for _, obs in records:
                        yield obs
        except CRCValidationError as exc:
            raise InvalidMcapError(f"{self._path}: {exc}") from exc

    def fetch_by_ids(self, ids: list[int]) -> list[Observation[Any]]:
        want = set(ids)
        return [obs for obs in self.query(StreamQuery()) if obs.id in want]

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
        name_of = {topic: name for name, topic in (streams or {}).items()}  # topic -> override
        # Anchor delayed reads to this directory without collapsing '..' across a symlink.
        self._path = str(Path(self.config.path).absolute())
        summary, statistics, self._identity = _read_recording(self._path, validate_data=True)
        # SeekingReader skips chunks without message indexes, misses chunks omitted from
        # chunk_indexes, and drops reverse=True when falling back without chunk indexes.
        indexed = _indexed_counts(summary)
        self._chunks = (
            sorted(summary.chunk_indexes, key=lambda chunk: chunk.chunk_start_offset)
            if indexed is not None
            else None
        )
        counts = indexed if indexed is not None else statistics.channel_message_counts
        known = sum(counts.values()) == statistics.message_count
        self._stream_topic: dict[str, str] = {}  # stream name -> topic
        self._channel_ids: dict[str, set[int]] = {}
        self._available: dict[str, int | None] = {}  # stream name -> message count
        self._observation_uses_publish_time: dict[str, bool] = {}
        # Channels with no registered codec are still exposed, as Stream[bytes] via
        # _BYTES_CODEC — reachable but undecoded. _raw maps their stream name to the
        # source schema so summary() can flag them [raw bytes: <schema>].
        self._raw: dict[str, str | None] = {}  # raw stream name -> source schema
        self._ambiguous: dict[str, str] = {}  # stream name two topics fold to -> error
        signatures: dict[str, tuple[Any, ...]] = {}
        # ROS topics folding to one slug (`a/b_c`, `a_b/c`) keep their `/` as `__` instead
        folded = Counter(
            _slug(t)
            for t in {ch.topic for ch in summary.channels.values()}
            if _dimos_wire(t) is None
        )
        for cid, ch in summary.channels.items():
            schema = summary.schemas.get(ch.schema_id)
            schema_signature = (schema.name, schema.encoding, schema.data) if schema else None
            signature = (
                ch.message_encoding,
                schema_signature,
                tuple(sorted(ch.metadata.items())),
            )
            if ch.topic in signatures and signatures[ch.topic] != signature:
                raise ValueError(f"MCAP topic {ch.topic!r} has conflicting channel definitions")
            signatures[ch.topic] = signature
            count = counts.get(cid, 0)
            name = name_of.get(ch.topic) or _slug(ch.topic)
            if ch.topic not in name_of and folded[name] > 1 and _dimos_wire(ch.topic) is None:
                name = ch.topic.removeprefix("rt/").strip("/").replace("/", "__")
            taken = self._stream_topic.get(name)
            if taken is not None and taken != ch.topic:
                # Two topics, one name. One port carrying two types is
                # the type's to tell apart (`shared` -> `shared_Imu`); two
                # ports folding to one slug is a naming decision for
                # `streams=`, not something to guess at.
                wire, had = _dimos_wire(ch.topic), _dimos_wire(taken)
                if wire is not None and had is not None and wire[0] == had[0]:
                    name = f"{name}_{wire[1].__name__}"
                if self._stream_topic.get(name, ch.topic) != ch.topic:
                    # Only an error for whoever reads that stream; the rest still opens
                    self._ambiguous[name] = (
                        f"stream {name!r} would name both {taken!r} and {ch.topic!r};"
                        " pass streams= to name them apart"
                    )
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
            self._stream_topic[name] = ch.topic
            self._channel_ids.setdefault(name, set()).add(cid)
            self._available[name] = (self._available.get(name) or 0) + count if known else None
            self._observation_uses_publish_time[name] = (
                ch.metadata.get("dimos.observation_time") == "publish_time"
            )
            if ch.topic not in self._codecs and _dimos_wire(ch.topic) is None:
                self._raw[name] = sch.name if sch else None

    def list_streams(self) -> list[str]:
        return sorted((set(self._available) | set(self._streams)) - set(self._ambiguous))

    def ambiguous_streams(self) -> dict[str, str]:
        """Stream names two topics fold to (name -> error), left out of :meth:`list_streams`."""
        return dict(self._ambiguous)

    def pose_counts(self) -> dict[str, int]:
        """Zero for every stream: the mcap reader attaches no poses."""
        return dict.fromkeys(self.list_streams(), 0)

    def raw_schemas(self) -> dict[str, str | None]:
        return dict(self._raw)

    @contextmanager
    def _replay_index(self, names: set[str], stopped: Callable[[], bool]) -> Iterator[None]:
        """On the private playback store, keep wire ticks through the merge.

        A log index normally streams directly. Share one location pass across
        every selected publish clock (or all channels of an unindexed file).
        """
        from mcap.stream_reader import CRCValidationError

        with ExitStack() as stack:
            source = stack.enter_context(open(self._path, "rb"))
            _check_recording(source, self._identity)
            scanned: dict[int, McapObservationStore] = {}
            ports: list[McapObservationStore] = []
            try:
                for name in names:
                    backend: Any = self.stream(name)._source
                    assert isinstance(backend, Backend)
                    port = backend.metadata_store
                    assert isinstance(port, McapObservationStore)
                    ports.append(port)
                    port._replay_source = source
                    chunks = port._chunks
                    if chunks is None or port._observation_uses_publish_time:
                        port._ordered = _ReplayLocations(stack)
                        scanned.update(dict.fromkeys(port._channel_ids, port))
                    elif any(
                        a.message_end_time > b.message_start_time for a, b in pairwise(chunks)
                    ):
                        index = port._ordered = _ReplayLocations(stack)
                        for chunk in chunks:
                            if stopped():
                                break
                            for row in port._chunk_locations(source, chunk):
                                index.add(row.log_time, row.log_time, row.offset, row.position)
                if scanned:
                    selected = (
                        None
                        if self._chunks is None
                        else (
                            chunk
                            for chunk in self._chunks
                            if not scanned.keys().isdisjoint(chunk.message_index_offsets)
                        )
                    )
                    source.seek(0)
                    try:
                        for offset, record in _data_records(source, selected):
                            if stopped():
                                break
                            for pos, msg in enumerate(_messages(record)):
                                owner = scanned.get(msg.channel_id)
                                if owner is not None:
                                    assert owner._ordered is not None
                                    owner._ordered.add(owner._tick(msg), msg.log_time, offset, pos)
                    except CRCValidationError as exc:
                        raise InvalidMcapError(f"{self._path}: {exc}") from exc
                for port in ports:
                    if port._ordered is not None and not stopped():
                        if port._count is not None and port._ordered.count != port._count:
                            raise InvalidMcapError(
                                f"{self._path} inconsistent count for {port.name}"
                            )
                        port._ordered.order(stack, stopped)
                yield
            finally:
                for port in ports:
                    port._replay_source = None
                    port._ordered = None

    def _stream_with_ticks(
        self,
        name: str,
        start_ns: int | None = None,
        end_ns: int | None = None,
    ) -> Iterator[tuple[int, Observation[Any]]]:
        """Read one stream bounded by exact integer wire ticks (ns), in log order."""
        backend: Any = self.stream(name)._source
        if not isinstance(backend, Backend) or not isinstance(
            backend.metadata_store, McapObservationStore
        ):
            raise TypeError(f"MCAP stream {name!r} is not backed by McapObservationStore")
        return backend.metadata_store._read_tick_range(start_ns, end_ns)

    @cached_property
    def _topic_bytes(self) -> dict[str, int]:
        from mcap.stream_reader import CRCValidationError

        try:
            return _payload_bytes(self._path, self._identity, self._chunks)
        except CRCValidationError as exc:
            raise InvalidMcapError(f"{self._path}: {exc}") from exc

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
        channel_ids = self._channel_ids[name]
        chunks = self._chunks
        if chunks is not None:
            chunks = [
                chunk for chunk in chunks if not channel_ids.isdisjoint(chunk.message_index_offsets)
            ]
            if not chunks and self._available[name]:
                # The index contradicts the channel count. Verify it with a full scan.
                chunks = None
        obs = McapObservationStore(
            name=name,
            path=self._path,
            identity=self._identity,
            topic=topic,
            channel_ids=channel_ids,
            codec=codec,
            count=self._available[name],
            chunks=chunks,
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
