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
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass, replace
from functools import cached_property, partial
import io
from itertools import pairwise
from math import inf, isfinite
import os
import re
import shlex
import sys
from typing import IO, TYPE_CHECKING, Any, Protocol, cast, runtime_checkable
import warnings

from dimos.memory.backend import Backend, closing_rows, timestamp_bounds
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
    AfterFilter,
    AtFilter,
    BeforeFilter,
    NearFilter,
    StreamQuery,
    TimeRangeFilter,
)
from dimos.memory.type.observation import Observation
from dimos.msgs.helpers import lcm_msg_type, resolve_msg_type
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.rospubsub_conversion import get_dimos_type

if TYPE_CHECKING:
    from mcap.records import ChunkIndex, Statistics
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


def read_summary(path: str) -> tuple[Summary, Statistics]:
    """Read the index of the mcap at *path*, or raise :class:`InvalidMcapError`."""
    from mcap.reader import FOOTER_SIZE, make_reader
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
    if summary is None or summary.statistics is None:
        raise InvalidMcapError(
            f"{path} was written without an index (no summary section or no statistics)"
        )
    return summary, summary.statistics


# channel id, sequence, log time, publish time
_MESSAGE_FIELDS_BYTES = 2 + 4 + 8 + 8
# opcode, record length
_RECORD_PREFIX_BYTES = 1 + 8


def _payload_bytes(path: str) -> dict[str, int]:
    """Payload bytes per topic, opening chunks only to look for schema or channel records.

    The index sizes a message as the gap to the next one, which such a record would inflate.
    """
    from mcap.data_stream import ReadDataStream, RecordBuilder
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


def _in_log_window(chunk: ChunkIndex, query: StreamQuery) -> bool:
    """Exclude chunks only when a time filter rules out their entire log interval."""
    start = chunk.message_start_time / 1e9
    end = chunk.message_end_time / 1e9
    for bound in query.filters:
        if isinstance(bound, AfterFilter) and end <= bound.t:
            return False
        if isinstance(bound, BeforeFilter) and start >= bound.t:
            return False
        if isinstance(bound, TimeRangeFilter) and (end < bound.t1 or start > bound.t2):
            return False
        if isinstance(bound, AtFilter):
            # Subtract as in AtFilter.matches to preserve rounding at the boundary.
            closest = min(max(bound.t, start), end)
            if abs(closest - bound.t) > bound.tolerance:
                return False
    return True


def _indexed_log_page(
    source: IO[bytes], summary: Summary, topic: str, query: StreamQuery
) -> tuple[float, float] | None:
    """Locate a time-only page without expanding skipped chunks. IDs follow log order."""
    from mcap.records import MessageIndex
    from mcap.stream_reader import StreamReader

    reverse = bool(query.order_field and query.order_desc)
    channels = {
        channel_id for channel_id, channel in summary.channels.items() if channel.topic == topic
    }
    chunks = []
    for chunk in summary.chunk_indexes:
        if query.filters and not _in_log_window(chunk, query):
            continue
        if not chunk.message_index_offsets:
            return None
        if not channels.isdisjoint(chunk.message_index_offsets):
            chunks.append(chunk)
    chunks.sort(key=lambda chunk: chunk.message_start_time)

    def indexed_rows(descending: bool) -> Iterator[Observation[Any]]:
        for chunk in reversed(chunks) if descending else chunks:
            stamps: list[int] = []
            for channel_id, position in chunk.message_index_offsets.items():
                if channel_id not in channels:
                    continue
                source.seek(position)
                index = next(StreamReader(source, skip_magic=True).records, None)
                if not isinstance(index, MessageIndex) or index.channel_id != channel_id:
                    raise InvalidMcapError(f"Invalid message index for {topic!r} at {position}")
                stamps.extend(stamp for stamp, _ in index.records)
            stamps.sort(reverse=descending)
            for stamp in stamps:
                yield Observation(ts=stamp / 1e9)

    if all(
        prev_chunk.message_end_time <= next_chunk.message_start_time
        for prev_chunk, next_chunk in pairwise(chunks)
    ):
        page = replace(query, order_field=None).apply(indexed_rows(reverse))
        if query.limit_val is not None or len(chunks) <= 1:
            return timestamp_bounds(page)
        # A nonempty suffix ends at the last match of the entire filtered stream.
        # Seek from the other end without skipping the offset a second time.
        first = next(page, None)
        if first is None:
            raise LookupError("No matching observation")
        last = next(StreamQuery(filters=query.filters).apply(indexed_rows(not reverse)))
        return (last.ts, first.ts) if reverse else (first.ts, last.ts)
    # An overlapping chunk can contribute anywhere in the page.
    matches = StreamQuery(filters=query.filters).apply(indexed_rows(reverse))
    return timestamp_bounds(matches, replace(query, order_field="ts"))


# The mcap reader cuts at whole nanoseconds and observation times are float seconds. Reading
# this far past a time bound keeps rounding from dropping a match. The exact filters still run.
_TIME_SLACK_NS = 1_000_000
# Bound the number of skipped messages before switching to the message index.
_MAX_DIRECT_TAIL_OFFSET = 4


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
        has_chunk_index: bool = False,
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
        self._has_chunk_index = has_chunk_index

    @property
    def name(self) -> str:
        return self.config.name

    def _iter(
        self, reverse: bool = False, end_time: int | None = None
    ) -> Iterator[Observation[Any]]:
        from mcap.reader import make_reader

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
        return int(end) + _TIME_SLACK_NS if isfinite(end) else None

    def query(self, q: StreamQuery) -> Iterator[Observation[Any]]:
        end_time = self._end_time(q)
        # MCAP is natively log-time ordered, so id ordering never needs a sort.
        # Native DimOS recordings expose publish_time as observation ts; source
        # time can differ from log/reception order and must use the generic sort.
        if q.order_field == "id" or (
            q.order_field == "ts" and not self._observation_uses_publish_time
        ):
            # A reversed read numbers ids back from the channel's last message: read it whole.
            rows = self._iter(reverse=q.order_desc, end_time=None if q.order_desc else end_time)
            q = replace(q, order_field=None, order_desc=False)
        else:
            rows = self._iter(end_time=end_time)
        with closing_rows(rows):
            yield from q.apply(rows)

    def can_seek_time(self, query: StreamQuery) -> bool:
        # Unchunked readers can ignore reverse. Reverse also loses the end-time
        # cutoff, so retain the bounded forward pass for short windows.
        return (
            self._has_chunk_index
            and not self._observation_uses_publish_time
            and self._end_time(query) is None
        )

    def native_time_range(self, query: StreamQuery) -> tuple[float, float] | None:
        from mcap.reader import make_reader

        if self._observation_uses_publish_time:
            if query.order_field != "ts":
                return None
            # No publish-time index. Run predicates in log order and rank only metadata.
            self.warn_if_unposed(query)
            source = replace(query, order_field=None, offset_val=None, limit_val=None)
            with closing_rows(self.query(source)) as rows:
                return timestamp_bounds(rows, query)

        if (
            query.order_field not in (None, "id", "ts")
            or query.search_text is not None
            or query.limit_val == 0
            or any(
                type(query_filter) not in (AfterFilter, BeforeFilter, AtFilter, TimeRangeFilter)
                for query_filter in query.filters
            )
        ):
            return None

        # The reverse reader can reach a nearby row even if earlier chunks overlap.
        offset = query.offset_val or 0
        short_tail = query.order_desc and offset <= _MAX_DIRECT_TAIL_OFFSET
        if query.limit_val == 1 and not query.filters and (not offset or short_tail):
            return None

        with open(self._path, "rb") as source_file:
            reader = make_reader(source_file)
            summary = reader.get_summary()
            if not summary or not summary.chunk_indexes:
                # The unchunked reader can ignore reverse. Follow the actual iterator.
                return None
            bounds = None
            if (
                query.offset_val
                or query.limit_val is not None
                or any(isinstance(query_filter, AtFilter) for query_filter in query.filters)
            ):
                bounds = _indexed_log_page(source_file, summary, self._topic, query)
                if bounds is None:
                    return None
                query = StreamQuery(filters=(TimeRangeFilter(*bounds),))
            earliest = max(
                (
                    query_filter.t1 if isinstance(query_filter, TimeRangeFilter) else query_filter.t
                    for query_filter in query.filters
                    if isinstance(query_filter, (TimeRangeFilter, AfterFilter))
                ),
                default=-inf,
            )
            start = int(earliest * 1e9) - _TIME_SLACK_NS if isfinite(earliest * 1e9) else None
            end = self._end_time(query)

            def endpoint(reverse: bool) -> float:
                for _, _, message in reader.iter_messages(
                    topics=[self._topic], start_time=start, end_time=end, reverse=reverse
                ):
                    row: Observation[Any] = Observation(ts=message.log_time / 1e9)
                    if all(query_filter.matches(row) for query_filter in query.filters):
                        return row.ts
                raise LookupError("No matching observation")

            first = endpoint(False)
            last = first if bounds and bounds[0] == bounds[1] else endpoint(True)
            if bounds and (first, last) != bounds:
                raise InvalidMcapError(f"{self._path}: message times disagree with the index")
            return first, last

    def count(self, q: StreamQuery) -> int:
        # Invalid pages must raise the same islice error as iteration.
        if (
            not q.filters
            and q.search_text is None
            and q.search_vec is None
            and all(
                bound is None or 0 <= bound <= sys.maxsize for bound in (q.offset_val, q.limit_val)
            )
        ):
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
        name_of = {topic: name for name, topic in (streams or {}).items()}  # topic -> override
        summary, statistics = read_summary(self.config.path)
        self._has_chunk_index = bool(summary.chunk_indexes)
        self._stream_topic: dict[str, str] = {}  # stream name -> topic
        self._available: dict[str, int] = {}  # stream name -> message count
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
            count = statistics.channel_message_counts.get(cid, 0)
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
            self._available[name] = self._available.get(name, 0) + count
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
            has_chunk_index=self._has_chunk_index,
        )
        return Backend(
            metadata_store=obs,
            codec=codec_for(ptype),  # storage codec, unused (blob_store=None)
            data_type=ptype,
            blob_store=None,
            vector_store=None,
            notifier=SubjectNotifier(),
        )
