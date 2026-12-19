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

from collections.abc import Iterator
from pathlib import Path
import sqlite3
from typing import Any
from weakref import WeakValueDictionary

import pytest
from pytest_mock import MockerFixture

from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.buffer import KeepLast
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.base import Store
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.observation import Observation
from dimos.memory.utils.time_window import RecordingWindow, recording_start
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped


@pytest.fixture(params=["memory", "sqlite", "mcap"])
def recording(request: pytest.FixtureRequest, tmp_path: Path) -> Iterator[Store]:
    streams: dict[str, list[float]] = {
        "empty": [],
        "odom": [10.02, 10.00, 10.01],
        "camera": [10.025, 10.006, 10.014],
    }
    store: Store
    if request.param == "mcap":
        mcap_writer = pytest.importorskip("mcap.writer")
        path = tmp_path / "recording.mcap"
        with path.open("wb") as output:
            writer = mcap_writer.Writer(output, chunk_size=128)
            writer.start(profile="dimos")
            for name, timestamps in streams.items():
                channel = writer.register_channel(
                    topic=name,
                    message_encoding="lcm",
                    schema_id=0,
                    metadata={
                        "dimos.payload_type": "dimos.msgs.geometry_msgs.PoseStamped.PoseStamped",
                        "dimos.observation_time": "publish_time",
                    },
                )
                for i, ts in enumerate(timestamps):
                    writer.add_message(
                        channel_id=channel,
                        log_time=(20 + i) * 1_000_000_000,
                        publish_time=round(ts * 1_000_000_000),
                        data=PoseStamped(ts=ts, frame_id=str(i)).lcm_encode(),
                    )
            writer.finish()
        with McapStore(path=str(path)) as store:
            yield store
    else:
        store = (
            SqliteStore(path=str(tmp_path / "recording.db"))
            if request.param == "sqlite"
            else MemoryStore()
        )
        with store:
            for name, timestamps in streams.items():
                stream = store.stream(name, PoseStamped)
                for i, ts in enumerate(timestamps):
                    stream.append(PoseStamped(ts=ts, frame_id=str(i)), ts=ts)
            yield store


def test_recording_start_is_the_earliest_source_timestamp(recording: Store) -> None:
    assert recording_start(recording) == 10.0


def test_time_range_uses_observation_times_in_any_arrival_order(recording: Store) -> None:
    odom = recording.stream("odom")
    assert odom.first().ts == 10.02
    assert odom.get_time_range() == (10.0, 10.02)


def test_time_range_preserves_the_selected_rows(recording: Store) -> None:
    odom = recording.stream("odom")
    assert odom.offset(1).get_time_range() == (10.0, 10.01)
    assert odom.before(10.02).limit(1).get_time_range() == (10.0, 10.0)
    assert odom.order_by("ts", desc=True).limit(2).get_time_range() == (10.01, 10.02)
    assert odom.filter(lambda o: o.data.frame_id == "2").get_time_range() == (10.01, 10.01)


def test_time_range_of_ordered_suffix(recording: Store) -> None:
    odom = recording.stream("odom")
    assert odom.order_by("ts").offset(1).get_time_range() == (10.01, 10.02)
    assert odom.order_by("ts", desc=True).offset(1).get_time_range() == (10.0, 10.01)
    later = odom.filter(lambda o: o.ts > 10).order_by("ts")
    assert later.get_time_range() == (10.01, 10.02)
    assert later.offset(1).get_time_range() == (10.02, 10.02)
    with pytest.raises(LookupError):
        odom.order_by("ts").offset(3).get_time_range()


@pytest.mark.parametrize(
    "field, error", [("timestamp", sqlite3.OperationalError), ("time-ms", ValueError)]
)
def test_time_range_validates_sqlite_order(
    sqlite_store: SqliteStore, field: str, error: type[Exception]
) -> None:
    stream = sqlite_store.stream("ticks", int)
    stream.append(1, ts=4.0)
    ordered = stream.order_by(field)
    for view in (ordered, ordered.limit(1)):
        with pytest.raises(error):
            list(view)
        with pytest.raises(error):
            view.get_time_range()


def test_time_range_loads_eager_blobs_only_for_payload_predicates(
    session: Store, file_blob_store: FileBlobStore, mocker: MockerFixture
) -> None:
    codec = LcmCodec(PoseStamped)
    options = {"blob_store": file_blob_store} if isinstance(session, MemoryStore) else {}
    stream = session.stream("odom", PoseStamped, codec=codec, eager_blobs=True, **options)
    for i, ts in enumerate((4.0, 1.0, 2.0)):
        stream.append(PoseStamped(ts=ts, frame_id=str(i)), ts=ts)
    reads = mocker.spy(file_blob_store, "get")
    decodes = mocker.spy(codec, "decode")

    assert stream.get_time_range() == (1.0, 4.0)
    assert stream.filter(lambda o: o.ts > 1).offset(1).get_time_range() == (2.0, 2.0)
    reads.assert_not_called()
    decodes.assert_not_called()
    assert stream.filter(lambda o: o.data.frame_id == "1").get_time_range() == (1.0, 1.0)
    assert decodes.call_count == 3


@pytest.mark.parametrize("chunked", [True, False])
def test_log_time_range_after_offset(
    tmp_path: Path, chunked: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    writer = pytest.importorskip("mcap.writer")
    reader = pytest.importorskip("mcap.reader").SeekingReader
    path = tmp_path / "ticks.mcap"
    with path.open("wb") as output:
        w = writer.Writer(output, use_chunking=chunked, chunk_size=64)
        w.start()
        channel = w.register_channel(topic="ticks", message_encoding="raw", schema_id=0)
        for ts in range(1, 11):
            w.add_message(channel_id=channel, log_time=ts * 10**9, publish_time=0, data=b"tick")
        w.finish()

    read: list[int] = []
    messages = reader.iter_messages

    def track(*args: Any, **kwargs: Any) -> Iterator[Any]:
        for item in messages(*args, **kwargs):
            read.append(item[2].log_time)
            yield item

    monkeypatch.setattr(reader, "iter_messages", track)
    with McapStore(path=str(path)) as store:
        stream = store.stream("ticks")
        assert stream.offset(1).get_time_range() == (2.0, 10.0)
        if chunked:
            assert len(read) == 3
            read.clear()
            assert stream.order_by("ts", desc=True).offset(1).get_time_range() == (1.0, 9.0)
            assert len(read) == 3
            read.clear()
            assert stream.range_seek(0, stream.count()).get_time_range() == (1.0, 10.0)
            assert len(read) == 2
            read.clear()
            reverse = stream.order_by("id", desc=True).offset(1)
            assert reverse.limit(9).get_time_range() == (1.0, 9.0)
            assert len(read) == 3
            read.clear()
            assert reverse.limit(2).get_time_range() == (8.0, 9.0)
            assert len(read) == 3
            read.clear()
            later = stream.after(1.0)
            assert later.limit(20).get_time_range() == (2.0, 10.0)
            assert len(read) == 3
            read.clear()
            assert stream.after(2.0).limit(9).get_time_range() == (3.0, 10.0)
            assert len(read) == 4
            read.clear()
            assert later.limit(2).get_time_range() == (2.0, 3.0)
            assert len(read) == 3
            read.clear()
            # The opposite scan rejects ticks 10 through 4 before reaching tick 3.
            assert stream.at(2.0).limit(8).get_time_range() == (1.0, 3.0)
            assert len(read) == 9
            read.clear()
            assert stream.before(10.0).limit(9).get_time_range() == (1.0, 9.0)
            assert len(read) == 3
            read.clear()
            assert later.order_by("ts", desc=True).limit(9).get_time_range() == (2.0, 10.0)
            assert len(read) == 3
            read.clear()
            window = stream.time_range(2.0, 9.0).order_by("id", desc=True).offset(1)
            assert window.limit(7).get_time_range() == (2.0, 8.0)
            assert len(read) == 4
            assert window.limit(6).get_time_range() == (3.0, 8.0)
            read.clear()
            early = stream.before(4.0).order_by("ts", desc=True).offset(1)
            assert early.limit(9).get_time_range() == (1.0, 2.0)
            assert max(read) <= 4 * 10**9
        with pytest.raises(LookupError):
            stream.offset(10).get_time_range()

    # A chunk index without channel counts cannot prove a limit covers the stream.
    with path.open("rb") as source:
        summary = reader(source).get_summary()
    summary.statistics.channel_message_counts.clear()
    monkeypatch.setattr(reader, "get_summary", lambda self: summary)
    with McapStore(path=str(path)) as store:
        assert store.stream("ticks").limit(2).get_time_range() == (1.0, 2.0)


def test_time_range_orders_transformed_ids_without_retaining_rows(
    memory_store: MemoryStore,
) -> None:
    stream = memory_store.stream("depth", int)
    for i in range(12):
        stream.append(i, ts=float(i + 1))
    live: WeakValueDictionary[int, Observation[int]] = WeakValueDictionary()
    peak = 0

    def remap(obs: Observation[int]) -> Observation[int]:
        nonlocal peak
        row = obs.derive_lazy(id=obs.id % 2)
        live[obs.id] = row
        peak = max(peak, len(live))
        return row

    view = stream.map(remap).order_by("id", desc=True)
    assert view.get_time_range() == (1.0, 12.0)
    # ID 1 comes first, with timestamps 2, 4, 6, ... in encounter order.
    assert view.offset(1).get_time_range() == (1.0, 12.0)
    assert view.offset(1).limit(2).get_time_range() == (4.0, 6.0)
    assert peak <= 3


def test_time_range_reads_transformed_metadata_at_yield(memory_store: MemoryStore) -> None:
    stream = memory_store.stream("ticks", int)
    for ts in (4.0, 1.0, 7.0):
        stream.append(0, ts=ts)

    def reuse(rows: Iterator[Observation[int]]) -> Iterator[Observation[int]]:
        row = Observation(_data=0)
        for obs in rows:
            row.ts = obs.ts
            yield row

    view = stream.transform(reuse)
    assert view.order_by("ts").limit(1).get_time_range() == (1.0, 1.0)
    assert view.order_by("id").offset(1).get_time_range() == (1.0, 7.0)


def test_time_range_raises_for_an_empty_view(recording: Store) -> None:
    with pytest.raises(LookupError):
        recording.stream("empty").get_time_range()
    with pytest.raises(LookupError):
        recording.stream("odom").limit(0).get_time_range()


def test_time_range_rejects_live_streams(memory_store: MemoryStore) -> None:
    buffer = KeepLast[Any]()
    buffer.close()  # A missing guard must fail the test without waiting for a message.
    with pytest.raises(TypeError, match="live"):
        memory_store.stream("odom", PoseStamped).live(buffer).get_time_range()


def _window(recording: Store, name: str, seek: float, duration: float | None) -> list[Any]:
    window = RecordingWindow.from_store(recording, seek, duration)
    return list(window.apply(recording.stream(name)).order_by("ts"))


def test_seek_uses_earliest_source_timestamp(recording: Store) -> None:
    rows = _window(recording, "odom", 0.005, None)
    assert [(o.ts, o.data.frame_id) for o in rows] == [(10.01, "2"), (10.02, "0")]


def test_seek_uses_shared_recording_start(recording: Store) -> None:
    rows = _window(recording, "camera", 0.005, None)
    assert [o.ts for o in rows] == [10.006, 10.014, 10.025]


def test_duration_uses_earliest_source_timestamp(recording: Store) -> None:
    assert [o.ts for o in _window(recording, "odom", 0.0, 0.015)] == [10.0, 10.01]
