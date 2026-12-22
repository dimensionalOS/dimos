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
from contextlib import closing
import math
from pathlib import Path
import sqlite3
import sys
from typing import Any
from unittest.mock import patch

import numpy as np
import pytest

from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.codecs.pickle import PickleCodec
from dimos.memory.store.base import Store
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.stream import Stream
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
            writer = mcap_writer.Writer(output)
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


def test_bounds_of_selected_observations(recording: Store) -> None:
    odom: Stream[PoseStamped] = recording.stream("odom")
    assert odom.get_time_range() == (10.0, 10.02)
    assert odom.order_by("ts", desc=True).limit(2).get_time_range() == (10.01, 10.02)
    assert odom.before(10.02).offset(1).get_time_range() == (10.01, 10.01)
    empty_stream: Stream[PoseStamped] = recording.stream("empty")
    for empty in (empty_stream, odom.limit(0), odom.offset(3)):
        with pytest.raises(LookupError):
            empty.get_time_range()

    seen: list[str] = []

    def keep(row: Observation[PoseStamped]) -> bool:
        seen.append(row.data.frame_id)
        return row.data.frame_id != "1"

    page = odom.filter(keep).order_by("ts", desc=True).offset(1).limit(1)
    expected = [row.ts for row in page]
    visits = seen.copy()
    seen.clear()
    assert page.get_time_range() == (min(expected), max(expected))
    assert seen == visits

    # Simulate the live guard without starting a subscription.
    with patch.object(Stream, "is_live", return_value=True):
        assert odom.get_time_range() == (10.0, 10.02)
        with pytest.raises(TypeError):
            odom.map(lambda row: row).get_time_range()


def test_bounds_keep_sqlite_ties_and_transformed_ids(tmp_path: Path) -> None:
    with SqliteStore(path=str(tmp_path / "ticks.db")) as store:
        ticks = store.stream("ticks", int)
        for timestamp in (4.0, 2.0, 1.0, 3.0):
            ticks.append(1, ts=timestamp)
        # A covering index on (value, ts) can change the order of equal values.
        store._registry_conn.execute("CREATE INDEX by_value_time ON ticks(value, ts)")
        store._registry_conn.execute("CREATE INDEX by_value ON ticks(value)")
        for offset in (0, 1):
            tied = ticks.order_by("value").limit(1).offset(offset)
            (visible,) = [row.ts for row in tied]
            assert tied.get_time_range() == (visible, visible)

        seen: list[int] = []

        def remap(row: Observation[int]) -> Observation[int]:
            seen.append(row.id)
            return row.derive_lazy(id=row.id % 2, ts=-row.ts)

        page = ticks.map(remap).order_by("id", desc=True).offset(1).limit(2)
        assert page.get_time_range() == (-2.0, -1.0)
        assert seen == [1, 2, 3, 4]


@pytest.mark.parametrize("payload_type", [int, object])
def test_bounds_of_inline_eager_sqlite_page(tmp_path: Path, payload_type: type[Any]) -> None:
    with SqliteStore(path=str(tmp_path / "ticks.db")) as store:
        ticks = store.stream("ticks", payload_type, eager_blobs=True)
        for sample in (3, 1, 2):
            ticks.append(sample, ts=float(sample))
        page = ticks.order_by("ts").offset(1).limit(2)
        assert [row.data for row in page] == [2, 3]
        assert page.get_time_range() == (2.0, 3.0)
        assert "2 items" in page.summary()
        assert ticks.filter(lambda row: row.data == 2).get_time_range() == (2.0, 2.0)
        assert not store._registry_conn.execute(
            "SELECT 1 FROM sqlite_master WHERE name = 'ticks_blob'"
        ).fetchone()
        if payload_type is object:
            ticks.append(b"x", ts=4.0)
            assert [row.data for row in page] == [2, 3]
            assert ticks.before(4).count() == 3
            assert ticks.get_time_range() == (1.0, 4.0)
            assert "4 items" in ticks.summary()
            assert [row.data for row in ticks] == [3, 1, 2, b"x"]


def test_inline_nan_keeps_frame_readable_in_bounded_memory() -> None:
    with MemoryStore() as store:
        samples = store.stream("mixed", object, blob_store=MemoryBlobStore(max_items=1))
        samples.append(b"frame", ts=1.0)
        samples.append(math.nan, ts=2.0)

        frames = samples.filter(lambda sample: sample.data == b"frame")
        assert frames.get_time_range() == (1.0, 1.0)
        last_value = samples.last().data
        assert isinstance(last_value, float) and math.isnan(last_value)


@pytest.mark.parametrize("payload_type", [float, np.float64, object])
@pytest.mark.parametrize("eager", [True, False])
def test_bounds_of_inline_sqlite_nan(tmp_path: Path, payload_type: type[Any], eager: bool) -> None:
    path = str(tmp_path / "values.db")
    scalar_type = float if payload_type is object else payload_type
    with SqliteStore(path=path) as store:
        samples = store.stream("samples", payload_type, eager_blobs=eager)
        samples.append(scalar_type(1.0), ts=1.0)
        samples.append(scalar_type(math.nan), ts=2.0)
    with SqliteStore(path=path, read_only=True) as reader:
        samples = reader.stream("samples")
        assert samples.data_type is payload_type
        assert samples.count() == 2
        assert samples.get_time_range() == (1.0, 2.0)
        last = samples.last()
        assert last.data_type is payload_type
        assert isinstance(last.data, scalar_type) and math.isnan(last.data)
        assert samples.filter(lambda row: math.isnan(row.data)).get_time_range() == (2.0, 2.0)


def test_bounds_close_transformed_readers(tmp_path: Path) -> None:
    def reject(row: Observation[Any]) -> bool:
        raise ValueError("bad sample")

    path = str(tmp_path / "ticks.db")
    with (
        SqliteStore(path=path) as store,
        closing(sqlite3.connect(path, timeout=0)) as checkpoint_conn,
    ):
        primary = store.stream("primary", int, page_size=1)
        secondary = store.stream("secondary", int, page_size=1)
        for index in range(4):
            primary.append(index, ts=float(index))
            secondary.append(index, ts=float(index))
        mapped = secondary.map(lambda row: row)
        for view in (
            mapped.filter(reject),
            primary.filter(reject).align(mapped, tolerance=0.1),
        ):
            for read in (view.count, view.get_time_range):
                secondary.append(5, ts=5.0)
                with pytest.raises(ValueError, match="bad sample") as error:
                    read()
                assert error.traceback
                assert checkpoint_conn.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()[0] == 0
        with patch.object(secondary, "is_live", return_value=True), pytest.raises(TypeError):
            primary.align(secondary, tolerance=0.1).get_time_range()


@pytest.mark.parametrize("start, stop, expected", [(3, 2, [5.0]), (-1, 6, [4.0, 1.0, 3.0, 5.0])])
def test_bounds_of_sqlite_slices(
    tmp_path: Path, start: int, stop: int, expected: list[float]
) -> None:
    with SqliteStore(path=str(tmp_path / "ticks.db")) as store:
        ticks = store.stream("ticks", bytes, eager_blobs=True)
        for timestamp in (4.0, 1.0, 2.0, 3.0, 5.0):
            ticks.append(b"sample", ts=timestamp)
        store._registry_conn.execute("DELETE FROM ticks_blob WHERE id = 3")
        store._registry_conn.commit()
        page = ticks.range_seek(start, stop)
        assert [row.ts for row in page] == expected
        assert page.count() == len(expected)
        assert page.get_time_range() == (min(expected), max(expected))
        assert f"{len(expected)} items" in page.summary()


def test_bounds_preserve_sqlite_join_and_defer_decode(tmp_path: Path) -> None:
    codec = PickleCodec()
    with SqliteStore(path=str(tmp_path / "ticks.db")) as store:
        ticks = store.stream("ticks", bytes, codec=codec, eager_blobs=True)
        assert ticks.count() == 0
        with pytest.raises(LookupError):
            ticks.get_time_range()
        assert list(ticks) == []
        for timestamp in (4.0, 1.0, 2.0, 3.0):
            ticks.append(b"sample", ts=timestamp)
        assert ticks.count() == 4
        store._registry_conn.execute("DELETE FROM ticks_blob WHERE id = 2")
        store._registry_conn.commit()
        with patch.object(codec, "decode", wraps=codec.decode) as decode:
            assert ticks.order_by("ts").limit(2).get_time_range() == (2.0, 3.0)
            selected = ticks.filter(lambda row: row.id > 1)
            assert selected.get_time_range() == (2.0, 3.0)
            assert "2 items" in selected.summary()
            assert ticks.count() == 3
            assert ticks.before(3.0).count() == 1
            assert ticks.offset(3).summary().endswith(": empty")
            decode.assert_not_called()
            same = ticks.filter(lambda row: row.load() is row.data)
            with closing(sqlite3.connect(store.config.path, timeout=0)) as checkpoint_conn:
                with pytest.raises(ValueError) as error:
                    same.range_seek(3, 2).get_time_range()
                assert error.traceback
                assert checkpoint_conn.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone() == (
                    0,
                    0,
                    0,
                )
            with patch.object(SqliteBlobStore, "get", side_effect=AssertionError("joined blob")):
                assert same.get_time_range() == (2.0, 4.0)
                assert decode.call_count == 3
                assert same.count() == 3
                assert decode.call_count == 6

                ordered = same.order_by("ts")
                decode.reset_mock()
                assert ordered.get_time_range() == (2.0, 4.0)
                assert decode.call_count == 3  # One pass without a timestamp index.
                store._registry_conn.execute("CREATE INDEX by_time ON ticks(ts)")
                decode.reset_mock()
                assert ordered.get_time_range() == (2.0, 4.0)
                assert decode.call_count == 2  # Both endpoints match.

        # Once a row requires a blob, missing storage must not expose metadata alone.
        store._registry_conn.execute("DROP TABLE ticks_blob")
        for read in (ticks.count, ticks.get_time_range, ticks.first):
            with pytest.raises(sqlite3.OperationalError, match="ticks_blob"):
                read()


@pytest.mark.parametrize("eager", [False, True])
def test_bounds_read_only_selected_external_blobs(tmp_path: Path, eager: bool) -> None:
    blobs = SqliteBlobStore(path=str(tmp_path / "blobs.db"))
    with SqliteStore(path=str(tmp_path / "ticks.db")) as store:
        ticks = store.stream("ticks", bytes, blob_store=blobs, eager_blobs=eager, page_size=1)
        ticks.append(b"ok", ts=3.0)
        ticks.append(b"missing", ts=2.0)
        ticks.append(b"ok", ts=1.0)
        blobs.delete("ticks", 2)
        with patch.object(blobs, "get", wraps=blobs.get) as get:
            assert ticks.get_time_range() == (1.0, 3.0)
            assert "2 items" in ticks.filter(lambda row: row.id > 1).summary()
            get.assert_not_called()
            # Both endpoints match. Reading the intervening payload would raise.
            assert ticks.filter(lambda row: row.data == b"ok").get_time_range() == (1.0, 3.0)
            assert get.call_count == 2

        # External predicates run before eager loading, so load() does not cache.
        fresh = ticks.filter(lambda row: row.load() is not row.data)
        assert fresh.limit(1).get_time_range() == (3.0, 3.0)
        with closing(sqlite3.connect(store.config.path, timeout=0)) as checkpoint_conn:
            with pytest.raises(KeyError) as error:
                fresh.before(3.0).get_time_range()
            assert error.traceback
            assert checkpoint_conn.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()[0] == 0


@pytest.mark.parametrize("chunked", [True, False])
def test_bounds_of_log_time_pages(tmp_path: Path, chunked: bool) -> None:
    mcap_writer = pytest.importorskip("mcap.writer")
    records = pytest.importorskip("mcap.records")
    path = tmp_path / "ticks.mcap"
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, use_chunking=chunked, chunk_size=1)
        writer.start()
        channel = writer.register_channel("ticks", "raw", 0)
        for timestamp in (1, 3, 2, 2, 4, 5, 6, 7):
            writer.add_message(channel, timestamp * 10**9, bytes([timestamp]), 0)
        writer.finish()
    with McapStore(path=str(path)) as store:
        ticks: Stream[bytes] = store.stream("ticks")
        for invalid in (ticks.range_seek(3, 2), ticks.offset(-1), ticks.limit(sys.maxsize + 1)):
            with pytest.raises(ValueError):
                invalid.count()
        window = ticks.time_range(2, 6).order_by("ts", desc=True).offset(1).limit(3)
        visible = [row.ts for row in window]
        assert window.get_time_range() == (min(visible), max(visible))
        with (
            patch.object(records.Message, "read", wraps=records.Message.read) as read,
            patch.object(records.MessageIndex, "read", wraps=records.MessageIndex.read) as indexes,
        ):
            ends = ticks.filter(lambda row: row.data[0] in (1, 7))
            assert ends.get_time_range() == (1.0, 7.0)
            if chunked:
                assert read.call_count == 2
            read.reset_mock()
            assert ticks.get_time_range() == (1.0, 7.0)
            if chunked:
                assert read.call_count == 2
                read.reset_mock()
                assert window.limit(1).get_time_range() == (5.0, 5.0)
                assert read.call_count == 1
                assert indexes.call_count <= 2
                indexes.reset_mock()
                read.reset_mock()
                assert ticks.offset(1).get_time_range() == (2.0, 7.0)
                assert indexes.call_count <= 3
                assert read.call_count <= 3  # Two chunks share the lower endpoint.
                read.reset_mock()
                deep = ticks.order_by("id", desc=True).offset(7).limit(1)
                assert deep.get_time_range() == (1.0, 1.0)
                assert read.call_count == 1  # Skip distant chunks via the index.


@pytest.mark.parametrize(
    "step_ns, messages_per_chunk",
    [pytest.param(5_000, 1, id="dense"), pytest.param(10**9, 2, id="early-overlap")],
)
def test_log_time_tail_reads_only_the_last_chunk(
    tmp_path: Path, step_ns: int, messages_per_chunk: int
) -> None:
    mcap_writer = pytest.importorskip("mcap.writer")
    records = pytest.importorskip("mcap.records")
    path = tmp_path / "tail.mcap"
    payload = bytes(256)
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output, chunk_size=messages_per_chunk * len(payload))
        writer.start()
        channel = writer.register_channel("ticks", "raw", 0)
        # In pairs, only the first two chunks overlap. The tail is isolated.
        for tick in (1, 3, 2, 4, 5, 6, 7, 8):
            writer.add_message(channel, tick * step_ns, payload, 0)
        writer.finish()
    with (
        McapStore(path=str(path)) as store,
        patch.object(records.Message, "read", wraps=records.Message.read) as messages,
        patch.object(records.MessageIndex, "read", wraps=records.MessageIndex.read) as indexes,
    ):
        tail = store.stream("ticks", bytes).order_by("ts", desc=True).limit(1)
        assert tail.get_time_range() == (8 * step_ns / 1e9,) * 2
        assert (messages.call_count, indexes.call_count) == (messages_per_chunk, 0)
        for field in ("ts", "id"):
            messages.reset_mock()
            indexes.reset_mock()
            page = tail.order_by(field, desc=True).offset(1)
            assert page.get_time_range() == (7 * step_ns / 1e9,) * 2
            assert (messages.call_count, indexes.call_count) == (2, 0)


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
