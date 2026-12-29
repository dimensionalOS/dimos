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
"""Tests for TimeSeriesStore implementations."""

from dataclasses import dataclass
from itertools import islice
from pathlib import Path

import pytest
from reactivex import operators as ops
from reactivex.testing import TestScheduler

from dimos.types.timestamped import Timestamped
from dimos.utils.testing.legacy_pickle import LegacyPickleStore
from dimos.utils.timeseries.base import TimeSeriesStore
from dimos.utils.timeseries.inmemory import InMemoryStore


@dataclass
class SampleData(Timestamped):
    """Simple timestamped data for testing."""

    value: str

    def __init__(self, value: str, ts: float) -> None:
        super().__init__(ts)
        self.value = value

    def __eq__(self, other: object) -> bool:
        if isinstance(other, SampleData):
            return self.value == other.value and self.ts == other.ts
        return False


def make_in_memory_store() -> TimeSeriesStore[SampleData]:
    return InMemoryStore[SampleData]()


testdata: list[tuple[object, str]] = [
    (lambda: make_in_memory_store(), "InMemoryStore"),
]


@pytest.mark.parametrize("store_factory,store_name", testdata)
class TestTimeSeriesStore:
    """Parametrized tests for all TimeSeriesStore implementations."""

    def test_save_and_load(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("data_at_1", 1.0))
        store.save(SampleData("data_at_2", 2.0))

        assert store.load(1.0) == SampleData("data_at_1", 1.0)
        assert store.load(2.0) == SampleData("data_at_2", 2.0)
        assert store.load(3.0) is None

    def test_find_closest_timestamp(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Exact match
        assert store._find_closest_timestamp(2.0) == 2.0

        # Closest to 1.4 is 1.0
        assert store._find_closest_timestamp(1.4) == 1.0

        # Closest to 1.6 is 2.0
        assert store._find_closest_timestamp(1.6) == 2.0

        # With tolerance
        assert store._find_closest_timestamp(1.4, tolerance=0.5) == 1.0
        assert store._find_closest_timestamp(1.4, tolerance=0.3) is None

    def test_iter_items(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Should iterate in timestamp order
        items = list(store._iter_items())
        assert items == [
            (1.0, SampleData("a", 1.0)),
            (2.0, SampleData("b", 2.0)),
            (3.0, SampleData("c", 3.0)),
        ]

    def test_iter_items_with_range(self, store_factory, store_name):
        store = store_factory()
        store.save(
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
            SampleData("d", 4.0),
        )

        # Start only
        items = list(store._iter_items(start=2.0))
        assert items == [
            (2.0, SampleData("b", 2.0)),
            (3.0, SampleData("c", 3.0)),
            (4.0, SampleData("d", 4.0)),
        ]

        # End only
        items = list(store._iter_items(end=3.0))
        assert items == [(1.0, SampleData("a", 1.0)), (2.0, SampleData("b", 2.0))]

        # Both
        items = list(store._iter_items(start=2.0, end=4.0))
        assert items == [(2.0, SampleData("b", 2.0)), (3.0, SampleData("c", 3.0))]

    def test_empty_store(self, store_factory, store_name):
        store = store_factory()

        assert store.load(1.0) is None
        assert store._find_closest_timestamp(1.0) is None
        assert list(store._iter_items()) == []

    def test_first_and_first_timestamp(self, store_factory, store_name):
        store = store_factory()

        # Empty store
        assert store.first() is None
        assert store.first_timestamp() is None

        # Add data (in chronological order)
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Should return first by timestamp
        assert store.first_timestamp() == 1.0
        assert store.first() == SampleData("a", 1.0)

    def test_find_closest(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Exact match
        assert store.find_closest(2.0) == SampleData("b", 2.0)

        # Closest to 1.4 is 1.0
        assert store.find_closest(1.4) == SampleData("a", 1.0)

        # Closest to 1.6 is 2.0
        assert store.find_closest(1.6) == SampleData("b", 2.0)

        # With tolerance
        assert store.find_closest(1.4, tolerance=0.5) == SampleData("a", 1.0)
        assert store.find_closest(1.4, tolerance=0.3) is None

    def test_find_closest_seek(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 10.0), SampleData("b", 11.0), SampleData("c", 12.0))

        # Seek 0 = first item (10.0)
        assert store.find_closest_seek(0.0) == SampleData("a", 10.0)

        # Seek 1.0 = 11.0
        assert store.find_closest_seek(1.0) == SampleData("b", 11.0)

        # Seek 1.4 -> closest to 11.4 is 11.0
        assert store.find_closest_seek(1.4) == SampleData("b", 11.0)

        # Seek 1.6 -> closest to 11.6 is 12.0
        assert store.find_closest_seek(1.6) == SampleData("c", 12.0)

        # With tolerance
        assert store.find_closest_seek(1.4, tolerance=0.5) == SampleData("b", 11.0)
        assert store.find_closest_seek(1.4, tolerance=0.3) is None

    def test_iterate(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Should iterate in timestamp order, returning data only (not tuples)
        items = list(store.iterate())
        assert items == [
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        ]

    def test_iterate_with_seek_and_duration(self, store_factory, store_name):
        store = store_factory()
        store.save(
            SampleData("a", 10.0),
            SampleData("b", 11.0),
            SampleData("c", 12.0),
            SampleData("d", 13.0),
        )

        # Seek from start
        items = list(store.iterate(seek=1.0))
        assert items == [
            SampleData("b", 11.0),
            SampleData("c", 12.0),
            SampleData("d", 13.0),
        ]

        # Duration
        items = list(store.iterate(duration=2.0))
        assert items == [SampleData("a", 10.0), SampleData("b", 11.0)]

        # Seek + duration
        items = list(store.iterate(seek=1.0, duration=2.0))
        assert items == [SampleData("b", 11.0), SampleData("c", 12.0)]

        # from_timestamp
        items = list(store.iterate(from_timestamp=12.0))
        assert items == [SampleData("c", 12.0), SampleData("d", 13.0)]

    def test_variadic_save(self, store_factory, store_name):
        store = store_factory()

        # Save multiple items at once
        store.save(
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        )

        assert store.load(1.0) == SampleData("a", 1.0)
        assert store.load(2.0) == SampleData("b", 2.0)
        assert store.load(3.0) == SampleData("c", 3.0)

    def test_pipe_save(self, store_factory, store_name):
        import reactivex as rx

        store = store_factory()

        # Create observable with test data
        source = rx.of(
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        )

        # Pipe through store.pipe_save — should save and pass through
        results: list[SampleData] = []
        source.pipe(store.pipe_save).subscribe(results.append)

        # Data should be saved
        assert store.load(1.0) == SampleData("a", 1.0)
        assert store.load(2.0) == SampleData("b", 2.0)
        assert store.load(3.0) == SampleData("c", 3.0)

        # Data should also pass through
        assert results == [
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        ]

    def test_consume_stream(self, store_factory, store_name):
        import reactivex as rx

        store = store_factory()

        # Create observable with test data
        source = rx.of(
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        )

        # Consume stream — should save all items
        disposable = store.consume_stream(source)

        # Data should be saved
        assert store.load(1.0) == SampleData("a", 1.0)
        assert store.load(2.0) == SampleData("b", 2.0)
        assert store.load(3.0) == SampleData("c", 3.0)

        disposable.dispose()

    def test_iterate_items(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        items = list(store.iterate_items())
        assert items == [
            (1.0, SampleData("a", 1.0)),
            (2.0, SampleData("b", 2.0)),
            (3.0, SampleData("c", 3.0)),
        ]

        # With seek
        items = list(store.iterate_items(seek=1.0))
        assert len(items) == 2
        assert items[0] == (2.0, SampleData("b", 2.0))

    async def test_stream_basic(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        # Stream at high speed (essentially instant)
        results = await store.stream(speed=1000.0).pipe(ops.to_list())

        assert results == [
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
        ]


@pytest.mark.parametrize("store_factory,store_name", testdata)
class TestCollectionAPI:
    """Test new collection API methods on all backends."""

    def test_len(self, store_factory, store_name):
        store = store_factory()
        assert len(store) == 0
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))
        assert len(store) == 3

    def test_iter(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0))
        items = list(store)
        assert items == [SampleData("a", 1.0), SampleData("b", 2.0)]

    def test_last_timestamp(self, store_factory, store_name):
        store = store_factory()
        assert store.last_timestamp() is None
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))
        assert store.last_timestamp() == 3.0

    def test_last(self, store_factory, store_name):
        store = store_factory()
        assert store.last() is None
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))
        assert store.last() == SampleData("c", 3.0)

    def test_start_end_ts(self, store_factory, store_name):
        store = store_factory()
        assert store.start_ts is None
        assert store.end_ts is None
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))
        assert store.start_ts == 1.0
        assert store.end_ts == 3.0

    def test_time_range(self, store_factory, store_name):
        store = store_factory()
        assert store.time_range() is None
        store.save(SampleData("a", 1.0), SampleData("b", 5.0))
        assert store.time_range() == (1.0, 5.0)

    def test_duration(self, store_factory, store_name):
        store = store_factory()
        assert store.duration() == 0.0
        store.save(SampleData("a", 1.0), SampleData("b", 5.0))
        assert store.duration() == 4.0

    def test_find_before(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        assert store.find_before(0.5) is None
        assert store.find_before(1.0) is None  # strictly before
        assert store.find_before(1.5) == SampleData("a", 1.0)
        assert store.find_before(2.5) == SampleData("b", 2.0)
        assert store.find_before(10.0) == SampleData("c", 3.0)

    def test_find_after(self, store_factory, store_name):
        store = store_factory()
        store.save(SampleData("a", 1.0), SampleData("b", 2.0), SampleData("c", 3.0))

        assert store.find_after(0.5) == SampleData("a", 1.0)
        assert store.find_after(1.0) == SampleData("b", 2.0)  # strictly after
        assert store.find_after(2.5) == SampleData("c", 3.0)
        assert store.find_after(3.0) is None  # strictly after
        assert store.find_after(10.0) is None

    def test_slice_by_time(self, store_factory, store_name):
        store = store_factory()
        store.save(
            SampleData("a", 1.0),
            SampleData("b", 2.0),
            SampleData("c", 3.0),
            SampleData("d", 4.0),
        )

        # [2.0, 4.0) should include b, c
        result = store.slice_by_time(2.0, 4.0)
        assert result == [SampleData("b", 2.0), SampleData("c", 3.0)]


@pytest.fixture(params=["memory", "pickle"])
def same_time_store(request, tmp_path: Path) -> TimeSeriesStore[SampleData]:
    if request.param == "pickle":
        store = LegacyPickleStore[SampleData](tmp_path)
    else:
        store = make_in_memory_store()
    store.save(SampleData("a", 1.0), SampleData("b", 1.0))
    return store


def test_realtime_pauses_only_between_passes(same_time_store, mocker):
    sleep = mocker.patch("dimos.utils.timeseries.base.time").sleep
    frames = same_time_store.iterate_realtime(loop=True, speed=2)
    assert [frame.value for frame in islice(frames, 4)] == ["a", "b"] * 2
    sleep.assert_called_once_with(0.05)


def test_stream_pauses_only_between_passes(same_time_store, mocker):
    scheduler = TestScheduler()
    mocker.patch("dimos.utils.testing.replay.time").time.side_effect = lambda: scheduler.clock
    arrivals = []
    stream = same_time_store.stream(loop=True, speed=2).pipe(ops.take(4))
    with stream.subscribe(
        lambda frame: arrivals.append((scheduler.clock, frame.value)), scheduler=scheduler
    ):
        scheduler.advance_by(1)
    assert arrivals == [(0.0, "a"), (0.0, "b"), (0.05, "a"), (0.05, "b")]
