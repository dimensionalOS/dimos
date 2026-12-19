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

from collections.abc import Iterator
from dataclasses import dataclass
from itertools import islice
from pathlib import Path
from unittest.mock import patch

import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops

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


@pytest.mark.parametrize("backend", ["memory", "pickle"])
def test_absolute_window_skips_first_timestamp_and_excludes_end(
    backend: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    store: TimeSeriesStore[SampleData] = (
        InMemoryStore() if backend == "memory" else LegacyPickleStore(tmp_path)
    )
    store.save(SampleData("a", 10.0), SampleData("b", 10.4), SampleData("c", 10.6))
    spy = mocker.spy(store, "first_timestamp")

    assert [item.value for _, item in store.iterate_items(from_timestamp=10.4, duration=0.2)] == [
        "b"
    ]
    assert spy.call_count == 0


@pytest.mark.parametrize("backend", ["memory", "pickle"])
def test_empty_loop_completes_and_nonempty_loop_repeats(backend: str, tmp_path: Path) -> None:
    store: TimeSeriesStore[SampleData] = (
        InMemoryStore() if backend == "memory" else LegacyPickleStore(tmp_path)
    )
    store.save(SampleData("later", 20), SampleData("selected", 10))
    # Exercise both public readers, including pickle files saved out of timestamp order.
    looped = store.iterate_ts if isinstance(store, LegacyPickleStore) else store.iterate_items
    # Bound the number of reads so a regression cannot hang the test suite.
    real_iter_items = store._iter_items
    scans = 0

    def bounded_iter_items(
        start: float | None = None, end: float | None = None
    ) -> Iterator[tuple[float, SampleData]]:
        nonlocal scans
        scans += 1
        assert scans <= 2, "repeated empty scan"
        return real_iter_items(start=start, end=end)

    expected_all = (
        [(20, SampleData("later", 20)), (10, SampleData("selected", 10))]
        if backend == "pickle"
        else [(10, SampleData("selected", 10)), (20, SampleData("later", 20))]
    )
    expected_seek_zero = [expected_all[0]] if backend == "pickle" else expected_all
    expected_duration_only = expected_all if backend == "pickle" else [expected_all[0]]

    with patch.object(store, "_iter_items", side_effect=bounded_iter_items):
        assert list(looped()) == expected_all
        assert scans == 1

        scans = 0
        assert list(looped(seek=0)) == expected_seek_zero
        assert scans == 2

        scans = 0
        assert list(looped(duration=1)) == expected_duration_only
        assert scans == 2

        scans = 0
        assert list(looped(seek=0, duration=1)) == [expected_all[0]]
        assert scans == 2

        scans = 0
        assert list(looped(from_timestamp=110, loop=True)) == []
        assert scans == 1

        scans = 0
        assert list(looped(seek=100, loop=True)) == []
        assert scans == 2

        scans = 0
        assert list(looped(duration=0, loop=True)) == []
        assert scans == 0

        scans = 0
        assert list(looped(seek=0, duration=0, loop=True)) == []
        assert scans == 0

        scans = 0
        assert list(looped(from_timestamp=20, duration=0, loop=True)) == []
        assert scans == 0

    assert list(looped(from_timestamp=10, duration=1)) == [(10, SampleData("selected", 10))]
    selection = looped(from_timestamp=10, duration=1, loop=True)
    assert [ts for ts, _ in islice(selection, 3)] == [10, 10, 10]


@pytest.mark.parametrize("backend", ["memory", "pickle"])
def test_adjacent_clips_and_timestamp_ties(backend: str, tmp_path: Path) -> None:
    store: TimeSeriesStore[SampleData] = (
        InMemoryStore() if backend == "memory" else LegacyPickleStore(tmp_path)
    )
    origin = 1_700_000_000.0
    store.save(
        SampleData("a", origin),
        SampleData("b1", origin + 0.4),
        SampleData("b2", origin + 0.4),
        SampleData("c", origin + (0.4 + 0.2)),
    )
    reader = store.iterate_ts if isinstance(store, LegacyPickleStore) else store.iterate_items

    assert [item.value for _, item in reader(duration=0.4)] == ["a"]
    assert [item.value for _, item in reader(seek=0.0, duration=0.4)] == ["a"]
    assert [item.value for _, item in reader(seek=0.4, duration=0.2)] == ["b1", "b2"]
    assert [item.value for _, item in reader(seek=0.4 + 0.2, duration=0.2)] == ["c"]
    assert list(reader(seek=0.4, duration=0.0, loop=True)) == []
