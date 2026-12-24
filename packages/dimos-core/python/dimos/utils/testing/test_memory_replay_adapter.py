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
from pathlib import Path
import sqlite3

import pytest

from dimos.memory.store.sqlite import SqliteStore
from dimos.utils.testing.replay import MemoryReplayAdapter, _close_all


@pytest.fixture
def replay(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[MemoryReplayAdapter[int]]:
    with SqliteStore(path=str(tmp_path / "recording.db")) as store:
        stream = store.stream("odom", int)
        for i, ts in enumerate([10.02, 10.0, 10.01]):
            stream.append(i, ts=ts)
        monkeypatch.setattr("dimos.utils.testing.replay._get_store", lambda _: store)
        yield MemoryReplayAdapter("recording/odom")


def test_first_timestamp_uses_earliest_source_timestamp(replay: MemoryReplayAdapter[int]) -> None:
    assert replay.first_timestamp() == 10.0


def test_seek_uses_earliest_source_timestamp(replay: MemoryReplayAdapter[int]) -> None:
    assert list(replay.iterate_ts(seek=0.005)) == [(10.02, 0), (10.01, 2)]


def test_duration_uses_earliest_source_timestamp(replay: MemoryReplayAdapter[int]) -> None:
    assert list(replay.iterate_ts(duration=0.015)) == [(10.0, 1), (10.01, 2)]


def test_find_closest_seek_uses_earliest_source_timestamp(replay: MemoryReplayAdapter[int]) -> None:
    assert replay.find_closest_seek(0.005) == 0


def test_adapter_excludes_the_end_of_an_explicit_window(
    replay: MemoryReplayAdapter[int], monkeypatch: pytest.MonkeyPatch
) -> None:
    assert list(replay.iterate_ts(seek=0)) == [(10.02, 0), (10.0, 1), (10.01, 2)]
    assert list(replay.iterate_ts(duration=0.01)) == [(10.0, 1)]
    assert list(replay.iterate_ts(seek=0, duration=0.01)) == [(10.0, 1)]
    assert list(replay.iterate_ts(from_timestamp=10.01, duration=0.01)) == [(10.01, 2)]

    def unexpected_store_lookup(_dataset: str) -> object:
        raise AssertionError("empty window must not open the store")

    monkeypatch.setattr("dimos.utils.testing.replay._get_store", unexpected_store_lookup)
    assert list(replay.iterate_ts(duration=0, loop=True)) == []
    assert list(replay.iterate_ts(seek=0, duration=0, loop=True)) == []
    assert list(replay.iterate_ts(from_timestamp=10.01, duration=0, loop=True)) == []

    received: list[int] = []
    completed: list[bool] = []
    replay.stream(duration=0, loop=True).subscribe(
        on_next=received.append, on_completed=lambda: completed.append(True)
    )
    assert received == []
    assert completed == [True]


def test_replay_does_not_change_the_recording(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "nested" / "recording.db"
    with SqliteStore(path=path) as store:
        store.stream("odom", int).append(17, ts=1.0)
    # Rollback mode: a writable open would switch the file to WAL.
    with closing(sqlite3.connect(path)) as db:
        db.execute("PRAGMA journal_mode=DELETE")
    original = path.read_bytes()
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("dimos.utils.testing.replay._stores", {})

    try:
        name = "nested/recording.db/odom"
        assert list(MemoryReplayAdapter(name).iterate_ts()) == [(1.0, 17)]
        other = tmp_path / "other"
        with SqliteStore(path=other / "nested" / "recording.db") as store:
            store.stream("odom", int).append(23)
        monkeypatch.chdir(other)
        assert MemoryReplayAdapter(name).first() == 23
        assert MemoryReplayAdapter(path / "odom").first() == 17
    finally:
        _close_all()

    assert path.read_bytes() == original
