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
from types import SimpleNamespace

import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops
from reactivex.testing import TestScheduler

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


def test_equal_timestamp_frames_stay_together_on_each_pass(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    with SqliteStore(path=str(tmp_path / "camera.db")) as sqlite_store:
        stream = sqlite_store.stream("camera", int)
        for value in (1, 2):
            stream.append(value, ts=10.0)
        mocker.patch("dimos.utils.testing.replay._get_store", return_value=sqlite_store)
        clock = TestScheduler()
        mocker.patch("dimos.utils.testing.replay.time", SimpleNamespace(time=lambda: clock.clock))
        replay = MemoryReplayAdapter[int]("recording/camera")
        events = []
        with (
            replay.stream(loop=True)
            .pipe(ops.take(4))
            .subscribe(lambda value: events.append((clock.clock, value)), scheduler=clock)
        ):
            clock.advance_to(1)
        assert events == [(0, 1), (0, 2), (0.05, 1), (0.05, 2)]


def test_single_frame_pointcloud_loop_preserves_fields(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    import numpy as np

    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

    def fields_of(msg: PointCloud2) -> dict[str, list[list[float]]]:
        pts = msg.pointcloud_tensor.point
        return {field: pts[field].numpy().tolist() for field in sorted(pts)}

    path = tmp_path / "cloud.db"
    with SqliteStore(path=str(path)) as store:
        ch = store.stream("cloud", PointCloud2)
        for timestamp in (10.0, 11.0, 13.0):
            ch.append(
                PointCloud2.from_numpy(
                    np.array([[1.0, 2.0, 3.0]], np.float32),
                    timestamp=timestamp,
                    frame_id="local",
                    intensities=np.array([timestamp + 0.25], np.float32),
                ),
                ts=timestamp,
            )
    clock = TestScheduler()
    seen: list[tuple[float, dict[str, list[list[float]]]]] = []
    with SqliteStore(path=str(path)) as store:
        mocker.patch("dimos.utils.testing.replay._get_store", return_value=store)
        mocker.patch("dimos.utils.testing.replay.time", SimpleNamespace(time=lambda: clock.clock))
        adapter = MemoryReplayAdapter[PointCloud2]("recording/cloud")
        with (
            adapter.stream(seek=1.0, duration=0.125, loop=True)
            .pipe(ops.take(3))
            .subscribe(lambda cloud: seen.append((clock.clock, fields_of(cloud))), scheduler=clock)
        ):
            clock.advance_to(1.0)
    with SqliteStore(path=str(path)) as store:
        reopened = fields_of(list(store.stream("cloud").order_by("ts"))[1].data)
    assert reopened["intensities"] == [[11.25]]
    assert seen == [(0.0, reopened), (0.05, reopened), (0.1, reopened)]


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
