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

from collections.abc import Callable
from contextlib import closing
from pathlib import Path
import sqlite3
import threading

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex import interval
from reactivex.testing import TestScheduler

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.transport_factory import rpc_backend
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.replay_module import replay_module
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


@pytest.fixture(autouse=True)
def _local_rpc(mocker: MockerFixture) -> None:
    mocker.patch.object(rpc_backend(), "start")
    mocker.patch.object(rpc_backend(), "serve_module_rpc")


@pytest.fixture
def clock(mocker: MockerFixture) -> TestScheduler:
    scheduler = TestScheduler()
    mocker.patch(
        "dimos.memory.replay_module.interval",
        side_effect=lambda period: interval(period, scheduler=scheduler),
    )
    return scheduler


def _record_depth(store: SqliteStore, *timestamps: float) -> None:
    frames = store.stream("depth", Image, codec=LcmCodec(Image))
    for ts in timestamps:
        frame = Image(np.ones((1, 1), dtype=np.uint16), ImageFormat.DEPTH16, "depth", ts)
        frames.append(frame, ts=ts)


def _info(ts: float, focal_length: float) -> CameraInfo:
    return CameraInfo.from_intrinsics(focal_length, focal_length, 0, 0, 1, 1, "depth").with_ts(ts)


@pytest.mark.parametrize(("copies", "seek"), [(2, 0.0), (1, 0.0), (2, 39.0), (1, 39.0)])
def test_calibration_precedes_short_replay_and_repeats_until_stop(
    tmp_path: Path, clock: TestScheduler, copies: int, seek: float
) -> None:
    path = str(tmp_path / "depth.db")
    with SqliteStore(path=path) as store:
        info = store.stream("intrinsics", CameraInfo)
        for _ in range(copies):
            info.append(_info(1.0, 10), ts=1.0)
        _record_depth(store, 40.0, 40.125)

    received: list[CameraInfo | Image] = []
    module = replay_module(path)(dataset=path, seek=seek, speed=1000.0)
    for port in module.outputs.values():
        port.subscribe(received.append)
    with module:
        assert received == []
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert [msg.ts for msg in received] == [1.0, 40.0, 40.125]
        assert isinstance(received[1], Image) and received[1].format == ImageFormat.DEPTH16
        clock.advance_by(2)
        assert [msg.ts for msg in received] == [1.0, 40.0, 40.125, 1.0, 1.0]
    clock.advance_by(1)
    assert len(received) == 5


def test_seek_restores_current_calibration_on_each_pass(
    tmp_path: Path, clock: TestScheduler
) -> None:
    path = str(tmp_path / "depth.db")
    with SqliteStore(path=path) as store:
        info = store.stream("intrinsics", CameraInfo)
        for ts, fx in ((1.0, 10), (2.0, 20), (3.125, 30), (3.25, 40)):
            info.append(_info(ts, fx), ts=ts)
        _record_depth(store, 2.5, 3.0, 3.125, 3.25)

    module = replay_module(path)(dataset=path, seek=2.0, duration=0.25, loop=True, buffer_size=1)
    received: list[float] = []
    complete = threading.Event()

    def on_frame(frame: Image) -> None:
        received.append(frame.ts)
        if received.count(3.125) == 2:
            module.stop()
            complete.set()

    module.outputs["depth"].subscribe(on_frame)
    module.outputs["intrinsics"].subscribe(lambda msg: received.append(msg.K[0]))
    with module:
        module.on_system_modules_ready([])
        assert complete.wait(HUNG_TEST_TIMEOUT)
    clock.advance_by(2)
    assert received == [20, 3.0, 30, 3.125] * 2


@pytest.mark.parametrize("eager_blobs", [False, True])
@pytest.mark.parametrize("missing", [False, True])
def test_corrupt_prior_calibration_fails_before_playback(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, eager_blobs: bool, missing: bool
) -> None:
    path = str(tmp_path / "corrupt.db")
    with SqliteStore(path=path) as store:
        info = store.stream("intrinsics", CameraInfo, eager_blobs=eager_blobs)
        info.append(_info(1, 10), ts=1)
        if missing:
            info.append(_info(1.5, 15), ts=1.5)
        selected = info.append(_info(1.5, 20), ts=1.5)
        _record_depth(store, 2)
    with closing(sqlite3.connect(path)) as conn, conn:
        if missing:
            conn.execute("DELETE FROM intrinsics_blob WHERE id = ?", (selected.id,))
        else:
            conn.execute("UPDATE intrinsics_blob SET data = ? WHERE id = ?", (b"bad", selected.id))

    module = replay_module(path)(dataset=path, seek=1)
    close = mocker.spy(SqliteStore, "stop")
    received: list[CameraInfo | Image] = []
    for port in module.outputs.values():
        port.subscribe(received.append)
    try:
        module.start()
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert isinstance(module._error, KeyError if missing else ValueError)
        assert module._store is None
        close.assert_called_once()
        clock.advance_by(2)
        assert received == []
    finally:
        module.stop()


def test_private_stream_does_not_replace_replay_state(tmp_path: Path) -> None:
    path = str(tmp_path / "ports.db")
    with SqliteStore(path=path) as store:
        store.stream("_initial", PoseStamped).append(PoseStamped(ts=1), ts=1)
        _record_depth(store, 1)

    received: list[float] = []
    module = replay_module("")(dataset=path)
    try:
        module.outputs["depth"].subscribe(lambda frame: received.append(frame.ts))
        module.start()
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    finally:
        module.stop()
    assert received == [1]
    assert list(replay_module(path).stream_types) == ["depth"]


@pytest.mark.parametrize("repeat", [False, True], ids=["publisher", "timer"])
def test_listener_stop_drains_admitted_rpc_while_independent_stop_waits(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, repeat: bool
) -> None:
    path = str(tmp_path / "shutdown.db")
    with SqliteStore(path=path) as store:
        store.stream("intrinsics", CameraInfo).append(_info(1, 10), ts=1)
    module = replay_module(path)(dataset=path, rpc_timeouts={"stop": 1.0})
    pool = module.rpc._get_call_thread_pool()
    shutdown = pool.shutdown
    draining, release = threading.Event(), threading.Event()
    tick = threading.Thread(target=clock.advance_by, args=(1,))
    events: list[str] = []

    def drain(wait: bool = True) -> None:
        draining.set()
        shutdown(wait=wait)

    def admitted_stop() -> None:
        assert release.wait(HUNG_TEST_TIMEOUT)
        module.stop()
        events.append("handler")

    def first(_: CameraInfo) -> None:
        module.stop()
        events.append("self")

    mocker.patch.object(pool, "shutdown", drain)
    with module:
        if repeat:
            module.on_system_modules_ready([])
            assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        module.outputs["intrinsics"].subscribe(first)
        module.outputs["intrinsics"].subscribe(lambda _: events.append("delivered"))
        pending = pool.submit(admitted_stop)
        try:
            if repeat:
                tick.start()
            else:
                module.on_system_modules_ready([])
            assert draining.wait(HUNG_TEST_TIMEOUT)

            # Release the admitted handler when the outside stop waits for delivery.
            owner, method = (module._repeat_done, "wait") if repeat else (module._publisher, "join")
            wait: Callable[[float | None], bool | None] = getattr(owner, method)

            def waiting(timeout: float | None = None) -> bool | None:
                release.set()
                return wait(timeout)

            mocker.patch.object(owner, method, waiting)
            module.stop()
            events.append("outside")
        finally:
            release.set()
            pending.result(timeout=HUNG_TEST_TIMEOUT)
            if tick.ident is not None:
                tick.join(HUNG_TEST_TIMEOUT)
                assert not tick.is_alive()
        assert module._store is None
    assert events == ["handler", "self", "delivered", "outside"]


def test_stop_drains_first_calibration_read(tmp_path: Path, mocker: MockerFixture) -> None:
    path = str(tmp_path / "startup.db")
    with SqliteStore(path=path) as store:
        store.stream("intrinsics", CameraInfo).append(_info(1, 10), ts=1)
    module = replay_module(path)(dataset=path)
    reading = threading.Event()
    get = SqliteBlobStore.get
    fetched: list[bytes] = []

    def read(store: SqliteBlobStore, name: str, key: int) -> bytes:
        reading.set()
        assert module._stopped.wait(HUNG_TEST_TIMEOUT)
        data = get(store, name, key)
        fetched.append(data)
        return data

    mocker.patch.object(SqliteBlobStore, "get", read)
    start = module.rpc._get_call_thread_pool().submit(module.start)
    try:
        assert reading.wait(HUNG_TEST_TIMEOUT)
    finally:
        module.stop()
    start.result(timeout=HUNG_TEST_TIMEOUT)
    assert len(fetched) == 1
    assert module._reader is None
    assert module._store is None
    assert module._error is None


def test_whole_record_ties_preserve_distinct_calibrations_and_frames(
    tmp_path: Path, clock: TestScheduler
) -> None:
    path = str(tmp_path / "ties.db")
    with SqliteStore(path=path) as store:
        for fx in (1, 2):
            store.stream("intrinsics", CameraInfo).append(_info(1.0, fx), ts=1.0)
        for name in ("a", "b"):
            store.stream("odom", PoseStamped).append(PoseStamped(ts=1.0, frame_id=name), ts=1.0)
            store.stream("camera_info", PoseStamped).append(PoseStamped(ts=1.0), ts=1.0)

    received: list[float | str] = []
    module = replay_module(path)(dataset=path)
    module.outputs["intrinsics"].subscribe(lambda msg: received.append(msg.K[0]))
    module.outputs["camera_info"].subscribe(lambda _: received.append("pose"))
    module.outputs["odom"].subscribe(lambda msg: received.append(msg.frame_id))
    expected = [1, 2, "pose", "pose", "a", "b"]
    with module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert received == expected
        clock.advance_by(2)
    assert received == expected


@pytest.mark.parametrize("with_depth", [False, True])
def test_static_cameras_follow_recording_order(
    tmp_path: Path, clock: TestScheduler, with_depth: bool
) -> None:
    path = str(tmp_path / "cameras.db")
    with SqliteStore(path=path) as store:
        for name, ts in (("a_late", 2), ("z_early", 1)):
            store.stream(name, CameraInfo).append(_info(ts, 10), ts=ts)
        if with_depth:
            _record_depth(store, 3)

    received: list[float] = []
    module = replay_module(path)(dataset=path, speed=100)
    for port in module.outputs.values():
        port.subscribe(lambda msg: received.append(msg.ts))
    with module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert received == ([1, 2, 3] if with_depth else [1, 2])


def test_late_calibration_repeats_only_after_its_timestamp(
    tmp_path: Path, clock: TestScheduler
) -> None:
    path = str(tmp_path / "late.db")
    with SqliteStore(path=path) as store:
        _record_depth(store, 1.0, 1.125)
        for _ in range(2):
            store.stream("intrinsics", CameraInfo).append(_info(1.125, 10), ts=1.125)

    received: list[str] = []
    module = replay_module(path)(dataset=path)

    def on_frame(frame: Image) -> None:
        received.append("depth")
        if frame.ts == 1.0:
            # Run two timer ticks while the later calibration is still in the future.
            clock.advance_by(2)

    module.outputs["depth"].subscribe(on_frame)
    module.outputs["intrinsics"].subscribe(lambda _: received.append("intrinsics"))
    with module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert received == ["depth", "intrinsics", "depth"]
        module.outputs["intrinsics"].subscribe(lambda _: module.stop())
        clock.advance_by(2)
    assert received == ["depth", "intrinsics", "depth", "intrinsics"]


@pytest.mark.parametrize("boundary", ["next-pass", "external", "publisher", "both-callbacks"])
def test_in_flight_repeat_finishes_before_boundary(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, boundary: str
) -> None:
    path = str(tmp_path / "repeat.db")
    with SqliteStore(path=path) as store:
        _record_depth(store, 1, 2)
        store.stream("intrinsics", CameraInfo).append(_info(2, 10), ts=2)
    loop = boundary == "next-pass"
    module = replay_module(path)(dataset=path, loop=loop, speed=100, rpc_timeouts={"stop": 5})
    entered, release, done = (threading.Event() for _ in range(3))
    tick = threading.Thread(target=clock.advance_by, args=(1,))
    received: list[str] = []

    # Release the first listener when the boundary actually waits for it.
    # If the boundary races ahead instead, record that order and release it too.
    wait = module._repeat_done.wait

    def waiting(timeout: float | None = None) -> bool:
        release.set()
        return wait(timeout)

    mocker.patch.object(module._repeat_done, "wait", waiting)

    def hold_repeat(_: CameraInfo) -> None:
        if threading.current_thread() is tick:
            entered.set()
            if not release.wait(HUNG_TEST_TIMEOUT):
                received.append("timeout")
            if boundary == "both-callbacks":
                module.stop()  # The publisher is already waiting for this broadcast.

    def stop_replay() -> None:
        module.stop()
        received.append("stop")
        release.set()
        done.set()

    def on_frame(frame: Image) -> None:
        if frame.ts == 2:
            tick.start()
            if not entered.wait(HUNG_TEST_TIMEOUT):
                received.append("timeout")
            if boundary in ("publisher", "both-callbacks"):
                stop_replay()
        elif entered.is_set():
            received.append("next pass")
            release.set()
            module.stop()
            done.set()

    module.outputs["intrinsics"].subscribe(hold_repeat)
    module.outputs["intrinsics"].subscribe(
        lambda _: received.append("info" if module._store is not None else "closed")
    )
    module.outputs["depth"].subscribe(on_frame)
    with module:
        try:
            module.on_system_modules_ready([])
            if boundary == "external":
                assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
                stop_replay()
            assert done.wait(HUNG_TEST_TIMEOUT)
        finally:
            release.set()
            if tick.ident is not None:
                tick.join(HUNG_TEST_TIMEOUT)
        assert not tick.is_alive()
    clock.advance_by(2)
    assert received == ["info", "info", "next pass" if loop else "stop"]
