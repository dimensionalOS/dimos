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
from contextlib import ExitStack, closing, contextmanager
from pathlib import Path
import sqlite3
from threading import Event, current_thread
from typing import Any
from weakref import ref

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex import interval
from reactivex.disposable import Disposable
from reactivex.testing import TestScheduler

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.transport_factory import rpc_backend
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.replay_module import ReplayModule, replay_module
from dimos.memory.store import mcap as mcap_store
from dimos.memory.store.mcap import InvalidMcapError
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

pytestmark = [
    pytest.mark.filterwarnings("error::pytest.PytestUnhandledThreadExceptionWarning"),
    pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning"),
]


@pytest.fixture
def clock(mocker: MockerFixture) -> TestScheduler:
    mocker.patch.object(rpc_backend(), "start")
    mocker.patch.object(rpc_backend(), "serve_module_rpc")
    scheduler = TestScheduler()
    mocker.patch(
        "dimos.memory.replay_module.interval",
        side_effect=lambda period: interval(period, scheduler=scheduler),
    )
    return scheduler


def _info(ts: float, offset: int, frame_id: str = "depth") -> CameraInfo:
    camera = CameraInfo(ts=ts, frame_id=frame_id)
    camera.roi_x_offset = offset
    return camera


def _depth_frame(ts: float, frame_id: str = "depth", pixel: int = 1) -> Image:
    return Image(np.full((1, 1), pixel, dtype=np.uint16), ImageFormat.DEPTH16, frame_id, ts)


def _record_depth(
    store: SqliteStore,
    *timestamps: float,
    name: str = "depth",
    frame_id: str = "depth",
    pixel: int = 1,
    eager: bool = False,
) -> None:
    frames = store.stream(name, Image, codec=LcmCodec(Image), eager_blobs=eager)
    for ts in timestamps:
        frames.append(_depth_frame(ts, frame_id=frame_id, pixel=pixel), ts=ts)


def _write_recording(
    path: Path,
    rows: list[tuple[Any, ...]],
    *,
    kind: str = "sqlite",
    eager: bool = False,
    use_chunking: bool = False,
    chunk_size: int = 1,
    publish_time: bool = True,
    raw_crc: bool = False,
) -> None:
    if kind == "mcap":
        writer_module = pytest.importorskip("mcap.writer")
        writer_kwargs: dict[str, Any] = {"use_chunking": use_chunking}
        if use_chunking:
            writer_kwargs["chunk_size"] = chunk_size
        if raw_crc:
            writer_kwargs.update(
                compression=writer_module.CompressionType.NONE,
                enable_crcs=True,
                enable_data_crcs=False,
            )
        metadata = {"dimos.observation_time": "publish_time"} if publish_time else {}
        with path.open("wb") as output:
            writer = writer_module.Writer(output, **writer_kwargs)
            writer.start(profile="dimos")
            channels: dict[str, int] = {}
            for index, (name, ts, *args) in enumerate(rows):
                if name.startswith("pose"):
                    msg: Any = PoseStamped(ts=ts)
                    wire_type = "geometry_msgs.PoseStamped"
                elif name.startswith("depth"):
                    msg = _depth_frame(ts, frame_id=args[0], pixel=args[1])
                    wire_type = "sensor_msgs.Image"
                else:
                    msg = _info(ts, args[1], frame_id=args[0])
                    wire_type = "sensor_msgs.CameraInfo"
                if name not in channels:
                    channels[name] = writer.register_channel(
                        f"dimos/{name}/{wire_type}",
                        "lcm",
                        0,
                        metadata,
                    )
                chosen, other = round(ts * 10**9), (10 + index) * 10**9
                log_ts, pub_ts = (other, chosen) if publish_time else (chosen, other)
                writer.add_message(channels[name], log_ts, msg.lcm_encode(), pub_ts)
            writer.finish()
        return

    with SqliteStore(path=str(path), page_size=1) as store:
        for name, ts, *args in rows:
            if name.startswith("pose"):
                msg = PoseStamped(ts=ts)
            elif name.startswith("depth"):
                msg = _depth_frame(ts, frame_id=args[0], pixel=args[1])
            else:
                msg = _info(ts, args[1], frame_id=args[0])
            store.stream(name, type(msg), codec=LcmCodec(type(msg)), eager_blobs=eager).append(
                msg, ts=ts
            )


@contextmanager
def _observe(module: ReplayModule) -> Iterator[list[float | tuple[float, int]]]:
    received: list[float | tuple[float, int]] = []

    def edit(info: CameraInfo) -> None:
        received.append((info.ts, info.roi_x_offset))
        info.roi_x_offset = 99  # A local subscriber must not change a later delivery.

    with (
        Disposable(module.outputs["intrinsics"].subscribe(edit)),
        Disposable(module.outputs["depth"].subscribe(lambda frame: received.append(frame.ts))),
    ):
        yield received


def test_static_calibration_is_ready_before_depth(tmp_path: Path, clock: TestScheduler) -> None:
    path = str(tmp_path / "depth.db")
    with SqliteStore(path=path) as store:
        for _ in range(2):
            store.stream("intrinsics", CameraInfo).append(_info(1, 7), ts=1)
        _record_depth(store, 40)

    module = replay_module(path)(dataset=path)
    assert all(port.transport is None for port in module.outputs.values())
    with _observe(module) as received:
        with module:
            assert not received
            module.on_system_modules_ready([])
            module.on_system_modules_ready([])
            assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
            assert received == [(1, 7), 40]
            clock.advance_by(2)
        clock.advance_by(1)
        assert received == [(1, 7), 40, (1, 7), (1, 7)]


@pytest.mark.parametrize("eager", [False, True])
@pytest.mark.parametrize("split", [False, True])
def test_seek_restores_last_write_before_each_pass(
    tmp_path: Path, clock: TestScheduler, eager: bool, split: bool
) -> None:
    path = str(tmp_path / "seek.db")
    with SqliteStore(path=path) as store:
        store.stream("pose", PoseStamped, eager_blobs=eager).append(PoseStamped(ts=1.0), ts=1.0)
        info = store.stream("intrinsics", CameraInfo, eager_blobs=eager)
        for ts, offset in ((1.0, 1), (2.0, 2), (2.0, 3), (1.5, 4)):
            info.append(_info(ts, offset), ts=ts)
        update = store.stream("update", CameraInfo, eager_blobs=eager) if split else info
        update.append(_info(3.125, 5), ts=3.125)
        excluded = info.append(_info(3.25, 6), ts=3.25)
        _record_depth(store, 3.0, 3.125, 3.25, eager=eager)
    with closing(sqlite3.connect(path)) as conn, conn:
        # Excluded pre-window non-camera and post-window calibration blobs must not be decoded.
        conn.execute("UPDATE pose_blob SET data = ? WHERE id = 1", (b"bad",))
        conn.execute("UPDATE intrinsics_blob SET data = ? WHERE id = ?", (b"bad", excluded.id))

    module = replay_module(path)(dataset=path, seek=2.0, duration=0.25, loop=True, buffer_size=1)
    done = Event()

    def on_frame(_: Image) -> None:
        if received.count(3.125) == 3:
            module.stop()
            done.set()

    with _observe(module) as received, ExitStack() as stack:
        if split:
            stack.callback(
                module.outputs["update"].subscribe(
                    lambda m: received.append((m.ts, m.roi_x_offset))
                )
            )
        stack.callback(module.outputs["depth"].subscribe(on_frame))
        stack.enter_context(module)
        module.on_system_modules_ready([])
        assert done.wait(HUNG_TEST_TIMEOUT)
        clock.advance_by(2)
    assert received == [(2.0, 3), 3.0, (3.125, 5), 3.125] * 3


@pytest.mark.parametrize("case", ["prior", "in_window", "shared_prior"])
def test_missing_last_calibration_blocks_depth(
    tmp_path: Path, clock: TestScheduler, case: str
) -> None:
    path = str(tmp_path / "missing.db")
    with SqliteStore(path=path) as store:
        info = store.stream("intrinsics", CameraInfo, eager_blobs=True)
        info.append(_info(1.0, 1, frame_id="left"), ts=1.0)
        ts = 2.0 if case == "in_window" else 1.5
        info.append(_info(ts, 2, frame_id="left"), ts=ts)
        missing = info.append(_info(ts, 3, frame_id="left"), ts=ts)
        if case == "shared_prior":
            # A newer valid model for another camera cannot hide a missing left prior.
            info.append(_info(1.75, 4, frame_id="right"), ts=1.75)
        _record_depth(store, 2.0, frame_id="left")
        for _ in range(2):
            store.stream("other", CameraInfo).append(_info(2.0, 4, frame_id="other"), ts=2.0)
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("DELETE FROM intrinsics_blob WHERE id = ?", (missing.id,))

    module = replay_module(path)(dataset=path, seek=1.0)
    received: list[Image | CameraInfo] = []
    with (
        Disposable(module.outputs["depth"].subscribe(received.append)),
        Disposable(module.outputs["other"].subscribe(received.append)),
        module,
    ):
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert isinstance(module._error, KeyError)
        clock.advance_by(2)
        assert not received


@pytest.mark.parametrize("fault", ["prior", "update", "both"])
def test_calibration_only_tie_checks_prior_before_later_error(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, fault: str
) -> None:
    path = tmp_path / "prior.db"
    rows = [("cal", 1.0, "right", 1), ("cal", 2.0, "left", 2), ("cal", 2.0, "left", 3)]
    if fault != "prior":
        rows.append(("update", 3.0, "left", 4))
    _write_recording(path, rows)
    with closing(sqlite3.connect(path)) as conn, conn:
        if fault != "update":
            conn.execute("UPDATE cal SET tags = '!' WHERE id = 1")
        if fault != "prior":
            conn.execute("UPDATE update_blob SET data = ?", (b"bad",))
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path), seek=1.0)
    _patch_virtual_wait(mocker, module, clock)
    received: list[CameraInfo] = []
    with ExitStack() as stack:
        for port in module.outputs.values():
            stack.callback(port.subscribe(received.append))
        stack.enter_context(module)
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    if fault == "update":
        assert isinstance(module._error, ValueError)
        assert clock.clock == 1
        assert [msg.roi_x_offset for msg in received] == [1, 2, 3]
    else:
        assert isinstance(module._error, sqlite3.OperationalError)
        assert clock.clock == 0
        assert not received


def test_roi_changes_at_one_timestamp_precede_depth(tmp_path: Path, clock: TestScheduler) -> None:
    path = str(tmp_path / "ties.db")
    with SqliteStore(path=path) as store:
        for offset in (10, 20):
            store.stream("intrinsics", CameraInfo).append(_info(2.0, offset), ts=2.0)
        _record_depth(store, 1.0, 2.0)
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("CREATE INDEX newest ON intrinsics (ts, id DESC)")

    module = replay_module(path)(dataset=path, speed=100)
    with _observe(module) as received, module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        clock.advance_by(2)
    assert received == [1.0, (2.0, 10), (2.0, 20), 2.0]


@pytest.mark.parametrize("constant", [False, True])
def test_repeated_depth_never_uses_a_later_model(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, constant: bool
) -> None:
    path = str(tmp_path / "later.db")
    with SqliteStore(path=path) as store:
        updates = [(3.0, 3), (3.0, 3)] if constant else [(2.0, 1), (2.0, 2), (3.0, 3)]
        for ts, offset in updates:
            store.stream("intrinsics", CameraInfo).append(_info(ts, offset), ts=ts)
        _record_depth(store, 2.0, 2.0)
        store.stream("odom", PoseStamped).append(PoseStamped(ts=4.0), ts=4.0)

    module = replay_module(path)(dataset=path, speed=100)

    decodes = mocker.spy(Image, "lcm_decode")

    def advance_once(_: Image) -> None:
        if clock.clock < 1:
            clock.advance_to(1)

    with (
        _observe(module) as received,
        Disposable(module.outputs["depth"].subscribe(advance_once)),
        module,
    ):
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        clock.advance_by(2)
    assert decodes.call_count == 2
    assert received == ([] if constant else [(2.0, 1), (2.0, 2)]) + [2.0, 2.0, (3.0, 3)]


@pytest.mark.parametrize("fail", [False, True])
def test_completion_waits_for_held_depth_and_failure_stops_ticks(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, fail: bool
) -> None:
    path = str(tmp_path / "tick.db")
    with SqliteStore(path=path) as store:
        _record_depth(store, 2.0, 2.0)
        for ts in (3.0, 4.0):
            store.stream("odom", PoseStamped).append(PoseStamped(ts=ts), ts=ts)
    if fail:
        with closing(sqlite3.connect(path)) as conn, conn:
            conn.execute("UPDATE odom_blob SET data = ? WHERE id = 2", (b"bad",))

    module = replay_module(path)(dataset=path, exit_on_end=True, speed=100, buffer_size=1)
    shutdown = Event()
    mocker.patch.object(module, "_request_shutdown", shutdown.set)
    at_marker = Event()
    release = Event()
    seen: list[tuple[bool, bool]] = []

    def marker(_: PoseStamped) -> None:
        at_marker.set()
        release.wait(HUNG_TEST_TIMEOUT)

    def first(_: Image) -> None:
        if at_marker.is_set():
            release.set()
            assert module._publisher is not None
            module._publisher.join(HUNG_TEST_TIMEOUT)

    def second(_: Image) -> None:
        seen.append((module.replay_done.is_set(), shutdown.is_set()))

    module.outputs["odom"].subscribe(marker)
    module.outputs["depth"].subscribe(first)
    module.outputs["depth"].subscribe(second)
    with module:
        module.on_system_modules_ready([])
        assert at_marker.wait(HUNG_TEST_TIMEOUT)
        clock.advance_by(1)
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        if not fail:
            assert shutdown.wait(HUNG_TEST_TIMEOUT)
        clock.advance_by(2)
    assert seen == [(False, False)]
    assert (module._error is not None) == fail
    assert shutdown.is_set() != fail
    assert not module._repeat_ready


def test_stop_during_skipped_prefix_and_excluded_streams(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture
) -> None:
    path = tmp_path / "mixed_wrap.db"
    _write_recording(
        path,
        [
            ("excluded_info", 1.0, "other", 1),
            ("calibration", 1.0, "right", 5),
            ("depth", 1.5, "left", 74),
            ("depth", 1.75, "right", 75),
            ("calibration", 2.0, "left", 9),
            ("depth", 3.0, "left", 77),
        ],
    )
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("UPDATE excluded_info_blob SET data = ?", (b"bad",))

    module = replay_module(str(path), topics="calibration,depth")(
        dataset=str(path), topics="calibration,depth", loop=True, speed=100, buffer_size=1
    )
    decode = Image.lcm_decode
    entered = Event()
    second_right = Event()
    seen: list[tuple[float, str]] = []
    decodes = 0

    def pause_on_third_prefix(raw: bytes) -> Image:
        nonlocal decodes
        frame = decode(raw)
        decodes += 1
        if decodes == 7:
            entered.set()
            assert module._stopped.wait(HUNG_TEST_TIMEOUT)
        return frame

    def on_depth(frame: Image) -> None:
        seen.append((frame.ts, frame.frame_id))
        if seen.count((1.75, "right")) == 2:
            second_right.set()

    mocker.patch.object(Image, "lcm_decode", side_effect=pause_on_third_prefix)
    with Disposable(module.outputs["depth"].subscribe(on_depth)), module:
        module.on_system_modules_ready([])
        assert second_right.wait(HUNG_TEST_TIMEOUT)
        assert entered.wait(HUNG_TEST_TIMEOUT)
    assert seen[:4] == [(1.5, "left"), (1.75, "right"), (3.0, "left"), (1.75, "right")]
    assert seen.count((1.5, "left")) == 1


def test_repeat_lookahead_releases_models_before_readiness(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture
) -> None:
    path = tmp_path / "held.db"
    _write_recording(
        path,
        [
            *(("calibration", float(i), "left", i) for i in range(256)),
            ("depth", 256.0, "left", 7),
            ("depth", 256.0, "left", 7),
        ],
    )
    models: list[ref[CameraInfo]] = []
    init = CameraInfo.__init__

    def track(msg: CameraInfo, *args: Any, **kwargs: Any) -> None:
        init(msg, *args, **kwargs)
        models.append(ref(msg))

    mocker.patch.object(CameraInfo, "__init__", track)
    with replay_module(str(path))(dataset=str(path), buffer_size=1):
        # No publisher yet. The queue cannot drain to hide an unbounded scan.
        assert len(models) >= 256
        assert sum(model() is not None for model in models) <= 4


def _patch_virtual_wait(mocker: MockerFixture, module: ReplayModule, clock: TestScheduler) -> None:
    real_wait = module._stopped.wait

    def virtual_wait(timeout: float | None = None) -> bool:
        if timeout is not None and current_thread() is module._publisher:
            if not module._stopped.is_set():
                clock.advance_by(timeout)
            return module._stopped.is_set()
        return real_wait(timeout)

    mocker.patch.object(module._stopped, "wait", side_effect=virtual_wait)


@pytest.mark.parametrize("initial_count", [1, 2])
def test_camera_repeat_yields_to_new_port_until_wrap(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, initial_count: int
) -> None:
    path = tmp_path / "handoff.db"
    _write_recording(
        path,
        [("intrinsics", 1.0, "left", 1)] * initial_count
        + [
            ("other", 1.0, "right", 9),
            ("other", 1.0, "right", 9),
            ("depth", 1.0, "left", 10),
            ("depth", 1.25, "left", 12),
            ("update", 2.25, "left", 2),
            ("depth_repeat", 3.0, "left", 30),
            ("depth_repeat", 3.0, "left", 30),
            ("depth", 3.5, "left", 35),
        ],
    )
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path), loop=True, loop_gap=0.1, buffer_size=1)
    _patch_virtual_wait(mocker, module, clock)
    done = Event()
    right: list[float] = []

    def on_frame(_: Image) -> None:
        if received.count(3.5) == 2:
            module.stop()
            done.set()

    with (
        _observe(module) as received,
        Disposable(
            module.outputs["update"].subscribe(lambda m: received.append((m.ts, m.roi_x_offset)))
        ),
        Disposable(module.outputs["other"].subscribe(lambda _: right.append(clock.clock))),
        Disposable(module.outputs["depth_repeat"].subscribe(lambda m: received.append(m.ts))),
        Disposable(module.outputs["depth"].subscribe(on_frame)),
        module,
    ):
        module.on_system_modules_ready([])
        assert done.wait(HUNG_TEST_TIMEOUT)
    ticks = [(1, 1)] if initial_count == 2 else []
    assert received == [(1, 1), 1.0, 1.25, *ticks, (2.25, 2), 3.0, 3.0, 3.5] * 2
    assert right == [0, 1, 2, 3, 4, 5]


@pytest.mark.parametrize("corrupt", [False, True])
def test_final_calibration_tie_extends_playback(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, corrupt: bool
) -> None:
    path = tmp_path / "tail.db"
    _write_recording(
        path, [("pose", 1.0), ("pose", 2.0), ("cal", 3.0, "left", 5), ("cal", 3.0, "left", 6)]
    )
    if corrupt:
        with closing(sqlite3.connect(path)) as conn, conn:
            conn.execute("UPDATE cal_blob SET data = ? WHERE id = 2", (b"bad",))
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path))
    _patch_virtual_wait(mocker, module, clock)
    received: list[tuple[float, int]] = []
    with (
        Disposable(
            module.outputs["cal"].subscribe(
                lambda m: received.append((clock.clock, m.roi_x_offset))
            )
        ),
        module,
    ):
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert clock.clock == 2
    assert received == ([] if corrupt else [(2, 5), (2, 6)])
    assert isinstance(module._error, ValueError) if corrupt else module._error is None


def _track_reader_decodes(mocker: MockerFixture) -> tuple[list[int], list[Exception]]:
    orig_decode = CameraInfo.lcm_decode
    decoded_rois: list[int] = []
    errors: list[Exception] = []

    def track(raw_bytes: bytes) -> CameraInfo:
        try:
            msg = orig_decode(raw_bytes)
        except Exception as error:
            if current_thread().name == "replay-reader":
                errors.append(error)
            raise
        if current_thread().name == "replay-reader":
            decoded_rois.append(msg.roi_x_offset)
        return msg

    mocker.patch.object(CameraInfo, "lcm_decode", side_effect=track)
    return decoded_rois, errors


@pytest.mark.parametrize("eager", [False, True])
@pytest.mark.parametrize("repeat", [False, True])
def test_failed_calibration_tick_keeps_earlier_images(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, eager: bool, repeat: bool
) -> None:
    path = tmp_path / "damaged.db"
    rows = [
        ("calibration", 1.0, "left", 1),
        ("pose", 2.0),
        ("depth", 2.5, "left", 20),
        ("depth", 2.5, "left", 21),
        ("calibration", 4.0, "left", 5),
        ("other", 4.0, "right", 6),
        ("pose", 4.25),
    ]
    if not repeat:
        rows.append(("calibration", 3.0, "left", 4))
    _write_recording(path, rows, eager=eager)
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("UPDATE other_blob SET data = ?", (b"bad",))
        conn.execute("UPDATE pose_blob SET data = ? WHERE id = 2", (b"bad",))

    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path), seek=1.0, duration=2.5)
    _patch_virtual_wait(mocker, module, clock)
    _, errors = _track_reader_decodes(mocker)
    log = mocker.patch("dimos.memory.replay_module.logger")
    delivered: list[int] = []

    def record(msg: Any) -> None:
        if isinstance(msg, CameraInfo):
            delivered.append(msg.roi_x_offset)
        elif isinstance(msg, Image):
            delivered.append(int(msg.data[0, 0]))
        else:
            delivered.append(30)

    with ExitStack() as stack:
        for port in module.outputs.values():
            stack.enter_context(Disposable(port.subscribe(record)))
        stack.enter_context(module)
        assert module._error is None
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert clock.clock == 2.0
        clock.advance_by(2)
    assert delivered == ([1, 30, 20] if repeat else [1, 30, 20, 21, 4])
    assert len(errors) == 1 and module._error is errors[0]
    assert log.error.call_count == 1
    assert log.error.call_args.kwargs["stream"] == "other"


@pytest.mark.parametrize("kind", ["sqlite", "mcap"])
def test_one_seek_restores_each_frame_except_the_boundary_update(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture, kind: str
) -> None:
    path = tmp_path / ("shared.db" if kind == "sqlite" else "shared.mcap")
    _write_recording(
        path,
        [
            ("intrinsics", 1.0, "right", 1),
            ("intrinsics", 1.0, "left", 2),
            ("intrinsics", 1.0, "left", 3),
            ("intrinsics", 2.0, "right", 4),
            ("depth", 2.0, "left", 10),
            ("intrinsics", 2.25, "right", 5),
        ],
        kind=kind,
        eager=True,
    )
    decoded, errors = _track_reader_decodes(mocker)
    module = replay_module(str(path))(dataset=str(path), seek=1.0, duration=0.25)
    with _observe(module) as received, module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert received == [(1.0, 3), (2.0, 4), 2.0]
    assert decoded == [1, 2, 3, 4] and not errors


@pytest.mark.parametrize("fault", [3, 5])
def test_publish_clock_scans_once_then_reads_only_due_chunks(
    tmp_path: Path, mocker: MockerFixture, clock: TestScheduler, fault: int
) -> None:
    path = tmp_path / "publish.mcap"
    _write_recording(
        path,
        [("calibration", float(i), "left", i) for i in range(1, 6)],
        kind="mcap",
        use_chunking=True,
    )
    visits: list[int] = []
    original = mcap_store._record_at
    error = OSError("interrupted payload read")

    def interrupt(source: Any, offset: int) -> Any:
        record = original(source, offset)
        assert hasattr(record, "message_start_time")
        # The writer starts the log clock at 10 s and the publish clock at 1 s.
        number = record.message_start_time // 10**9 - 9
        visits.append(number)
        if number == fault and visits.count(number) == 2:
            raise error
        return record

    mocker.patch.object(mcap_store, "_record_at", interrupt)
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path), seek=0, duration=4, buffer_size=1)
    _patch_virtual_wait(mocker, module, clock)
    received: list[int] = []
    with (
        Disposable(
            module.outputs["calibration"].subscribe(lambda m: received.append(m.roi_x_offset))
        ),
        module,
    ):
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert visits == [1, 2, 3, 4, 5] + ([1, 2, 3] if fault == 3 else [1, 2, 3, 4])
    assert received == ([1, 2] if fault == 3 else [1, 2, 3, 4])
    assert module._error is (error if fault == 3 else None)
    assert clock.clock == (2 if fault == 3 else 3)


@pytest.mark.parametrize("exclude", [False, True])
def test_crc_on_sparse_pose_does_not_preempt_other_streams(
    tmp_path: Path, mocker: MockerFixture, clock: TestScheduler, exclude: bool
) -> None:
    path = tmp_path / "sparse.mcap"
    _write_recording(
        path,
        [
            ("pose", 1.0),
            ("intrinsics", 1.25, "left", 2),
            ("depth", 1.5, "left", 7),
            ("intrinsics", 2.0, "left", 3),
            ("pose", 3.0),
        ],
        kind="mcap",
        use_chunking=True,
        raw_crc=True,
        publish_time=False,
    )
    raw = path.read_bytes()
    tail = PoseStamped(ts=3.0).lcm_encode()
    assert raw.count(tail) == 1
    path.write_bytes(raw.replace(tail, tail[:-1] + bytes([tail[-1] ^ 1])))
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path), duration=2 if exclude else None)
    _patch_virtual_wait(mocker, module, clock)
    with _observe(module) as received, module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert received == [(1.25, 2), 1.5, (2.0, 3)]
    if exclude:
        assert module._error is None
    else:
        assert isinstance(module._error, InvalidMcapError)
        assert clock.clock == 2


def test_repeated_depth_arms_after_its_camera_and_stops_at_failure(
    tmp_path: Path, clock: TestScheduler, mocker: MockerFixture
) -> None:
    path = tmp_path / "ticks.db"
    _write_recording(
        path,
        [
            ("pose", 1.0),
            ("calibration", 2.25, "left", 1),
            ("calibration", 3.5, "right", 2),
            ("depth", 4.0, "left", 7),
            ("depth", 4.0, "left", 7),
            ("pose", 5.0),
        ],
        eager=True,
    )
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("DELETE FROM pose_blob WHERE id = 2")
    mocker.patch("dimos.memory.replay_module.time.monotonic", lambda: float(clock.clock))
    module = replay_module(str(path))(dataset=str(path))
    _patch_virtual_wait(mocker, module, clock)
    seen: list[float] = []
    with Disposable(module.outputs["depth"].subscribe(lambda _: seen.append(clock.clock))), module:
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert clock.clock == 4
        clock.advance_by(2)
    assert seen == [2, 3]
    assert isinstance(module._error, KeyError)
