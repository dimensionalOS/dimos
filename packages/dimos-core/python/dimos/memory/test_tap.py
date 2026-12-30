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
from contextlib import ExitStack, closing, contextmanager
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.core.clock import Clock
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.core.stream import Transport
from dimos.memory import tap
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.tap import TransportRecorder
from dimos.memory.timestamps import observation_time
from dimos.memory.utils.time_window import RecordingWindow
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


class _Transport(Transport[Any]):
    def __init__(self) -> None:
        self.callbacks: list[Callable[[Any], None]] = []

    def subscribe(
        self, callback: Callable[[Any], None], selfstream: Any = None
    ) -> Callable[[], None]:
        self.callbacks.append(callback)
        return lambda: self.callbacks.remove(callback)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def broadcast(self, selfstream: Any, msg: Any) -> None:
        for cb in self.callbacks:
            cb(msg)


def test_taps_matching_dimos_streams(tmp_path: Path) -> None:
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    rec = TransportRecorder(store, topics="/odom, lidar")
    odom, goal, raw = _Transport(), _Transport(), _Transport()
    unsub = rec.tap("odom", PoseStamped, odom)
    assert rec.tap("goal", PoseStamped, goal) is None  # filtered out
    assert rec.tap("lidar", dict, raw) is None  # not a dimos message type
    odom.publish(PoseStamped(ts=1.0))
    odom.publish(PoseStamped(ts=2.0))
    goal.publish(PoseStamped(ts=3.0))
    assert unsub is not None
    unsub()
    odom.publish(PoseStamped(ts=4.0))
    rec.close()
    store.stop()

    store = SqliteStore(path=str(path), must_exist=True)
    store.start()
    assert store.list_streams() == ["odom"]
    assert [o.ts for o in store.stream("odom", PoseStamped)] == [1.0, 2.0]
    store.stop()


def test_zero_stamp_is_unset_only_on_host(mocker) -> None:
    host = Clock(False)
    mocker.patch.object(host, "time", return_value=12345.0)
    pose = PoseStamped.lcm_decode(PoseStamped(ts=0.0).lcm_encode())
    assert observation_time(pose, host) == 12345.0
    sim = Clock(True)
    sim.advance(SampleHeader(source_id=1, time_ns=15_000_000))
    assert observation_time(pose, sim) == 0.0
    state = WorldState(
        timestamp=Time(sec=1_800_000_000, nsec=250_000_000), header=SampleHeader(time_ns=20_000_000)
    )
    assert observation_time(state, host) == 1_800_000_000.25
    assert observation_time(state, sim) == 0.02


@pytest.mark.parametrize("ts", [10, 10.0])
def test_records_tf_with_numeric_timestamp(tmp_path: Path, ts: float) -> None:
    path = tmp_path / "memory.db"
    transform = Transform(ts=ts, frame_id="world", child_frame_id="base")
    transport = _Transport()
    with SqliteStore(path=str(path)) as store:
        with closing(TransportRecorder(store)) as recorder, ExitStack() as subscriptions:
            unsubscribe = recorder.tap("tf", TFMessage, transport)
            assert unsubscribe is not None
            subscriptions.callback(unsubscribe)
            transport.publish(TFMessage(transform))
        assert recorder.dropped == 0

    with SqliteStore(path=str(path), must_exist=True) as store:
        rows = store.stream("tf", TFMessage).to_list()
        assert len(rows) == 1
        decoded = rows[0].data.transforms
        assert decoded == [transform]
        assert decoded[0].ts == ts
        assert decoded[0].frame_id == "world"
        assert decoded[0].child_frame_id == "base"


def test_depth_is_recorded_losslessly_and_colour_as_jpeg(tmp_path: Path) -> None:
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    rec = TransportRecorder(store)
    mm = np.arange(48 * 64, dtype=np.uint16).reshape(48, 64) * 7
    metres = mm.astype(np.float32) / 1000
    frames = {
        "depth16": Image(data=mm, format=ImageFormat.DEPTH16, frame_id="depth_optical", ts=1.0),
        "depth": Image(data=metres, format=ImageFormat.DEPTH, frame_id="depth_optical", ts=1.0),
        "color": Image(data=np.zeros((48, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.0),
    }
    for name, frame in frames.items():
        transport = _Transport()
        rec.tap(name, Image, transport)
        transport.publish(frame)
    rec.close()
    store.stop()

    store = SqliteStore(path=str(path), must_exist=True)
    store.start()
    codecs = {name: store._registry.get(name)["codec_id"] for name in frames}  # type: ignore[index]
    assert codecs == {"depth16": "lz4+lcm", "depth": "lz4+lcm", "color": "jpeg"}
    for name in ("depth16", "depth"):
        decoded = store.stream(name, Image).first().data
        assert decoded.format == frames[name].format
        np.testing.assert_array_equal(decoded.data, frames[name].data)
    store.stop()


def test_full_queue_drops_and_counts(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    warnings: list[str] = []
    monkeypatch.setattr(tap.logger, "warning", lambda msg, *args: warnings.append(msg % args))
    store = SqliteStore(path=str(tmp_path / "memory.db"))
    store.start()
    rec = TransportRecorder(store, queue_size=1)
    rec._queue.put(None)  # stop the writer so nothing drains
    rec._writer.join()
    odom = _Transport()
    rec.tap("odom", PoseStamped, odom)
    odom.publish(PoseStamped(ts=1.0))
    odom.publish(PoseStamped(ts=2.0))
    odom.publish(PoseStamped(ts=3.0))
    assert rec.dropped == 2
    assert len(warnings) == 1
    store.stop()


def test_append_failure_does_not_kill_writer(tmp_path: Path) -> None:
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    rec = TransportRecorder(store)
    odom = _Transport()
    rec.tap("odom", PoseStamped, odom)
    odom.publish("not a PoseStamped")  # append raises TypeError inside the writer
    odom.publish(PoseStamped(ts=2.0))
    rec.close()  # returns: the writer is still draining
    store.stop()

    store = SqliteStore(path=str(path), must_exist=True)
    store.start()
    assert [o.ts for o in store.stream("odom", PoseStamped)] == [2.0]
    store.stop()


def test_recording_fails_loudly_when_no_stream_matches(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(tap, "RECORDINGS_DIR", tmp_path)
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(global_config, "record_topics", "color_image2")
    coordinator = mocker.Mock(
        spec=ModuleCoordinator,
        transports={("odom", PoseStamped): _Transport(), ("lidar", PoseStamped): _Transport()},
    )
    with pytest.raises(ValueError, match="matched none of: lidar, odom"):
        with tap.recording(coordinator):
            pass
    assert not any(tmp_path.rglob("memory.db"))


def test_recording_leaves_the_rust_engine_to_dimos_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    transports: dict[tuple[str, type], Transport[Any]] = {("odom", PoseStamped): _Transport()}
    coordinator = mocker.Mock(spec=ModuleCoordinator, transports=transports)
    monkeypatch.setattr(tap, "RECORDINGS_DIR", tmp_path)
    monkeypatch.setattr(global_config, "record", "mcap")

    with tap.recording(coordinator):
        pass

    coordinator.observe_transports.assert_not_called()
    assert not any(tmp_path.rglob("memory.*"))


@pytest.mark.parametrize("clock_topic", ["clock", "sim/ticks"])
@pytest.mark.parametrize("record_clock", [True, False])
def test_simulated_recording_replays_all_streams_in_one_window(
    tmp_path, mocker, monkeypatch, record_clock, clock_topic
):
    monkeypatch.setattr(global_config, "clock_topic", clock_topic)
    stream_name = clock_topic.replace("/", "_")
    monkeypatch.setattr(tap, "RECORDINGS_DIR", tmp_path)
    monkeypatch.setenv("DIMOS_RUN_ID", "test-clock")
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(
        global_config, "record_topics", "*" if record_clock else "imu,tf,observations,events"
    )
    monkeypatch.setattr(global_config, "use_sim_time", True)
    ticks = _Transport()
    mocker.patch.object(tap, "make_transport", return_value=ticks)
    types = {"imu": Imu, "tf": TFMessage, "observations": WorldState, "events": String}
    ports = {name: _Transport() for name in types}

    @contextmanager
    def observe(callback):
        for name, kind in types.items():
            callback(name, kind, ports[name])
        yield

    coordinator = mocker.Mock(spec=ModuleCoordinator)
    coordinator.transports = {(name, kind): ports[name] for name, kind in types.items()}
    coordinator.observe_transports = observe
    with tap.recording(coordinator):
        for ns in [0, 20_000_000]:
            ticks.publish(SampleHeader(source_id=1, time_ns=ns, sequence=ns))
            ports["events"].publish(String("event"))
            ticks.publish(
                SampleHeader(source_id=1, time_ns=ns + 5_000_000, sequence=ns + 5_000_000)
            )
            ports["imu"].publish(Imu(ts=ns / 1e9))
            ports["tf"].publish(
                TFMessage(Transform(ts=ns / 1e9, frame_id="map", child_frame_id="base"))
            )
            ports["observations"].publish(
                WorldState(
                    header=SampleHeader(source_id=1, time_ns=ns, sequence=ns),
                    timestamp=Time(sec=1_800_000_000, nsec=ns),
                )
            )
    assert not ticks.callbacks
    with SqliteStore(path=str(tap.recording_dir() / "memory.db"), must_exist=True) as store:
        window = RecordingWindow.from_store(store, 0.0, 0.03)
        assert (stream_name in store.list_streams()) == record_clock
        if record_clock:
            assert store.recorded_topic(stream_name) == clock_topic
            assert [row.ts for row in store.stream(stream_name)] == [
                0,
                0.005,
                0.02,
                0.025,
            ]
        for name in types:
            assert [row.ts for row in window.apply(store.stream(name)).order_by("ts")] == [
                0.0,
                0.02,
            ]
