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
import threading
import time
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.memory.replay_module import ReplayModule, replay_module
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

pytestmark = [
    pytest.mark.filterwarnings("error::pytest.PytestUnhandledThreadExceptionWarning"),
    pytest.mark.filterwarnings("error::pytest.PytestUnraisableExceptionWarning"),
]

# Recorded seconds; odom and lidar interleave, camera starts first.
_RECORDING = {
    "odom": [1.00, 1.02, 1.04],
    "lidar": [1.01, 1.03],
    "camera": [0.99, 1.05],
}


@pytest.fixture
def recording(tmp_path: Path) -> str:
    path = tmp_path / "replay.db"
    # A page per row forces each advance to read SQLite again.
    with SqliteStore(path=str(path), page_size=1) as store:
        for name, timestamps in _RECORDING.items():
            stream = store.stream(name, float)
            for ts in timestamps:
                stream.append(ts, ts=ts)
    return str(path)


@pytest.fixture
def play(recording: str) -> Iterator[Any]:
    """Start a replay of *recording*; every port's frames go to one (port, frame) list."""
    modules: list[ReplayModule] = []

    def start(topics: str = "*", **config: Any) -> tuple[ReplayModule, list[tuple[str, float]]]:
        module = replay_module(recording, topics)(dataset=recording, topics=topics, **config)
        modules.append(module)
        published: list[tuple[str, float]] = []
        for name, port in module.outputs.items():
            port.subscribe(lambda frame, name=name: published.append((name, frame)))
        module.start()
        return module, published

    yield start
    for module in modules:
        module.stop()


def test_streams_publish_in_recorded_order(play: Any) -> None:
    module, published = play(speed=10.0)
    module.on_system_modules_ready([])
    assert module.replay_done.wait(HUNG_TEST_TIMEOUT)

    expected = sorted((ts, name) for name, stamps in _RECORDING.items() for ts in stamps)
    assert published == [(name, ts) for ts, name in expected]


def test_nothing_publishes_before_the_clock_starts(play: Any) -> None:
    module, published = play()
    assert published == []
    module.on_system_modules_ready([])
    assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    assert len(published) == sum(map(len, _RECORDING.values()))


def test_no_frame_publishes_before_its_recorded_offset(play: Any) -> None:
    module, published = play(topics="odom", speed=0.5)
    arrivals: list[float] = []
    module.outputs["odom"].subscribe(lambda _frame: arrivals.append(time.monotonic()))
    started = time.monotonic()
    module.on_system_modules_ready([])
    assert module.replay_done.wait(HUNG_TEST_TIMEOUT)

    # At half speed the 20 ms recorded gaps take 40 ms. Timers only ever wake late.
    assert arrivals[1] - started >= 0.04
    assert arrivals[2] - started >= 0.08


def test_slow_subscriber_drops_nothing_and_warns_once(play: Any, mocker: MockerFixture) -> None:
    log = mocker.patch("dimos.memory.replay_module.logger")
    module, published = play(topics="odom", lag_warning=0.05)
    module.outputs["odom"].subscribe(lambda _frame: time.sleep(0.1))  # twice the lag warning
    module.on_system_modules_ready([])
    assert module.replay_done.wait(HUNG_TEST_TIMEOUT)

    assert [frame for _, frame in published] == _RECORDING["odom"]
    assert log.warning.call_count == 1
    assert log.warning.call_args.args == ("Replay is behind schedule",)


def test_loop_replays_in_order_after_the_gap(play: Any) -> None:
    module, published = play(topics="odom", loop=True, loop_gap=0.3)
    arrivals: list[float] = []
    second_pass = threading.Event()

    def on_frame(_frame: float) -> None:
        arrivals.append(time.monotonic())
        if len(arrivals) == 2 * len(_RECORDING["odom"]):
            second_pass.set()

    module.outputs["odom"].subscribe(on_frame)
    started = time.monotonic()
    module.on_system_modules_ready([])
    assert second_pass.wait(HUNG_TEST_TIMEOUT)

    assert [frame for _, frame in published[:6]] == [*_RECORDING["odom"], *_RECORDING["odom"]]
    # The pass's last frame is due 0.04 s in and the next pass 0.3 s after it. Timers only wake late.
    assert arrivals[3] - started >= 0.04 + 0.3


def test_stop_from_a_callback_closes_the_recording(play: Any) -> None:
    module, published = play(topics="odom")
    stopped = threading.Event()

    def stop_on_frame(_frame: float) -> None:
        module.stop()
        stopped.set()

    module.outputs["odom"].subscribe(stop_on_frame)
    module.on_system_modules_ready([])
    assert stopped.wait(HUNG_TEST_TIMEOUT)
    assert published == [("odom", _RECORDING["odom"][0])]
    assert module._store is None


def test_failing_subscriber_leaves_the_other_streams_playing(
    play: Any, mocker: MockerFixture
) -> None:
    log = mocker.patch("dimos.memory.replay_module.logger")
    module, published = play(speed=10.0)

    def broken(_frame: float) -> None:
        raise RuntimeError("subscriber bug")

    module.outputs["lidar"].subscribe(broken)
    module.on_system_modules_ready([])
    assert module.replay_done.wait(HUNG_TEST_TIMEOUT)

    assert [frame for name, frame in published if name == "odom"] == _RECORDING["odom"]
    assert log.exception.call_count == len(_RECORDING["lidar"])


@pytest.mark.parametrize("frames", [("first",), ("first", "second")])
def test_overdue_passes_keep_their_gap(frames: tuple[str, ...], mocker: MockerFixture) -> None:
    now = 0.0
    arrivals: list[tuple[float, str]] = []
    buffered: list[Any] = []

    def put(item: Any) -> bool:
        if len(buffered) == 3 * len(frames):
            return False
        buffered.append(item)
        return True

    def wait(delay: float) -> bool:
        nonlocal now
        now += delay
        return False

    def publish(frame: str) -> None:
        nonlocal now
        arrivals.append((now, frame))
        if len(arrivals) == len(frames):
            now += 0.2  # Block once, long enough for both repeats to be overdue.

    mocker.patch("dimos.memory.replay_module.time", monotonic=lambda: now)
    module = mocker.Mock()
    module.config = mocker.Mock(loop=True, speed=2.0, loop_gap=0.0, lag_warning=0.5)
    module._read_pass.side_effect = lambda: ((10.0, ("odom", frame), None) for frame in frames)
    module._buffer.put.side_effect = put
    module._stopped.wait.side_effect = wait
    module.outputs = {"odom": mocker.Mock(publish=publish)}

    ReplayModule._read_passes(module)
    module._buffer.get.side_effect = [*buffered, None]
    ReplayModule._publish(module, 0.0)
    assert arrivals == [(when, frame) for when in (0.0, 0.2, 0.25) for frame in frames]


def test_single_frame_loop_reuses_the_clip_and_spaces_its_deliveries(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    path = tmp_path / "poses.db"
    with SqliteStore(path=str(path), page_size=1) as store:
        odom = store.stream("odom", PoseStamped)
        for ts in (1.00, 1.02, 1.04):
            odom.append(PoseStamped(ts=ts, frame_id="odom", position=(2.5, 0.0, 0.0)), ts=ts)
    scans = mocker.patch.object(
        ReplayModule, "_rows_of", autospec=True, side_effect=ReplayModule._rows_of
    )
    module = replay_module(str(path))(
        dataset=str(path), seek=0.02, duration=0.005, loop=True, speed=0.5, buffer_size=2
    )
    arrivals: list[float] = []
    later_seen: list[tuple[float, str, float]] = []
    fourth = threading.Event()

    def edit_first(frame: PoseStamped) -> None:
        nonlocal unsubscribe
        arrivals.append(time.monotonic())
        frame.ts = 777.0
        frame.frame_id = "edited"
        frame.position.x = 999.0
        unsubscribe()
        unsubscribe = module.outputs["odom"].subscribe(observe_later)

    def observe_later(frame: PoseStamped) -> None:
        arrivals.append(time.monotonic())
        later_seen.append((frame.ts, frame.frame_id, frame.position.x))
        if len(arrivals) == 4:
            fourth.set()

    unsubscribe = module.outputs["odom"].subscribe(edit_first)
    try:
        module.start()
        start = time.monotonic()
        module.on_system_modules_ready([])
        assert fourth.wait(HUNG_TEST_TIMEOUT)
        assert arrivals[3] - start >= 0.15
        assert later_seen[:3] == [(1.02, "odom", 2.5)] * 3
        assert scans.call_count == 1
    finally:
        unsubscribe()
        module.stop()
    with SqliteStore(path=str(path)) as store:
        saved = list(store.stream("odom").order_by("ts"))[1].data
        assert (saved.ts, saved.frame_id, saved.position.x) == (1.02, "odom", 2.5)


def test_single_frame_mcap_pointcloud_loop_preserves_fields(tmp_path: Path) -> None:
    import numpy as np

    from dimos.memory.store.mcap import McapStore
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

    writer_mod = pytest.importorskip("mcap.writer")
    path = tmp_path / "cloud.mcap"
    cloud = PointCloud2.from_numpy(
        np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], np.float32),
        timestamp=32.0,
        frame_id="lidar",
        intensities=np.array([3.25, 9.5], np.float32),
    )
    with path.open("wb") as raw:
        writer = writer_mod.Writer(raw)
        writer.start(profile="dimos")
        chan = writer.register_channel(
            "cloud",
            "lcm",
            0,
            {
                "dimos.payload_type": "dimos.msgs.sensor_msgs.PointCloud2.PointCloud2",
                "dimos.observation_time": "publish_time",
            },
        )
        for sec in (10, 11, 13):
            writer.add_message(chan, sec * 10**9, cloud.lcm_encode(), sec * 10**9)
        writer.finish()

    def fields_of(msg: PointCloud2) -> dict[str, Any]:
        pts = msg.pointcloud_tensor.point
        return {field: pts[field].numpy().tolist() for field in sorted(pts)}

    seen: list[dict[str, Any]] = []
    done = threading.Event()
    module = replay_module(str(path))(
        dataset=str(path), seek=1.0, duration=0.25, loop=True, buffer_size=1
    )

    def on_cloud(msg: PointCloud2) -> None:
        if len(seen) < 3:
            seen.append(fields_of(msg))
        if len(seen) == 3:
            done.set()

    unsubscribe = module.outputs["cloud"].subscribe(on_cloud)
    try:
        module.start()
        module.on_system_modules_ready([])
        assert done.wait(HUNG_TEST_TIMEOUT)
    finally:
        unsubscribe()
        module.stop()
    with McapStore(path=str(path)) as store:
        reopened = fields_of(store.stream("cloud").time_range(11.0, 11.0).first().data)
    assert reopened["intensities"] == [[3.25], [9.5]]
    assert seen == [reopened] * 3
