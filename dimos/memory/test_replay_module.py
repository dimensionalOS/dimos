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

from pathlib import Path
import threading
import time
from typing import Any
from unittest import mock

import pytest
from pytest_mock import MockerFixture
from reactivex.disposable import Disposable

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.stream import Out
from dimos.memory.replay_module import replay_module
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.observation import Observation
from dimos.memory.utils.time_window import RecordingWindow
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


@pytest.fixture
def recording(tmp_path: Path) -> str:
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    odom = store.stream("odom", PoseStamped)
    goal = store.stream("goal", PoseStamped)
    for ts in (1.0, 1.1, 1.2):
        odom.append(PoseStamped(ts=ts), ts=ts)
    goal.append(PoseStamped(ts=1.05), ts=1.05)
    store.stop()
    return str(path)


def test_ports_come_from_the_recording(recording: str) -> None:
    cls = replay_module(recording)
    assert cls.__annotations__ == {"goal": Out[PoseStamped], "odom": Out[PoseStamped]}
    assert replay_module(recording, topics="odom").__annotations__ == {"odom": Out[PoseStamped]}
    assert cls.stream_types == {"goal": PoseStamped, "odom": PoseStamped}
    assert replay_module("").__annotations__ == {}
    with pytest.raises(ValueError, match="matched none of: goal, odom"):
        replay_module(recording, topics="nope")


def test_module_publishes_recorded_messages(recording: str) -> None:
    cls = replay_module(recording)
    module = cls(dataset=recording)
    got: dict[str, list[float]] = {"odom": [], "goal": []}
    module.outputs["odom"].subscribe(lambda m: got["odom"].append(m.ts))
    module.outputs["goal"].subscribe(lambda m: got["goal"].append(m.ts))
    module.start()
    module.on_system_modules_ready([])
    deadline = time.time() + 5
    while time.time() < deadline and len(got["odom"]) < 3:
        time.sleep(0.01)
    module.stop()
    assert [round(t, 3) for t in got["odom"]] == [1.0, 1.1, 1.2]
    assert [round(t, 3) for t in got["goal"]] == [1.05]


def test_stop_waits_for_in_flight_decode(recording: str, mocker: MockerFixture) -> None:
    entered = threading.Event()
    stop_waiting = threading.Event()
    decoded = threading.Event()
    decoded_at_dispose: list[bool] = []
    reader: list[threading.Thread] = []
    decode = Observation.data.fget
    join = threading.Thread.join
    calls = 0

    def held_decode(obs: Observation[Any]) -> Any:
        nonlocal calls
        calls += 1
        if calls == 1:  # the frame start() buffers
            return decode(obs)
        reader.append(threading.current_thread())
        entered.set()
        assert stop_waiting.wait(HUNG_TEST_TIMEOUT), "stop did not wait for the decode"
        data = decode(obs)
        decoded.set()
        return data

    def tracked_join(thread: threading.Thread, timeout: float | None = None) -> None:
        if thread in reader and threading.current_thread() is stopper:
            stop_waiting.set()
        join(thread, timeout)

    mocker.patch.object(Observation, "data", property(held_decode))
    mocker.patch.object(threading.Thread, "join", tracked_join)
    module = replay_module(recording, topics="odom")(
        dataset=recording, topics="odom", buffer_size=1
    )
    module.register_disposable(Disposable(lambda: decoded_at_dispose.append(decoded.is_set())))
    stopper = threading.Thread(target=module.stop)
    module.start()
    assert entered.wait(HUNG_TEST_TIMEOUT), "the reader did not decode ahead of the buffer"
    stopper.start()
    join(stopper, HUNG_TEST_TIMEOUT)

    assert not stopper.is_alive()
    assert decoded_at_dispose == [True]
    with SqliteStore(path=recording) as store:
        assert [obs.data.ts for obs in store.stream("odom")] == pytest.approx([1.0, 1.1, 1.2])


def test_portless_class_gets_ports_from_dataset(recording: str) -> None:
    """A worker imports the class without a recording; the instance still has the ports."""
    module = replay_module("")(dataset=recording)
    assert sorted(module.outputs) == ["goal", "odom"]
    module.stop()


def test_topic_filter_reaches_the_instance(recording: str) -> None:
    """Workers rebuild ports from config, so the filter must travel in the blueprint kwargs."""
    cls = replay_module(recording, topics="odom")
    assert cls.blueprint(dataset=recording).blueprints[0].kwargs["topics"] == "odom"
    module = replay_module("")(dataset=recording, topics="odom")
    assert sorted(module.outputs) == ["odom"]
    module.stop()


def test_stream_named_like_a_module_attribute_is_skipped(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from unittest.mock import MagicMock

    from dimos.memory import replay_module as rm

    log = MagicMock()
    monkeypatch.setattr(rm, "logger", log)
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    store.stream("start", PoseStamped).append(PoseStamped(ts=1.0), ts=1.0)
    store.stream("odom", PoseStamped).append(PoseStamped(ts=1.0), ts=1.0)
    store.stop()
    assert list(replay_module(str(path)).__annotations__) == ["odom"]
    module = replay_module("")(dataset=str(path))
    assert sorted(module.outputs) == ["odom"]
    module.stop()
    assert [c.args[1] for c in log.warning.call_args_list] == ["start", "start"]


def test_subclass_payload_gets_the_base_port_type(tmp_path: Path) -> None:
    """A recorded unitree Odometry is a PoseStamped on the wire; the port must say so or a
    PoseStamped consumer of the same name lands on a different topic."""
    from dimos.robot.unitree.type.odometry import Odometry

    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    store.stream("odom", Odometry).append(Odometry(ts=1.0), ts=1.0)
    store.stop()
    assert replay_module(str(path)).__annotations__ == {"odom": Out[PoseStamped]}


def _publications(module: Any) -> list[tuple[str, Any]]:
    """Every message the module publishes, in order, with its port name."""
    published: list[tuple[str, Any]] = []
    for name, port in module.outputs.items():
        port.subscribe(lambda msg, name=name: published.append((name, msg)))
    return published


def _replay_to_the_end(module: Any) -> None:
    try:
        module.start()
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
    finally:
        module.stop()


def _tf_recording(path: Path) -> None:
    """A moving world -> base edge on tf, and base -> camera / lidar mounts on tf_static."""
    with SqliteStore(path=str(path)) as store:
        tf = store.stream("tf", TFMessage)
        for ts in (1000.0, 1001.0):
            tf.append(TFMessage(Transform(frame_id="world", child_frame_id="base", ts=ts)), ts=ts)
        tf_static = store.stream("tf_static", TFMessage)
        for child, ts in (("camera", 1000.25), ("lidar", 1000.5)):
            transform = Transform(frame_id="base", child_frame_id=child, ts=ts)
            tf_static.append(TFMessage(transform), ts=ts)


def test_static_tf_replays_as_recorded(tmp_path: Path, wait_until: Any) -> None:
    path = tmp_path / "memory.db"
    _tf_recording(path)
    module = replay_module(str(path))(dataset=str(path), loop=True, speed=20.0)
    published = _publications(module)
    try:
        module.start()
        module.on_system_modules_ready([])
        wait_until(lambda: len(published) >= 8, timeout=5)
    finally:
        module.stop()
    edges = [(name, [t.child_frame_id for t in msg.transforms]) for name, msg in published]
    one_pass = [
        ("tf", ["base"]),
        ("tf_static", ["camera"]),
        ("tf_static", ["lidar"]),
        ("tf", ["base"]),
    ]
    assert edges[:8] == one_pass * 2


@pytest.mark.parametrize(
    ("seek", "duration", "expected_odom", "expected_tf"),
    [
        (None, 1.0, [999.5, 1000.0], [1000.0]),
        (0.5, None, [1000.0, 1001.0], [1000.0, 1001.0]),
        (990.0, 1.0, [], []),
    ],
)
def test_window_is_measured_from_the_first_timed_row(
    tmp_path: Path,
    seek: float | None,
    duration: float | None,
    expected_odom: list[float],
    expected_tf: list[float],
) -> None:
    # Odometry starts half a second before the moving tf.
    path = tmp_path / "memory.db"
    _tf_recording(path)
    with SqliteStore(path=str(path)) as store:
        for ts in (999.5, 1000.0, 1001.0):
            store.stream("odom", PoseStamped).append(PoseStamped(ts=ts), ts=ts)
    module = replay_module(str(path))(dataset=str(path), seek=seek, duration=duration, speed=20.0)
    published = _publications(module)
    _replay_to_the_end(module)
    assert [msg.ts for name, msg in published if name == "odom"] == expected_odom
    tf = [t for name, msg in published if name == "tf" for t in msg.transforms]
    assert [t.ts for t in tf] == expected_tf


def test_seek_on_late_topic_uses_recording_origin(tmp_path: Path) -> None:
    path = tmp_path / "memory.db"
    _tf_recording(path)
    with SqliteStore(path=str(path)) as store:
        for ts in (1010.0, 1010.25):
            store.stream("late", PoseStamped).append(PoseStamped(ts=ts), ts=ts)
    cls = replay_module(str(path), topics="late")
    module = cls(dataset=str(path), topics="late", seek=10.0, duration=0.5, speed=20.0)
    published = _publications(module)
    _replay_to_the_end(module)
    assert [msg.ts for _, msg in published] == [1010.0, 1010.25]


def test_slow_decode_delays_later_frames_but_drops_none(
    recording: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    real = Observation.data.fget

    def slow(obs: Observation[Any]) -> Any:
        if obs.ts == 1.05:  # the goal frame, before the last two odom frames
            time.sleep(0.2)
        return real(obs)

    monkeypatch.setattr(Observation, "data", property(slow))
    module = replay_module(recording)(dataset=recording)
    got: dict[str, list[float]] = {"odom": [], "goal": []}
    module.outputs["odom"].subscribe(lambda m: got["odom"].append(m.ts))
    module.outputs["goal"].subscribe(lambda m: got["goal"].append(m.ts))
    module.start()
    module.on_system_modules_ready([])
    deadline = time.time() + 5
    while time.time() < deadline and (len(got["odom"]) < 3 or not got["goal"]):
        time.sleep(0.01)
    module.stop()
    assert [round(t, 3) for t in got["odom"]] == [1.0, 1.1, 1.2]


def test_slow_stream_setup_does_not_skip_the_first_frames(recording: str) -> None:
    """Setup slower than the recording's first frames loses none of them."""
    real = RecordingWindow.apply

    def slow(self: RecordingWindow, stream: Any) -> Any:
        time.sleep(0.1)  # longer than the recording, on every query
        return real(self, stream)

    got: dict[str, list[float]] = {"odom": [], "goal": []}
    with mock.patch.object(RecordingWindow, "apply", slow):
        module = replay_module(recording)(dataset=recording)
        module.outputs["odom"].subscribe(lambda m: got["odom"].append(m.ts))
        module.outputs["goal"].subscribe(lambda m: got["goal"].append(m.ts))
        module.start()
        module.on_system_modules_ready([])
    deadline = time.time() + 5
    while time.time() < deadline and (len(got["odom"]) < 3 or not got["goal"]):
        time.sleep(0.01)
    module.stop()
    assert [round(t, 3) for t in got["odom"]] == [1.0, 1.1, 1.2]
    assert [round(t, 3) for t in got["goal"]] == [1.05]


def test_recorded_rerun_config_from_run_dir(tmp_path: Path) -> None:
    from dimos.memory.replay_module import recorded_rerun_config

    db = tmp_path / "20260910-135235-unitree-go2" / "memory.db"
    cfg = recorded_rerun_config(str(db))
    assert "world/robot_body" in cfg["static"]
    assert callable(cfg["blueprint"])  # the live layout, so replay looks like the live run
    assert recorded_rerun_config(str(tmp_path / "downloads" / "x.db")) == {}
    assert recorded_rerun_config(str(tmp_path / "20260910-135235-no-such-bp" / "m.db")) == {}


def test_dataset_path_resolves_names_and_skips_the_default(recording: str) -> None:
    from dimos.memory.replay_module import dataset_path

    assert dataset_path(recording) == recording
    assert dataset_path(recording, explicit=False) == recording  # a real file always counts
    assert (
        dataset_path("8a19846a0adf5755815fd039492c0255/go2_short", explicit=False) == ""
    )  # registry import: no download
    assert dataset_path("no-such-dataset-for-this-test") == ""


@pytest.mark.parametrize("exit_on_end", [False, True])
def test_exit_on_end_shuts_the_run_down_after_the_last_frame(recording, mocker, exit_on_end):
    client = mocker.Mock()
    connect = mocker.patch(
        "dimos.core.coordination.coordinator_rpc.CoordinatorRPC.connect", return_value=client
    )
    shutdown = threading.Event()
    client.stop.side_effect = shutdown.set
    module = replay_module(recording)(
        dataset=recording, exit_on_end=exit_on_end, rpc_name="replay-under-test"
    )
    try:
        module.start()
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        if exit_on_end:
            assert shutdown.wait(HUNG_TEST_TIMEOUT)
    finally:
        module.stop()
    if exit_on_end:
        client.call.assert_called_once_with("shutdown", requesting_module="replay-under-test")
    else:
        connect.assert_not_called()


def test_replay_logs_source_and_finishes_after_all_timed_streams(recording, mocker):
    log = mocker.patch("dimos.memory.replay_module.logger")
    module = replay_module(recording)(dataset=recording)
    odom: list[float] = []
    module.outputs["odom"].subscribe(lambda m: odom.append(m.ts))
    try:
        module.start()
        log.info.assert_called_once_with(
            "Replay started",
            source=recording,
            path=recording,
            duration_s=pytest.approx(0.2),
            speed=1.0,
            loop=False,
        )
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert len(odom) == 3  # goal ended first, with odom frames still to come
        assert log.info.call_args_list[1:] == [mocker.call("Replay finished", source=recording)]
    finally:
        module.stop()
