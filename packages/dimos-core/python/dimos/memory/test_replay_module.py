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

import importlib
import os
from pathlib import Path
import pickle
import subprocess
import sys
import threading
import time
from typing import Any
from unittest import mock

import pytest
from pytest_mock import MockerFixture
from reactivex import interval
from reactivex.disposable import Disposable
from reactivex.testing import TestScheduler

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.memory import blueprints, replay
from dimos.memory.replay_module import (
    ReplayModule,
    dataset_path,
    recorded_rerun_config,
    recording_path,
    replay_module,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.observation import Observation
from dimos.memory.utils.time_window import RecordingWindow
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.all_blueprints import all_blueprints
from dimos.utils.testing.install import link_dimos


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
    directory = Path(recording).parent
    (directory / "nested.db").mkdir()
    assert replay_module(str(directory)).stream_types == cls.stream_types
    assert replay_module("").__annotations__ == {}
    with pytest.raises(ValueError, match="matched none of: goal, odom"):
        replay_module(recording, topics="nope")


def test_reload_rebuilds_replay_ports_from_config(recording: str) -> None:
    with mock.patch.object(replay, "Replay"), mock.patch.object(replay, "REPLAY_DB"):
        replay.configure_replay(recording, "odom", export_env=False)
        for topic in ("odom", "goal"):
            cls = importlib.reload(replay).Replay
            atom = cls.blueprint(dataset=recording, topics=topic).active_blueprints[0]
            assert [stream.name for stream in atom.streams] == [topic]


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


class RobotPose(PoseStamped):
    """A robot's own pose class, such as the Odometry of the Go2."""


def test_subclass_payload_gets_the_base_port_type(tmp_path: Path) -> None:
    """A recorded subclass of PoseStamped is a PoseStamped on the wire; the port must say so
    or a PoseStamped consumer of the same name lands on a different topic."""
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    store.stream("odom", RobotPose).append(RobotPose(ts=1.0), ts=1.0)
    store.stop()
    assert replay_module(str(path)).__annotations__ == {"odom": Out[PoseStamped]}


def test_single_timestamp_stream_is_republished_and_not_the_anchor(tmp_path: Path) -> None:
    """camera_info stamped at import sits 39 s before the run; the run must start at odom."""
    path = tmp_path / "memory.db"
    store = SqliteStore(path=str(path))
    store.start()
    info = store.stream("camera_info", PoseStamped)
    for _ in range(3):
        info.append(PoseStamped(ts=1.0), ts=1.0)
    store.stream("odom", PoseStamped).append(PoseStamped(ts=40.0), ts=40.0)
    store.stop()
    module = replay_module(str(path))(dataset=str(path))
    got: dict[str, int] = {"camera_info": 0, "odom": 0}

    def count(name: str) -> Any:
        def on_next(_m: Any) -> None:
            got[name] += 1

        return on_next

    for name in got:
        module.outputs[name].subscribe(count(name))
    module.start()
    module.on_system_modules_ready([])
    deadline = time.time() + 5
    while time.time() < deadline and (got["camera_info"] < 2 or got["odom"] < 1):
        time.sleep(0.05)
    module.stop()
    assert got["camera_info"] >= 2  # republished at 1 Hz
    assert got["odom"] == 1  # arrived within the 5 s deadline, not 39 s later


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


def test_replay_layout_uses_selected_dataset(
    recording: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    with SqliteStore(path=str(tmp_path / "custom.db")) as store:
        store.stream("custom", PoseStamped).append(PoseStamped(ts=1.0), ts=1.0)
    mocker.patch.object(blueprints, "global_config", viewer="rerun", replay_db=recording)
    viewer = mocker.patch.object(blueprints, "vis_module", return_value=autoconnect())
    layout = mocker.patch.object(blueprints, "rerun_layout")
    mocker.patch.object(replay, "Replay")
    mocker.patch.object(replay, "REPLAY_DB")

    blueprints.build_replay(dataset=str(tmp_path / "custom"))
    callback = viewer.call_args.kwargs["rerun_config"]["blueprint"]
    layout.assert_not_called()
    pickle.loads(pickle.dumps(callback))()
    layout.assert_called_once_with({"custom": PoseStamped})


def test_recorded_viewer_config_reaches_replay_by_file_or_run_folder(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    """A run folder replays with the viewer its recording file gets, not the default layout."""
    run_dir = tmp_path / "20260910-135235-mybp"
    run_dir.mkdir()
    database = run_dir / "memory.db"
    with SqliteStore(path=str(database)) as store:
        store.stream("odom", PoseStamped).append(PoseStamped(ts=1.0), ts=1.0)
    # The blueprint that made the run: its bridge has a setting the default layout lacks.
    mocker.patch.dict(all_blueprints, {"mybp": "addon.blueprints:mybp"})
    mocker.patch(
        "dimos.robot.get_all_blueprints.get_blueprint_by_name",
        return_value=Module.blueprint(tf_axes=0.123),
    )
    mocker.patch("dimos.memory.replay_module.is_rerun_bridge", return_value=True)
    mocker.patch.object(blueprints, "global_config", viewer="rerun")
    viewer = mocker.patch.object(blueprints, "vis_module", return_value=autoconnect())
    mocker.patch.object(replay, "Replay")
    mocker.patch.object(replay, "REPLAY_DB")

    blueprints.build_replay(dataset=str(database))
    from_file = viewer.call_args.kwargs["rerun_config"].get("tf_axes")
    blueprints.build_replay(dataset=str(run_dir))
    from_folder = viewer.call_args.kwargs["rerun_config"].get("tf_axes")

    assert (from_file, from_folder) == (0.123, 0.123)


def test_recorded_rerun_config_does_not_reenter_replay(tmp_path: Path) -> None:
    with mock.patch(
        "dimos.robot.get_all_blueprints.get_blueprint_by_name", return_value=autoconnect()
    ) as lookup:
        assert recorded_rerun_config(str(tmp_path / "20260910-135235-replay" / "memory.db")) == {}
        lookup.assert_not_called()


def test_recorded_rerun_config_is_empty_without_a_registered_blueprint(tmp_path: Path) -> None:
    assert recorded_rerun_config(str(tmp_path / "downloads" / "x.db")) == {}
    assert recorded_rerun_config(str(tmp_path / "20260910-135235-no-such-bp" / "m.db")) == {}


def test_missing_recording_blueprint_dependency_uses_the_default_layout(tmp_path, monkeypatch):
    monkeypatch.setitem(all_blueprints, "test-replay", "absent_addon.blueprints:robot")
    assert recorded_rerun_config(str(tmp_path / "20260910-135235-test-replay" / "memory.db")) == {}


def test_headless_replay_runs_without_the_recording_blueprint(
    recording, tmp_path, monkeypatch
) -> None:
    run_dir = tmp_path / "20260910-135235-unitree-go2"
    run_dir.mkdir()
    database = Path(recording).rename(run_dir / "memory.db")
    # Hide the original blueprint in both the CLI and its forkserver workers.
    (tmp_path / "sitecustomize.py").write_text(
        "import sys\nsys.modules['dimos.robot.unitree.go2.blueprints.smart.unitree_go2'] = None\n"
    )
    monkeypatch.setenv("PYTHONPATH", link_dimos(tmp_path), prepend=os.pathsep)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("VIEWER", "rerun")

    run = subprocess.run(
        [
            sys.executable,
            "-m",
            "dimos.cli.dimos",
            "--viewer",
            "none",
            "--replay-db",
            str(database),
            "run",
            "replay",
            "--replay.exit-on-end=true",
        ],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=60,
    )

    assert run.returncode == 0, run.stdout + run.stderr


def test_dataset_path_resolves_names_and_skips_the_default(recording: str) -> None:
    assert dataset_path(recording) == recording
    assert dataset_path(recording, explicit=False) == recording  # a real file always counts
    home = Path(recording).parent
    with mock.patch.dict(os.environ, HOME=str(home)):
        assert dataset_path("~/memory.db") == str(recording_path("~/memory.db")) == recording
        assert dataset_path("~/") == str(home)
    with mock.patch.object(Path, "expanduser", side_effect=RuntimeError):
        assert dataset_path("~unknown/memory.db") == ""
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


@pytest.mark.parametrize("static", [False, True])
def test_replay_logs_source_and_finishes_after_all_timed_streams(recording, mocker, static):
    # Static metadata must not extend the reported duration or prevent completion.
    with SqliteStore(path=recording) as store:
        if static:
            info = store.stream("camera_info", PoseStamped)
            for _ in range(2):
                info.append(PoseStamped(ts=0.0), ts=0.0)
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


def test_replay_with_only_static_metadata_reports_completion(recording, mocker):
    with SqliteStore(path=recording) as store:
        for _ in range(2):
            store.stream("camera_info", PoseStamped).append(PoseStamped(ts=0.0), ts=0.0)
    scheduler = TestScheduler()
    mocker.patch(
        "dimos.memory.replay_module.interval",
        side_effect=lambda period: interval(period, scheduler=scheduler),
    )
    log = mocker.patch("dimos.memory.replay_module.logger")
    module = replay_module(recording, topics="camera_info")(dataset=recording, topics="camera_info")
    received = []
    with Disposable(module.outputs["camera_info"].subscribe(received.append)), module:
        module.on_system_modules_ready([])
        scheduler.advance_by(2)
    assert [message.ts for message in received] == [0.0, 0.0]
    assert log.info.call_args_list == [
        mocker.call(
            "Replay started",
            source=recording,
            path=recording,
            duration_s=0.0,
            speed=1.0,
            loop=False,
        ),
        mocker.call("Replay finished", source=recording),
    ]


def test_invalid_speed_is_rejected_before_opening_the_dataset(tmp_path: Path) -> None:
    from pydantic import ValidationError

    with pytest.raises(ValidationError, match="speed"):
        replay_module("")(dataset=str(tmp_path / "missing.db"), speed=0)


def test_public_registry_replay_discovers_ports_and_delivers_messages(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from typer.testing import CliRunner

    from dimos.cli.dimos import main
    from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
    from dimos.core.global_config import global_config
    from dimos.msgs.std_msgs.String import String
    from dimos.robot.get_all_blueprints import get_by_name

    db_path = tmp_path / "go2_short.db"
    with SqliteStore(path=str(db_path)) as store:
        sentence = store.stream("sentence", String)
        for idx in range(2):
            sentence.append(String(f"hello{idx}"), ts=1.0 + idx * 0.04)
    env_db = tmp_path / "other.db"
    with SqliteStore(path=str(env_db)) as store:
        env_stream = store.stream("environment", String)
        for idx in range(2):
            env_stream.append(String(f"env{idx}"), ts=1.0 + idx * 0.04)

    def _run_registry_replay() -> tuple[list[str], list[str]]:
        bp = autoconnect(get_by_name("replay")).solidify()
        parsed = BlueprintConfigParser(bp).parse(
            ["--replay.speed", "0.5"], environ=dict(os.environ)
        )
        atom = next(candidate for candidate in bp.active_blueprints if candidate.name == "replay")
        ports = [stream.name for stream in atom.streams]
        assert issubclass(atom.module, ReplayModule)
        mod = atom.module(**parsed.module_kwargs("replay"))
        delivered: list[str] = []
        try:
            for port_out in mod.outputs.values():
                port_out.subscribe(lambda msg: delivered.append(msg.data))
            mod.start()
            mod.on_system_modules_ready([])
            assert mod.replay_done.wait(2.0)
        finally:
            mod.stop()
        return ports, delivered

    saved_globals = global_config.model_dump()
    saved_fields_set = set(global_config.model_fields_set)
    try:
        monkeypatch.delenv("REPLAY_DB", raising=False)
        help_res = CliRunner().invoke(main, ["--viewer", "none", "run", "memory-module", "--help"])
        assert help_res.exit_code == 0

        monkeypatch.setenv("REPLAY_DB", str(env_db))
        assert _run_registry_replay() == (["environment"], ["env0", "env1"])

        global_config.update(replay_db=str(db_path))
        assert _run_registry_replay() == (["sentence"], ["hello0", "hello1"])
    finally:
        if hasattr(global_config, "apply_resolved"):
            global_config.apply_resolved(saved_globals, saved_fields_set)
        else:
            global_config.update(**saved_globals)
