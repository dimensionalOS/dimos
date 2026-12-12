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

import asyncio
from collections.abc import Callable
import json
from pathlib import Path
import runpy
import sys
import threading
from unittest.mock import Mock

from mcap.writer import Writer
import pytest
from reactivex import operators as ops

from dimos.constants import DIMOS_PROJECT_ROOT, HUNG_TEST_TIMEOUT
from dimos.core.global_config import global_config
from dimos.core.transport import LCMTransport, PubSubTransport, ZenohTransport
from dimos.core.transport_factory import make_transport
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.g1_replay import G1Replay
from dimos.utils.threadpool import run_in_thread


@pytest.mark.parametrize("suffix", [".db", ".mcap"])
def test_replays_odometry_from_sqlite_and_mcap(tmp_path: Path, suffix: str) -> None:
    recorded = Odometry(ts=12.5, frame_id="odom")
    path = tmp_path / f"recording{suffix}"
    if suffix == ".mcap":
        with path.open("wb") as output:
            writer = Writer(output)
            writer.start(profile="dimos")
            channel = writer.register_channel(
                topic="pointlio_odometry",
                message_encoding="lcm",
                schema_id=0,
                metadata={
                    "dimos.payload_type": "dimos.msgs.nav_msgs.Odometry.Odometry",
                    "dimos.observation_time": "publish_time",
                },
            )
            writer.add_message(
                channel_id=channel,
                log_time=13_000_000_000,
                publish_time=12_500_000_000,
                data=recorded.lcm_encode(),
            )
            writer.finish()
    else:
        with SqliteStore(path=str(path)) as store:
            store.stream("pointlio_odometry", Odometry).append(recorded, ts=recorded.ts)

    replay = G1Replay(dataset=str(path))
    received: list[Odometry] = []
    published = threading.Event()

    def on_odometry(message: Odometry) -> None:
        received.append(message)
        published.set()

    replay.pointlio_odometry.subscribe(on_odometry)
    try:
        replay.start()
        replay.on_system_modules_ready([])
        assert published.wait(5.0)
    finally:
        replay.stop()
    assert [message.lcm_encode() for message in received] == [recorded.lcm_encode()]


def test_observation_can_stop_replay_during_startup_rollback(tmp_path: Path) -> None:
    replay = G1Replay(dataset=str(tmp_path / "missing.db"))
    observation = replay.pointlio_odometry.pure_observable().pipe(ops.finally_action(replay.stop))
    replay.register_disposable(observation.subscribe())
    with pytest.raises(FileNotFoundError, match=r"missing\.db"):
        run_in_thread(replay.start, "start-replay").result(timeout=5.0)
    assert replay.rpc is None
    replay.start()  # The finalizer explicitly stopped this instance.


def test_retry_after_recording_becomes_available(tmp_path: Path) -> None:
    path = tmp_path / "g1.db"
    module = G1Replay(dataset=str(path))
    received: list[Odometry] = []
    module.pointlio_odometry.subscribe(received.append)

    rollback_finished = threading.Event()

    def retry_from_finalizer() -> None:
        with pytest.raises(RuntimeError, match="rolling back"):
            module.start()
        with pytest.raises(RuntimeError, match="rolling back"):
            module.on_system_modules_ready([])
        rollback_finished.set()

    observation = module.pointlio_odometry.pure_observable().pipe(
        ops.finally_action(retry_from_finalizer)
    )
    module.register_disposable(observation.subscribe())
    try:
        with pytest.raises(FileNotFoundError):
            module.start()
        assert rollback_finished.is_set()
        with SqliteStore(path=str(path)) as store:
            store.stream("pointlio_odometry", Odometry).append(Odometry(ts=2.0), ts=2.0)
        module.start()
        assert not received
        module.on_system_modules_ready([])
        assert module.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert [msg.ts for msg in received] == [2.0]
    finally:
        module.stop()


@pytest.mark.parametrize("stop_in_finalizer", [False, True])
def test_failed_start_from_owned_loop(tmp_path: Path, stop_in_finalizer: bool) -> None:
    replay = G1Replay(dataset=str(tmp_path / "missing.db"))
    owner = replay._loop_thread
    assert owner is not None
    if stop_in_finalizer:
        observation = replay.pointlio_odometry.pure_observable().pipe(
            ops.finally_action(replay.stop)
        )
        replay.register_disposable(observation.subscribe())

    async def attempt() -> None:
        with pytest.raises(FileNotFoundError, match=r"missing\.db"):
            replay.start()

    async def caller() -> None:
        await asyncio.create_task(attempt())
        await asyncio.sleep(0)  # The caller can finish its async error handling.

    try:
        replay.spawn(caller()).result(timeout=5.0)
    finally:
        replay.stop()
    owner.join(timeout=5.0)
    assert not owner.is_alive()


def test_replay_logs_source_duration_and_completion(tmp_path, mocker):
    path = tmp_path / "g1.db"
    with SqliteStore(path=str(path)) as store:
        odom = store.stream("pointlio_odometry", Odometry)
        for ts in (1.0, 2.0):
            odom.append(Odometry(ts=ts), ts=ts)
    log = mocker.patch("dimos.memory.replay_module.logger")
    with G1Replay(dataset=str(path)) as replay:
        log.info.assert_called_once_with(
            "Replay started",
            source=str(path),
            path=str(path),
            duration_s=1.0,
            speed=1.0,
            loop=False,
        )
        replay.on_system_modules_ready([])
        assert replay.replay_done.wait(HUNG_TEST_TIMEOUT)
        assert log.info.call_args_list[1:] == [mocker.call("Replay finished", source=str(path))]


@pytest.mark.parametrize(
    "name, payload, error",
    [
        ("temperature", 2, ValueError),
        ("realsense_depth_camera_info", 2, TypeError),
        ("pointlio_odometry", None, ValueError),
    ],
)
def test_invalid_recording_fails_before_readiness(tmp_path, name, payload, error):
    path = tmp_path / "g1.db"
    with SqliteStore(path=str(path)) as store:
        stream = store.stream(name, Odometry if payload is None else type(payload))
        if payload is not None:
            stream.append(payload, ts=1.0)
    module = G1Replay(dataset=str(path))
    try:
        with pytest.raises(error, match=name):
            module.start()
        assert module._store is None
        assert module._loop_thread is None
        assert module.rpc is not None
    finally:
        module.stop()


def test_start_reads_calibration_only_inside_the_window(tmp_path, mocker):
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo

    path = tmp_path / "g1.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("pointlio_odometry", Odometry).append(Odometry(ts=1.0), ts=1.0)
        store.stream("realsense_camera_info", CameraInfo).append(CameraInfo(), ts=2.0)
    mocker.patch.object(CameraInfo, "lcm_decode", side_effect=OSError("cannot read calibration"))
    module = G1Replay(dataset=str(path), buffer_size=1)
    try:
        with pytest.raises(OSError, match="cannot read calibration"):
            module.start()
        assert module._store is None
        assert module.rpc is not None
    finally:
        module.stop()
    with G1Replay(dataset=str(path), seek=5.0) as replay:
        replay.on_system_modules_ready([])
        assert replay.replay_done.wait(HUNG_TEST_TIMEOUT)


@pytest.mark.parametrize("backend", ["zenoh", "lcm"])
def test_trajectory_script_uses_coordinator_channels(
    backend: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    script = runpy.run_path(str(DIMOS_PROJECT_ROOT / "scripts/g1_replay.py"))
    monkeypatch.setattr(global_config, "transport", backend)
    monkeypatch.setattr(global_config, "zenoh_domain", "replay-test")
    sample = [0.0] * script["NUM_DOF"]
    path = tmp_path / "sample.json"
    path.write_text(
        json.dumps(
            {
                "joint_names": script["CANONICAL_JOINTS"],
                "samples": [{"position": sample, "ts": 0.0}],
            }
        )
    )
    monkeypatch.setattr(sys, "argv", ["g1_replay", "--file", str(path), "--ramp", "0"])
    state = make_transport("/g1/joints", JointState)
    command = make_transport("/g1/joint_command", JointState)
    received: list[list[float]] = []

    def subscribe(
        endpoint: PubSubTransport[JointState], callback: Callable[[JointState], None]
    ) -> Callable[[], None]:
        assert endpoint.channel == state.channel and type(endpoint) is type(state)
        callback(script["make_joint_state"](sample))
        return lambda: None

    def publish(endpoint: PubSubTransport[JointState], message: JointState) -> None:
        assert endpoint.channel == command.channel and type(endpoint) is type(command)
        received.append(list(message.position))

    for transport in (LCMTransport, ZenohTransport):
        monkeypatch.setattr(transport, "subscribe", subscribe)
        monkeypatch.setattr(transport, "publish", publish)
        monkeypatch.setattr(transport, "stop", Mock())

    script["main"]()
    assert received == [sample, sample]  # Initial pose, then the single trajectory sample.
