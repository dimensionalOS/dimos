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

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import uuid

import numpy as np
import pytest
import zenoh

from dimos.constants import DIMOS_PROJECT_ROOT, HUNG_TEST_TIMEOUT
from dimos.memory.store.mcap import McapStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.service import zenohservice
from dimos.protocol.service.zenohservice import ZenohConfig

pytestmark = pytest.mark.self_hosted

_CRATE = DIMOS_PROJECT_ROOT / "dimos" / "experimental" / "memory" / "transport_recorder"
_EXECUTABLE = Path(
    os.environ.get(
        "DIMOS_TRANSPORT_RECORDER_TEST_EXECUTABLE",
        str(_CRATE / "result" / "bin" / "dimos-transport-recorder"),
    )
)
_READY = "transport recorder ready"
_FINISHED = "transport recorder finished"


def _stamp(seconds: float) -> object:
    """Matches a time read back from a file, which is whole nanoseconds turned into a float."""
    return pytest.approx(seconds, rel=0, abs=1e-6)


@pytest.fixture(scope="module")
def recorder_executable() -> Path:
    # Build locally. Should already be built in CI.
    if not _EXECUTABLE.is_file():
        subprocess.run(
            [
                "nix",
                "--extra-experimental-features",
                "nix-command flakes",
                "build",
                "-L",
                "path:.#dimos-transport-recorder",
                "--no-write-lock-file",
            ],
            cwd=_CRATE,
            check=True,
        )
    assert _EXECUTABLE.is_file()
    return _EXECUTABLE


def _free_port() -> int:
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return int(listener.getsockname()[1])


def _wait_for_log(log: Path, message: str, process: subprocess.Popen[bytes]) -> None:
    deadline = time.monotonic() + HUNG_TEST_TIMEOUT
    while time.monotonic() < deadline:
        if log.exists() and message in log.read_text():
            return
        if process.poll() is not None:
            break
        time.sleep(0.05)
    text = log.read_text() if log.exists() else ""
    pytest.fail(f"the recorder did not log {message!r}; exit={process.poll()}, log={text!r}")


@contextmanager
def _recording(
    executable: Path, tmp_path: Path, topics: list[str]
) -> Iterator[tuple[subprocess.Popen[bytes], subprocess.Popen[bytes], zenoh.Session, str]]:
    """A recorder watching a child process, and a session that publishes to it.

    Yields the recorder, the process it watches, the publishing session and the key prefix.
    """
    endpoint = f"tcp/127.0.0.1:{_free_port()}"
    key_prefix = f"dimos-domains/{uuid.uuid4().hex[:8]}/"
    log = tmp_path / "recorder.log"
    watched = subprocess.Popen(["sleep", "600"])
    config = {
        "key_prefix": key_prefix,
        "topics": topics,
        "output": str(tmp_path / "memory.mcap"),
        "log": str(log),
        "byte_budget": 64 * 1024 * 1024,
        "watch_pid": watched.pid,
        "session": ZenohConfig(
            mode="peer", listen=[endpoint], multicast=False, gossip=False, connect_timeout=0
        ).to_wire(),
    }
    with open(log, "ab") as errors:
        recorder = subprocess.Popen(
            [str(executable)], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=errors
        )
    assert recorder.stdin is not None
    recorder.stdin.write(json.dumps(config).encode() + b"\n")
    recorder.stdin.close()
    try:
        _wait_for_log(log, _READY, recorder)
        dialer = ZenohConfig(
            mode="client", connect=[endpoint], multicast=False, gossip=False, connect_timeout=5
        )
        with zenoh.open(zenohservice._zenoh_config(dialer)) as session:
            yield recorder, watched, session, key_prefix
    finally:
        for process in (recorder, watched):
            if process.poll() is None:
                process.kill()
            process.wait(timeout=HUNG_TEST_TIMEOUT)


def _publish(session: zenoh.Session, key: str, payloads: list[bytes]) -> None:
    """Put the payloads once the recorder's subscription has reached this session."""
    publisher = session.declare_publisher(key, congestion_control=zenoh.CongestionControl.BLOCK)
    matched = threading.Event()
    publisher.declare_matching_listener(lambda status: matched.set() if status.matching else None)
    if publisher.matching_status.matching:  # type: ignore[attr-defined]
        matched.set()
    assert matched.wait(HUNG_TEST_TIMEOUT), f"no subscriber for {key}"
    for payload in payloads:
        publisher.put(payload)


def test_finishes_the_file_when_the_watched_process_is_killed(
    tmp_path: Path, recorder_executable: Path
) -> None:
    with _recording(recorder_executable, tmp_path, topics=["*"]) as (
        recorder,
        watched,
        session,
        prefix,
    ):
        image = Image(
            data=np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3),
            format=ImageFormat.RGB,
            frame_id="camera",
            ts=1_800_000_000.25,
        )
        odometry = [Odometry(ts=1_800_000_001.0 + i, frame_id="world") for i in range(3)]
        tf = TFMessage(
            Transform(
                translation=Vector3(1.0, 2.0, 3.0),
                frame_id="world",
                child_frame_id="base_link",
                ts=1_800_000_005.5,
            )
        )
        _publish(session, f"{prefix}color_image/sensor_msgs.Image", [image.lcm_encode()])
        _publish(
            session,
            f"{prefix}odom/nav_msgs.Odometry",
            [message.lcm_encode() for message in odometry],
        )
        # A key that first appears after others are already being written.
        _publish(session, f"{prefix}tf/tf2_msgs.TFMessage", [tf.lcm_encode()])
        _publish(session, f"{prefix}agent_state", [b"\x01\x02"])
        session.close()
        # The puts are on the wire. Give the recorder a moment to take them off it.
        time.sleep(0.5)

        watched.send_signal(signal.SIGKILL)
        assert recorder.wait(timeout=HUNG_TEST_TIMEOUT) == 0

    log = (tmp_path / "recorder.log").read_text()
    assert "the watched process exited" in log
    assert _FINISHED in log

    with McapStore(path=str(tmp_path / "memory.mcap")) as store:
        assert set(store.list_streams()) == {"color_image", "odom", "tf", "dimos_agent_state"}
        recorded_image = store.stream("color_image", Image).first()
        assert isinstance(recorded_image.data, Image)
        # An observation's time is the stamp the message carries, not when it arrived.
        assert recorded_image.ts == _stamp(image.ts)
        assert np.array_equal(recorded_image.data.data, image.data)
        recorded_odometry = store.stream("odom", Odometry).order_by("ts").to_list()
        assert isinstance(recorded_odometry[0].data, Odometry)
        assert [observation.ts for observation in recorded_odometry] == [
            _stamp(message.ts) for message in odometry
        ]
        recorded_tf = store.stream("tf", TFMessage).first()
        assert recorded_tf.ts == _stamp(1_800_000_005.5)
        assert recorded_tf.data.transforms[0].child_frame_id == "base_link"
        assert store.stream("dimos_agent_state").first().data == b"\x01\x02"


def test_records_only_the_streams_its_topics_name(
    tmp_path: Path, recorder_executable: Path
) -> None:
    with _recording(recorder_executable, tmp_path, topics=["odom", "front_*"]) as (
        recorder,
        _watched,
        session,
        prefix,
    ):
        odometry = Odometry(ts=1_800_000_001.0, frame_id="world").lcm_encode()
        _publish(session, f"{prefix}odom/nav_msgs.Odometry", [odometry])
        _publish(session, f"{prefix}front_odom/nav_msgs.Odometry", [odometry])
        _publish(session, f"{prefix}rear_odom/nav_msgs.Odometry", [odometry])
        session.close()
        time.sleep(0.5)

        recorder.send_signal(signal.SIGTERM)
        assert recorder.wait(timeout=HUNG_TEST_TIMEOUT) == 0

    with McapStore(path=str(tmp_path / "memory.mcap")) as store:
        assert set(store.list_streams()) == {"odom", "front_odom"}
