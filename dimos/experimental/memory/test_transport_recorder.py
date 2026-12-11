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

from collections.abc import Callable, Iterator
from contextlib import ExitStack
import json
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

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.experimental.memory.rust_cli_recorder import (
    FINISHED_MESSAGE,
    READY_MESSAGE,
    prepare_rust_recorder,
    stream_name,
)
from dimos.memory.store.mcap import McapStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.service import zenohservice
from dimos.protocol.service.zenohservice import ZenohConfig

pytestmark = pytest.mark.self_hosted

# The recorder, the process it watches, a session that publishes to it, and the key prefix.
Recording = tuple["subprocess.Popen[bytes]", "subprocess.Popen[bytes]", zenoh.Session, str]


def _stamp(seconds: float) -> object:
    """Matches a time read back from a file, which is whole nanoseconds turned into a float."""
    return pytest.approx(seconds, rel=0, abs=1e-6)


@pytest.fixture(scope="module")
def recorder_executable() -> Path:
    return prepare_rust_recorder()


def _free_port() -> int:
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return int(listener.getsockname()[1])


def _wait_for_log(
    log: Path, logged: Callable[[str], bool], what: str, process: subprocess.Popen[bytes]
) -> None:
    deadline = time.monotonic() + HUNG_TEST_TIMEOUT
    while time.monotonic() < deadline:
        if log.exists() and logged(log.read_text()):
            return
        if process.poll() is not None:
            break
        time.sleep(0.05)
    text = log.read_text() if log.exists() else ""
    pytest.fail(f"the recorder did not log {what}; exit={process.poll()}, log={text!r}")


def _records(log_text: str, key: str) -> bool:
    """Whether the log says a message on ``key`` is with the recorder."""
    # The log also holds whatever the recorder wrote to stderr, which is not JSON.
    lines = [json.loads(line) for line in log_text.splitlines() if line.startswith("{")]
    return any(
        line["fields"].get("message") == "recording a key" and line["fields"].get("key") == key
        for line in lines
    )


def _kill(process: subprocess.Popen[bytes]) -> None:
    if process.poll() is None:
        process.kill()
    process.wait(timeout=HUNG_TEST_TIMEOUT)


@pytest.fixture
def record(recorder_executable: Path, tmp_path: Path) -> Iterator[Callable[[list[str]], Recording]]:
    """Starts a recorder of the streams the topics select, which watches a child process."""
    with ExitStack() as cleanup:

        def start(topics: list[str]) -> Recording:
            endpoint = f"tcp/127.0.0.1:{_free_port()}"
            key_prefix = f"dimos-domains/{uuid.uuid4().hex[:8]}/"
            log = tmp_path / "recorder.log"
            watched = subprocess.Popen(["sleep", "600"])
            cleanup.callback(_kill, watched)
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
                    [str(recorder_executable)],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.DEVNULL,
                    stderr=errors,
                )
            cleanup.callback(_kill, recorder)
            assert recorder.stdin is not None
            recorder.stdin.write(json.dumps(config).encode() + b"\n")
            recorder.stdin.close()
            _wait_for_log(log, lambda text: READY_MESSAGE in text, "that it is ready", recorder)
            dialer = ZenohConfig(
                mode="client", connect=[endpoint], multicast=False, gossip=False, connect_timeout=5
            )
            session = cleanup.enter_context(zenoh.open(zenohservice._zenoh_config(dialer)))
            return recorder, watched, session, key_prefix

        yield start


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
    tmp_path: Path, record: Callable[[list[str]], Recording]
) -> None:
    recorder, watched, session, prefix = record(["*"])
    log = tmp_path / "recorder.log"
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
    # One session's messages arrive in the order they were put, so the last is the one to wait for.
    last = f"{prefix}agent_state"
    _wait_for_log(log, lambda text: _records(text, last), f"a message on {last}", recorder)

    watched.send_signal(signal.SIGKILL)
    assert recorder.wait(timeout=HUNG_TEST_TIMEOUT) == 0

    assert "the watched process exited" in log.read_text()
    assert FINISHED_MESSAGE in log.read_text()

    with McapStore(path=str(tmp_path / "memory.mcap")) as store:
        assert set(store.list_streams()) == {"color_image", "odom", "tf", "agent_state"}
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
        assert store.stream("agent_state").first().data == b"\x01\x02"


def test_records_only_the_streams_its_topics_name(
    tmp_path: Path, record: Callable[[list[str]], Recording]
) -> None:
    # A stream on a topic of several parts is selected by the name Python gives that topic.
    # The globs are read as fnmatch reads them, where a doubled star is a star.
    recorder, _watched, session, prefix = record(["odom", "front_**", stream_name("/go2/odom")])
    odometry = Odometry(ts=1_800_000_001.0, frame_id="world").lcm_encode()
    _publish(session, f"{prefix}rear_odom/nav_msgs.Odometry", [odometry])
    _publish(session, f"{prefix}odom/nav_msgs.Odometry", [odometry])
    _publish(session, f"{prefix}go2/odom/nav_msgs.Odometry", [odometry])
    _publish(session, f"{prefix}front_odom/nav_msgs.Odometry", [odometry])
    last = f"{prefix}front_odom/nav_msgs.Odometry"
    _wait_for_log(
        tmp_path / "recorder.log",
        lambda text: _records(text, last),
        f"a message on {last}",
        recorder,
    )

    recorder.send_signal(signal.SIGTERM)
    assert recorder.wait(timeout=HUNG_TEST_TIMEOUT) == 0

    with McapStore(path=str(tmp_path / "memory.mcap")) as store:
        assert set(store.list_streams()) == {"odom", "front_odom", "go2_odom"}
