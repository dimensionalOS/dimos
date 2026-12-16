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

import importlib.util
import os
from pathlib import Path
import socket
import subprocess
import time
from typing import cast
import uuid

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import global_config
from dimos.core.transport import LCMTransport
from dimos.experimental.memory import rust_cli_recorder
from dimos.experimental.memory.rust_cli_recorder import RustRecordingSession
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu

pytestmark = pytest.mark.self_hosted

_RUST_PACKAGE = DIMOS_PROJECT_ROOT / "dimos" / "experimental" / "memory" / "rust"
_EXECUTABLE = Path(
    os.environ.get(
        "DIMOS_MEMORY_RECORDER_TEST_EXECUTABLE",
        str(_RUST_PACKAGE / "result" / "bin" / "dimos-memory-recorder"),
    )
)
_MCAP_AVAILABLE = importlib.util.find_spec("mcap") is not None


@pytest.fixture(scope="module")
def rust_recorder_executable() -> Path:
    # Build locally. Should already be built in CI.
    if not _EXECUTABLE.is_file():
        subprocess.run(
            [
                "nix",
                "--extra-experimental-features",
                "nix-command flakes",
                "build",
                "-L",
                "-f",
                "../../../../native/rust",
                "dimos-memory-recorder",
            ],
            cwd=_RUST_PACKAGE,
            check=True,
        )
    assert _EXECUTABLE.is_file()
    return _EXECUTABLE


def _free_port() -> int:
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return int(listener.getsockname()[1])


@pytest.mark.parametrize(
    "store_kind",
    ["sqlite", "mcap"],
)
def test_cli_recording_uses_existing_binary_for_both_formats(
    tmp_path: Path,
    rust_recorder_executable: Path,
    store_kind: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    suffix = "db" if store_kind == "sqlite" else "mcap"
    artifact = tmp_path / f"memory.{suffix}"
    lcm_url = f"udpm://239.255.76.67:{_free_port()}?ttl=0"
    monkeypatch.setenv("LCM_DEFAULT_URL", lcm_url)
    monkeypatch.setattr(global_config, "record_engine", "rust")
    monkeypatch.setattr(global_config, "record", store_kind)
    monkeypatch.setattr(global_config, "record_topics", "*")
    monkeypatch.setattr(global_config, "record_encoding_threads", 2)
    monkeypatch.setattr(global_config, "transport", "lcm")
    monkeypatch.setattr(global_config, "build_native", False)
    monkeypatch.setattr(
        rust_cli_recorder, "prepare_rust_recorder", lambda: rust_recorder_executable
    )
    monkeypatch.setattr(rust_cli_recorder, "recording_dir", lambda: tmp_path)
    channel = f"/rust-recorder-{uuid.uuid4().hex[:8]}"
    publisher: LCMTransport[Imu] = LCMTransport(channel, Imu, url=lcm_url)
    session = RustRecordingSession(rust_cli_recorder.make_plan({("imu", Imu): publisher}))
    expected = Imu(ts=22.5, frame_id="imu_link", angular_velocity=Vector3(1.0, 2.0, 3.0))
    try:
        publisher.start()
        session.start()
        for _ in range(3):
            publisher.broadcast(None, expected)
            time.sleep(0.05)
    finally:
        session.stop()
        publisher.stop()

    memory: SqliteStore | McapStore
    if store_kind == "mcap" and not _MCAP_AVAILABLE:
        data = artifact.read_bytes()
        assert data.startswith(b"\x89MCAP0\r\n")
        assert data.endswith(b"\x89MCAP0\r\n")
        return
    if store_kind == "sqlite":
        memory = SqliteStore(path=str(artifact))
    else:
        memory = McapStore(path=str(artifact))
    with memory:
        observation = cast("Observation[Imu]", memory.stream("imu").first())
        assert observation.ts == 22.5
        assert isinstance(observation.data, Imu)
        assert observation.data.lcm_encode() == expected.lcm_encode()
