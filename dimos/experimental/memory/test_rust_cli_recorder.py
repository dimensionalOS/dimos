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

from collections.abc import Callable, Iterator
import json
import os
from pathlib import Path
import signal
import subprocess

import pytest
from pytest_mock import MockerFixture

from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.run_registry import RecorderEntry, RunEntry, RunZenoh
from dimos.experimental.memory import rust_cli_recorder
from dimos.experimental.memory.rust_cli_recorder import (
    BYTE_BUDGET,
    FINISHED_MESSAGE,
    FINISHING_MESSAGE,
    READY_MESSAGE,
    RecorderStartError,
    check_mcap_recording,
    recorder_state,
    start_recorder,
    stop_recorder,
)
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES, ZenohConfig

_SESSION = ZenohConfig(mode="client", connect=["tcp/127.0.0.1:7448"]).to_wire()

# Stands in for the binary: it logs what the real one logs, and keeps the config it was sent.
_FAKE_RECORDER = f"""#!/bin/sh
read -r config
printf '%s' "$config" > "$(dirname "$0")/config.json"
log=$(printf '%s' "$config" | sed -n 's/.*"log": "\\([^"]*\\)".*/\\1/p')
printf '%s' "${{DIMOS_RUN_ID-unset}}" > "$(dirname "$0")/run_id"
printf '%s' "$RUST_LOG" > "$(dirname "$0")/rust_log"
finish() {{
    echo '{FINISHING_MESSAGE}' >> "$log"
    echo '{FINISHED_MESSAGE}' >> "$log"
    exit 0
}}
trap finish TERM
echo 'a line in the log' >> "$log"
echo 'a line on stderr' >&2
echo '{READY_MESSAGE}' >> "$log"
while :; do sleep 0.05; done
"""


@pytest.fixture
def fake_recorder(tmp_path: Path, mocker: MockerFixture) -> Path:
    """Makes ``start_recorder`` run a script in place of the binary. Returns the script's folder."""
    executable = tmp_path / "bin" / "dimos-transport-recorder"
    executable.parent.mkdir()
    executable.write_text(_FAKE_RECORDER)
    executable.chmod(0o755)
    mocker.patch.object(rust_cli_recorder, "prepare_rust_recorder", return_value=executable)
    return executable.parent


@pytest.fixture
def start(
    tmp_path: Path, fake_recorder: Path, monkeypatch: pytest.MonkeyPatch
) -> Iterator[Callable[[], RecorderEntry]]:
    """Starts a recorder of a run that is this process. Whatever it started is killed afterwards."""
    monkeypatch.setattr(rust_cli_recorder, "RECORDINGS_DIR", tmp_path / "recordings")
    entry = RunEntry(
        run_id="run-1",
        pid=os.getpid(),
        blueprint="go2",
        started_at="2026-01-01T00:00:00+00:00",
        log_dir=str(tmp_path / "logs"),
        zenoh=RunZenoh("dimos-domains/run-1/", _SESSION),
    )
    started: list[RecorderEntry] = []

    def start() -> RecorderEntry:
        started.append(start_recorder(entry, file_name="memory.mcap", topics="odom, /front_*"))
        return started[-1]

    yield start
    for recorder in started:
        stop_recorder(recorder, force=True)


def test_starts_a_recorder_and_stops_it(
    tmp_path: Path,
    fake_recorder: Path,
    start: Callable[[], RecorderEntry],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("DIMOS_RUN_ID", "run-1")
    monkeypatch.setenv("DIMOS_LOG_LEVEL", "WARNING")

    recorder = start()

    assert recorder_state(recorder) == "recording"
    config = json.loads((fake_recorder / "config.json").read_text())
    assert config == {
        "key_prefix": "dimos-domains/run-1/",
        "topics": ["odom", "front_*"],
        "output": str(tmp_path / "recordings" / "run-1" / "memory.mcap"),
        "log": str(tmp_path / "logs" / "recorder-memory.log"),
        "byte_budget": BYTE_BUDGET,
        "watch_pid": os.getpid(),
        "session": _SESSION,
    }
    # The sweep of a run's leftover processes finds them by this variable.
    assert (fake_recorder / "run_id").read_text() == "unset"
    # A run that logs only warnings still gets the info lines the recorder's state is read from.
    assert (fake_recorder / "rust_log").read_text() == (
        f"warn,{ZENOH_LOG_DIRECTIVES},dimos_transport_recorder=info"
    )

    assert stop_recorder(recorder)
    assert recorder_state(recorder) == "dead"
    # What it writes to stderr follows the lines it logged.
    log = Path(recorder.log).read_text()
    assert log.index("a line in the log") < log.index("a line on stderr")


def test_a_pid_that_went_to_another_process_is_never_signaled(tmp_path: Path) -> None:
    stranger = subprocess.Popen(["sleep", "60"])
    try:
        recorder = RecorderEntry(stranger.pid, "memory.mcap", str(tmp_path / "recorder.log"))

        assert recorder_state(recorder) == "dead"
        assert not stop_recorder(recorder, force=True)
        assert stranger.poll() is None
    finally:
        stranger.kill()
        stranger.wait()


def test_force_stop_leaves_the_file_unfinished(start: Callable[[], RecorderEntry]) -> None:
    recorder = start()

    assert not stop_recorder(recorder, force=True)
    assert recorder_state(recorder) == "dead"


def test_start_fails_when_the_recorder_exits_before_it_is_ready(
    fake_recorder: Path, start: Callable[[], RecorderEntry]
) -> None:
    (fake_recorder / "dimos-transport-recorder").write_text("#!/bin/sh\nread -r config\nexit 3\n")

    with pytest.raises(RecorderStartError, match="exited with status 3"):
        start()


def test_an_interrupted_start_leaves_no_recorder_running(
    start: Callable[[], RecorderEntry], mocker: MockerFixture
) -> None:
    launched = mocker.spy(subprocess, "Popen")
    mocker.patch.object(rust_cli_recorder, "_logged", side_effect=KeyboardInterrupt)

    with pytest.raises(KeyboardInterrupt):
        start()

    assert launched.spy_return.returncode == -signal.SIGKILL


def test_start_never_overwrites_a_recording(
    tmp_path: Path, fake_recorder: Path, start: Callable[[], RecorderEntry]
) -> None:
    path = tmp_path / "recordings" / "run-1" / "memory.mcap"
    path.parent.mkdir(parents=True)
    path.write_bytes(b"an earlier recording")

    with pytest.raises(RecorderStartError, match="never overwritten"):
        start()
    assert path.read_bytes() == b"an earlier recording"
    assert not (fake_recorder / "config.json").exists()


def test_start_reads_no_other_recorder_s_log(
    tmp_path: Path, fake_recorder: Path, start: Callable[[], RecorderEntry]
) -> None:
    log = tmp_path / "logs" / "recorder-memory.log"
    log.parent.mkdir(parents=True)
    log.write_text(READY_MESSAGE)

    with pytest.raises(RecorderStartError, match="another recorder's log"):
        start()
    assert not (fake_recorder / "config.json").exists()


def test_mcap_is_recorded_only_over_zenoh() -> None:
    check_mcap_recording(GlobalConfig(record="mcap", transport="zenoh"))
    with pytest.raises(ValueError, match="records zenoh, not lcm"):
        check_mcap_recording(GlobalConfig(record="mcap", transport="lcm"))


def test_prepare_reuses_the_built_recorder(tmp_path: Path, mocker: MockerFixture) -> None:
    executable = (
        tmp_path
        / "dimos/experimental/memory/transport_recorder/result/bin/dimos-transport-recorder"
    )
    executable.parent.mkdir(parents=True)
    executable.touch()
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    build = mocker.patch.object(subprocess, "Popen")
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    build.assert_not_called()


def test_prepare_uses_the_prebuilt_recorder_and_never_builds(
    tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    monkeypatch.setattr(global_config, "build_native", True)
    mocker.patch(
        "dimos.core.native_module.get_project_root", side_effect=AssertionError("checkout")
    )
    build = mocker.patch.object(subprocess, "Popen")
    with pytest.raises(
        FileNotFoundError, match="'dimos-transport-recorder' has no prebuilt binary"
    ):
        rust_cli_recorder.prepare_rust_recorder()
    executable = tmp_path / "dimos-transport-recorder/bin/dimos-transport-recorder"
    executable.parent.mkdir(parents=True)
    executable.touch()
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    build.assert_not_called()


def test_prepare_builds_a_missing_recorder(
    tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "build_native", False)
    source = tmp_path / "dimos/experimental/memory/transport_recorder"
    executable = source / "result/bin/dimos-transport-recorder"
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    process = mocker.Mock()
    process.stdout = []
    process.returncode = 0
    process.wait.return_value = 0

    def build(*args: object, **kwargs: object) -> object:
        executable.parent.mkdir(parents=True)
        executable.touch()
        return process

    popen = mocker.patch.object(subprocess, "Popen", side_effect=build)
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    assert popen.call_args.kwargs["cwd"] == str(source)
    assert popen.call_args.args[0] == (
        "nix build -L -f ../../../../native/rust dimos-transport-recorder"
    )
