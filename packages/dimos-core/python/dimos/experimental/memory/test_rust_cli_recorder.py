# Copyright 2026-2027 Dimensional Inc.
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
import sys

import pytest
from pytest_mock import MockerFixture

from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.run_registry import RunEntry
from dimos.core.stream import Out
from dimos.experimental.memory import rust_cli_recorder
from dimos.experimental.memory.rust_cli_recorder import (
    RecorderConfig,
    RecorderEntry,
    RecorderStartError,
    RunZenoh,
    check_mcap_recording,
    recorded_stream_names,
    recorder_state,
    run_recorders,
    save_run_zenoh,
    start_recorder,
    stop_recorder,
)
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES, ZenohConfig

_SESSION = ZenohConfig(mode="client", connect=["tcp/127.0.0.1:7448"]).to_wire()

# Stands in for the binary: it keeps its lock, state and ready line as the real one does, and the config it was sent.
_FAKE_RECORDER = f"""#!{sys.executable}
import fcntl, json, os, signal, sys
from pathlib import Path

here = Path(sys.argv[0]).parent
config = json.loads(sys.stdin.readline())
(here / "config.json").write_text(json.dumps(config))
(here / "run_id").write_text(os.environ.get("DIMOS_RUN_ID", "unset"))
(here / "rust_log").write_text(os.environ.get("RUST_LOG", ""))
lock = open(config["lock"], "w")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)

def state(value):
    Path(config["state"] + ".new").write_text(value)
    os.replace(config["state"] + ".new", config["state"])

def finish(*_):
    state("finishing")
    state("finished")
    sys.exit(0)

signal.signal(signal.SIGTERM, finish)
state("recording")
print("a line on stderr", file=sys.stderr, flush=True)
print("ready", flush=True)
while True:
    signal.pause()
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
def run(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> RunEntry:
    """A run on zenoh that is this process."""
    monkeypatch.setattr(rust_cli_recorder, "RECORDINGS_DIR", tmp_path / "recordings")
    entry = RunEntry(
        run_id="run-1",
        pid=os.getpid(),
        blueprint="go2",
        started_at="2026-01-01T00:00:00+00:00",
        log_dir=str(tmp_path / "logs"),
    )
    save_run_zenoh(entry, RunZenoh("dimos-domains/run-1/", _SESSION))
    return entry


@pytest.fixture
def start(run: RunEntry, fake_recorder: Path) -> Iterator[Callable[[], RecorderEntry]]:
    """Starts a recorder of the run. Whatever it started is killed afterwards."""
    started: list[RecorderEntry] = []

    def start() -> RecorderEntry:
        started.append(start_recorder(run, file_name="memory.mcap", topics="odom, /front_*"))
        return started[-1]

    yield start
    for recorder in started:
        stop_recorder(recorder, force=True)


def test_starts_a_recorder_and_stops_it(
    tmp_path: Path,
    run: RunEntry,
    fake_recorder: Path,
    start: Callable[[], RecorderEntry],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("DIMOS_RUN_ID", "run-1")
    monkeypatch.delenv("RUST_LOG", raising=False)

    recorder = start()

    assert recorder_state(recorder) == "recording"
    # Another process finds it in the run's log folder.
    assert run_recorders(run) == [recorder]
    config = json.loads((fake_recorder / "config.json").read_text())
    log = tmp_path / "logs" / "recorder-memory.log"
    assert config == {
        "key_prefix": "dimos-domains/run-1/",
        "topics": ["odom", "front_*"],
        "output": str(tmp_path / "recordings" / "run-1" / "memory.mcap"),
        "log": str(log),
        "state": str(log.with_suffix(".state")),
        "lock": str(log.with_suffix(".lock")),
        "watch_pid": os.getpid(),
        "session": _SESSION,
        **RecorderConfig().model_dump(exclude={"log_level"}),
    }
    # The sweep of a run's leftover processes finds them by this variable.
    assert (fake_recorder / "run_id").read_text() == "unset"
    assert (fake_recorder / "rust_log").read_text() == f"info,{ZENOH_LOG_DIRECTIVES}"

    assert stop_recorder(recorder)
    assert recorder_state(recorder) == "finished"
    assert "a line on stderr" in log.read_text()


def test_a_pid_that_went_to_another_process_is_never_signaled(tmp_path: Path) -> None:
    stranger = subprocess.Popen(["cat"], stdin=subprocess.PIPE)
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


def test_start_needs_a_run_on_zenoh(
    run: RunEntry, fake_recorder: Path, start: Callable[[], RecorderEntry]
) -> None:
    (Path(run.log_dir) / "zenoh.json").unlink()

    with pytest.raises(RecorderStartError, match="is not on zenoh"):
        start()


def test_an_interrupted_start_leaves_no_recorder_running(
    start: Callable[[], RecorderEntry], mocker: MockerFixture
) -> None:
    launched = mocker.spy(subprocess, "Popen")
    # Ctrl-C once the recorder is launched, as its config is sent.
    mocker.patch.object(rust_cli_recorder.json, "dumps", side_effect=KeyboardInterrupt)

    with pytest.raises(KeyboardInterrupt):
        start()

    assert launched.spy_return.returncode == -signal.SIGKILL


def test_a_start_interrupted_as_it_publishes_its_entry_leaves_no_recorder(
    tmp_path: Path, start: Callable[[], RecorderEntry], mocker: MockerFixture
) -> None:
    launched = mocker.spy(subprocess, "Popen")
    mocker.patch.object(Path, "replace", side_effect=KeyboardInterrupt)

    with pytest.raises(KeyboardInterrupt):
        start()

    assert launched.spy_return.returncode == -signal.SIGKILL
    assert not list(tmp_path.rglob("recorder-*.tmp"))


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


def test_start_takes_no_other_recorder_s_log(
    tmp_path: Path, fake_recorder: Path, start: Callable[[], RecorderEntry]
) -> None:
    log = tmp_path / "logs" / "recorder-memory.log"
    log.write_text("another recorder's line")

    with pytest.raises(RecorderStartError, match="another recorder's log"):
        start()
    assert not (fake_recorder / "config.json").exists()


def test_mcap_is_recorded_only_over_zenoh() -> None:
    check_mcap_recording(GlobalConfig(record="mcap", transport="zenoh"))
    with pytest.raises(ValueError, match="records zenoh, not lcm"):
        check_mcap_recording(GlobalConfig(record="mcap", transport="lcm"))


class _Odometry:
    pass


class _Odom(Module):
    odom: Out[_Odometry]


def test_a_namespaced_stream_is_named_as_the_recorder_names_it() -> None:
    blueprint = _Odom.blueprint().namespace("robot0")
    assert recorded_stream_names(blueprint) == {"robot0_odom"}


def test_prepare_reuses_the_built_recorder(
    tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "build_native", False)
    executable = (
        tmp_path
        / "packages/dimos-core/crates/dimos-transport-recorder/result/bin/dimos-transport-recorder"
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


def test_prepare_without_nix_says_where_binaries_come_from_and_clones_nothing(
    mocker: MockerFixture,
) -> None:
    mocker.patch("dimos.core.native_module.shutil.which", return_value=None)
    mocker.patch("dimos.core.native_module.has_project_root", return_value=False)
    root = mocker.patch("dimos.core.native_module.get_project_root")
    with pytest.raises(FileNotFoundError, match="'dimos-transport-recorder' has no binary here"):
        rust_cli_recorder.prepare_rust_recorder()
    root.assert_not_called()


def test_prepare_builds_a_missing_recorder(
    tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "build_native", False)
    source = tmp_path / "packages/dimos-core/crates/dimos-transport-recorder"
    executable = source / "result/bin/dimos-transport-recorder"
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    mocker.patch("dimos.core.native_module.shutil.which", return_value="/usr/bin/nix")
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
