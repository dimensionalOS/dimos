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

from dataclasses import asdict
import json
import os
from pathlib import Path

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli.commands.record import record_app
from dimos.core import run_registry
from dimos.core.run_registry import RunEntry
from dimos.experimental.memory import rust_cli_recorder
from dimos.experimental.memory.rust_cli_recorder import RecorderEntry, RunZenoh, save_run_zenoh

_SESSION: dict[str, object] = {"mode": "client", "connect": ["tcp/127.0.0.1:7448"]}


@pytest.fixture
def running(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> RunEntry:
    """A registry holding one run, which is this process."""
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    entry = RunEntry(
        run_id="20260101-000000-abcd-go2",
        pid=os.getpid(),
        blueprint="go2",
        started_at="2026-01-01T00:00:00+00:00",
        log_dir=str(tmp_path / "logs"),
    )
    entry.save()
    save_run_zenoh(entry, RunZenoh("dimos-domains/20260101-000000-abcd-go2/", _SESSION))
    return entry


def _started(entry: RunEntry, file_name: str) -> RecorderEntry:
    """A recorder of the run, as start_recorder leaves it in the run's log folder."""
    log = Path(entry.log_dir) / f"recorder-{Path(file_name).stem}.log"
    recorder = RecorderEntry(pid=7, path=file_name, log=str(log))
    recorder.entry_file.write_text(json.dumps(asdict(recorder)))
    return recorder


def test_start_attaches_a_recorder_to_the_running_instance(
    running: RunEntry, mocker: MockerFixture
) -> None:
    start = mocker.patch.object(
        rust_cli_recorder,
        "start_recorder",
        side_effect=lambda entry, **kw: _started(entry, kw["file_name"]),
    )

    result = CliRunner().invoke(record_app, ["start", "--topics", "odom"])

    assert result.exit_code == 0, result.output
    (entry,), arguments = start.call_args
    assert entry.run_id == running.run_id
    file_name = arguments.pop("file_name")
    assert file_name.startswith("memory-") and file_name.endswith(".mcap")
    assert arguments == {"topics": "odom"}
    assert [recorder.path for recorder in rust_cli_recorder.run_recorders(running)] == [file_name]


def test_a_second_start_in_the_same_second_writes_its_own_file(
    running: RunEntry, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(rust_cli_recorder, "RECORDINGS_DIR", tmp_path / "recordings")
    mocker.patch("time.strftime", return_value="120000")
    names = []

    def started(entry: RunEntry, *, file_name: str, topics: str) -> RecorderEntry:
        path = rust_cli_recorder.recording_path(entry, file_name)
        path.parent.mkdir(parents=True, exist_ok=True)
        try:
            path.touch(exist_ok=False)
        except FileExistsError as error:
            raise rust_cli_recorder.RecordingNameTakenError(file_name) from error
        names.append(file_name)
        return RecorderEntry(pid=7, path=str(path), log="recorder.log")

    mocker.patch.object(rust_cli_recorder, "start_recorder", side_effect=started)

    results = [CliRunner().invoke(record_app, ["start"]) for _ in range(2)]

    assert [result.exit_code for result in results] == [0, 0], results[1].output
    assert names == ["memory-120000.mcap", "memory-120000-2.mcap"]


def test_start_needs_a_run_on_zenoh(running: RunEntry, mocker: MockerFixture) -> None:
    (Path(running.log_dir) / "zenoh.json").unlink()
    prepare = mocker.patch.object(rust_cli_recorder, "prepare_rust_recorder")

    result = CliRunner().invoke(record_app, ["start"])

    assert result.exit_code == 1
    assert "is not on zenoh" in result.output
    prepare.assert_not_called()


def test_stop_finishes_the_recordings_and_leaves_the_instance(
    running: RunEntry, mocker: MockerFixture
) -> None:
    recorder = _started(running, "memory-120000.mcap")
    mocker.patch.object(rust_cli_recorder, "recorder_state", return_value="recording")
    stop = mocker.patch.object(rust_cli_recorder, "stop_recorder", return_value=True)

    result = CliRunner().invoke(record_app, ["stop", "--run", running.run_id])

    assert result.exit_code == 0, result.output
    stop.assert_called_once_with(recorder, force=False)
    assert "Recording finished: memory-120000.mcap" in result.output
    assert running.registry_path.exists()


def test_stop_skips_the_recorders_that_already_exited(
    running: RunEntry, mocker: MockerFixture
) -> None:
    _started(running, "memory-120000.mcap")
    mocker.patch.object(rust_cli_recorder, "recorder_state", return_value="finished")
    stop = mocker.patch.object(rust_cli_recorder, "stop_recorder")

    result = CliRunner().invoke(record_app, ["stop"])

    assert result.exit_code == 1
    assert "No recorder is running" in result.output
    stop.assert_not_called()
