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

import os
from pathlib import Path

from filelock import Timeout
import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli.commands.record import record_app
from dimos.core import run_registry
from dimos.core.run_registry import RecorderEntry, RunEntry, RunZenoh
from dimos.experimental.memory import rust_cli_recorder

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
        zenoh=RunZenoh("dimos-domains/20260101-000000-abcd-go2/", _SESSION),
    )
    entry.save()
    return entry


def test_start_attaches_a_recorder_to_the_running_instance(
    running: RunEntry, mocker: MockerFixture
) -> None:
    def started(entry: RunEntry, *, file_name: str, topics: str) -> RecorderEntry:
        return RecorderEntry(pid=7, path=file_name, log="recorder.log")

    start = mocker.patch.object(rust_cli_recorder, "start_recorder", side_effect=started)

    result = CliRunner().invoke(record_app, ["start", "--topics", "odom"])

    assert result.exit_code == 0, result.output
    (entry,), arguments = start.call_args
    assert entry.run_id == running.run_id
    file_name = arguments.pop("file_name")
    assert file_name.startswith("memory-") and file_name.endswith(".mcap")
    assert arguments == {"topics": "odom"}
    assert RunEntry.load(running.registry_path).recorders == [
        RecorderEntry(pid=7, path=file_name, log="recorder.log")
    ]


def test_a_second_start_in_the_same_second_writes_its_own_file(
    running: RunEntry, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(rust_cli_recorder, "RECORDINGS_DIR", tmp_path / "recordings")
    mocker.patch("time.strftime", return_value="120000")
    names = []

    def started(entry: RunEntry, *, file_name: str, topics: str) -> RecorderEntry:
        path = rust_cli_recorder.recording_path(entry, file_name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
        names.append(file_name)
        return RecorderEntry(pid=7, path=str(path), log="recorder.log")

    mocker.patch.object(rust_cli_recorder, "start_recorder", side_effect=started)

    results = [CliRunner().invoke(record_app, ["start"]) for _ in range(2)]

    assert [result.exit_code for result in results] == [0, 0], results[1].output
    assert names == ["memory-120000.mcap", "memory-120000-2.mcap"]


def test_start_needs_a_run_on_zenoh(running: RunEntry, mocker: MockerFixture) -> None:
    running.zenoh = None
    running.save()
    prepare = mocker.patch.object(rust_cli_recorder, "prepare_rust_recorder")

    result = CliRunner().invoke(record_app, ["start"])

    assert result.exit_code == 1
    assert "is not on zenoh" in result.output
    prepare.assert_not_called()


def test_stop_finishes_the_recordings_and_leaves_the_instance(
    running: RunEntry, mocker: MockerFixture
) -> None:
    recorder = RecorderEntry(pid=7, path="memory-120000.mcap", log="recorder.log")
    running.recorders.append(recorder)
    running.save()
    mocker.patch.object(rust_cli_recorder, "recorder_state", return_value="recording")
    stop = mocker.patch.object(rust_cli_recorder, "stop_recorder", return_value=True)

    result = CliRunner().invoke(record_app, ["stop", "--run", running.run_id])

    assert result.exit_code == 0, result.output
    stop.assert_called_once_with(recorder, force=False)
    assert "Recording finished: memory-120000.mcap" in result.output
    assert RunEntry.load(running.registry_path).recorders == []


def test_a_recording_started_while_another_is_stopped_stays_registered(
    running: RunEntry, mocker: MockerFixture
) -> None:
    stopped = RecorderEntry(pid=7, path="memory-120000.mcap", log="recorder.log")
    started = RecorderEntry(pid=8, path="memory-120500.mcap", log="recorder.log")
    running.recorders.append(stopped)
    running.save()
    mocker.patch.object(rust_cli_recorder, "recorder_state", return_value="recording")
    mocker.patch.object(rust_cli_recorder, "start_recorder", return_value=started)

    def stop(recorder: RecorderEntry, *, force: bool) -> bool:
        # The file takes a while to finish, and a recording is started from another terminal meanwhile.
        assert CliRunner().invoke(record_app, ["start"]).exit_code == 0
        return True

    mocker.patch.object(rust_cli_recorder, "stop_recorder", side_effect=stop)

    result = CliRunner().invoke(record_app, ["stop"])

    assert result.exit_code == 0, result.output
    assert RunEntry.load(running.registry_path).recorders == [started]


def test_no_other_command_changes_the_recorders_while_one_saves_its_change(
    running: RunEntry, mocker: MockerFixture
) -> None:
    started = RecorderEntry(pid=7, path="memory-120000.mcap", log="recorder.log")
    mocker.patch.object(rust_cli_recorder, "start_recorder", return_value=started)
    save = RunEntry.save
    refused: list[bool] = []

    def save_as_another_command_tries(entry: RunEntry) -> None:
        try:
            run_registry.registry_lock().acquire(timeout=0)
        except Timeout:
            refused.append(True)
        save(entry)

    mocker.patch.object(RunEntry, "save", save_as_another_command_tries)

    result = CliRunner().invoke(record_app, ["start"])

    assert result.exit_code == 0, result.output
    assert refused == [True]
    assert RunEntry.load(running.registry_path).recorders == [started]


def test_stop_leaves_no_entry_for_an_instance_that_exited_meanwhile(
    running: RunEntry, mocker: MockerFixture
) -> None:
    running.recorders.append(RecorderEntry(pid=7, path="memory-120000.mcap", log="recorder.log"))
    running.save()
    mocker.patch.object(rust_cli_recorder, "recorder_state", return_value="recording")

    def stop(recorder: RecorderEntry, *, force: bool) -> bool:
        # The instance exits while the file is finished, and removes its entry.
        running.remove()
        return True

    mocker.patch.object(rust_cli_recorder, "stop_recorder", side_effect=stop)

    result = CliRunner().invoke(record_app, ["stop"])

    assert result.exit_code == 0, result.output
    assert "Recording finished: memory-120000.mcap" in result.output
    assert not running.registry_path.exists()
