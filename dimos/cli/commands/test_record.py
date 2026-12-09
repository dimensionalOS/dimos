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

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli.commands import record
from dimos.cli.commands.record import record_app
from dimos.core import run_registry
from dimos.core.run_registry import RecorderEntry, RunEntry
from dimos.experimental.memory import rust_cli_recorder

_SESSION: dict[str, object] = {"mode": "client", "connect": ["tcp/127.0.0.1:7448"]}


@pytest.fixture
def running(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> RunEntry:
    """A registry holding one run, which is this process."""
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(record, "RECORDINGS_DIR", tmp_path / "recordings")
    entry = RunEntry(
        run_id="20260101-000000-abcd-go2",
        pid=os.getpid(),
        blueprint="go2",
        started_at="2026-01-01T00:00:00+00:00",
        log_dir=str(tmp_path / "logs"),
        key_prefix="dimos-domains/20260101-000000-abcd-go2/",
        zenoh_session=_SESSION,
    )
    entry.save()
    return entry


def test_start_attaches_a_recorder_to_the_running_instance(
    running: RunEntry, tmp_path: Path, mocker: MockerFixture
) -> None:
    def started(**arguments: object) -> RecorderEntry:
        return RecorderEntry(pid=7, path=str(arguments["path"]), log="recorder.log")

    start = mocker.patch.object(rust_cli_recorder, "start_recorder", side_effect=started)

    result = CliRunner().invoke(record_app, ["start", "--topics", "odom"])

    assert result.exit_code == 0, result.output
    arguments = start.call_args.kwargs
    path = arguments.pop("path")
    assert path.parent == tmp_path / "recordings" / running.run_id
    assert path.name.startswith("memory-") and path.suffix == ".mcap"
    assert arguments == {
        "log_dir": tmp_path / "logs",
        "run_pid": os.getpid(),
        "key_prefix": running.key_prefix,
        "session": _SESSION,
        "topics": "odom",
    }
    assert RunEntry.load(running.registry_path).recorders == [
        RecorderEntry(pid=7, path=str(path), log="recorder.log")
    ]


def test_start_needs_a_run_on_zenoh(running: RunEntry, mocker: MockerFixture) -> None:
    running.zenoh_session = None
    running.save()
    start = mocker.patch.object(rust_cli_recorder, "start_recorder")

    result = CliRunner().invoke(record_app, ["start"])

    assert result.exit_code == 1
    assert "is not on zenoh" in result.output
    start.assert_not_called()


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
    stop.assert_called_once_with(recorder)
    assert "Recording finished: memory-120000.mcap" in result.output
    assert RunEntry.load(running.registry_path).recorders == []
