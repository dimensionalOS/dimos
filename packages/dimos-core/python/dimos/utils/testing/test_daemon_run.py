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

import json
import os
from pathlib import Path
import sys

import pytest
from pytest_mock import MockerFixture

from dimos.constants import RUN_SHUTDOWN_TIMEOUT
from dimos.utils.testing import daemon_run


def test_a_daemon_can_print_non_utf8_bytes(tmp_path: Path, mocker: MockerFixture) -> None:
    mocker.patch.object(
        daemon_run, "DIMOS", [sys.executable, "-c", "import os; os.write(1, b'\\xff')"]
    )

    with daemon_run.daemon_run(tmp_path) as run:
        assert run.output == "\ufffd"


@pytest.mark.parametrize(
    "markers", [("main.jsonl",), ("main.jsonl.1",), ("main.jsonl", "main.jsonl.1")]
)
def test_a_bad_registry_entry_still_sweeps_the_run(
    tmp_path: Path, mocker: MockerFixture, markers: tuple[str, ...]
) -> None:
    mocker.patch.object(daemon_run, "DIMOS", [sys.executable, "-c", "pass"])
    sweep = mocker.patch.object(daemon_run, "kill_run_processes")
    state = tmp_path / "state/dimos"
    logs = state / "logs/run-id"
    logs.mkdir(parents=True)
    for marker in markers:
        (logs / marker).touch()
    (state / "runs").mkdir()
    (state / "runs/run-id.json").write_text("bad entry")

    with pytest.raises(json.JSONDecodeError):
        daemon_run.DaemonRun(tmp_path)

    sweep.assert_called_once_with("run-id")


def test_reader_start_failure_closes_the_terminal_and_reaps_the_leader(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(daemon_run, "DIMOS", [sys.executable, "-c", "pass"])
    launch = mocker.spy(daemon_run.subprocess, "Popen")
    terminal = mocker.spy(os, "openpty")
    mocker.patch.object(daemon_run.threading.Thread, "start", side_effect=RuntimeError("no reader"))
    with pytest.raises(RuntimeError, match="no reader"):
        daemon_run.TerminalRun(tmp_path)
    assert launch.spy_return.poll() is not None
    with pytest.raises(OSError):
        os.fstat(terminal.spy_return[0])


def test_stop_can_report_escalation_before_the_cli_times_out(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    launch = mocker.patch.object(daemon_run, "run_in_workspace")
    daemon_run.Run(tmp_path).cli("stop")
    assert launch.call_args.kwargs["timeout"] > RUN_SHUTDOWN_TIMEOUT
