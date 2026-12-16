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

import json
from pathlib import Path

import pytest
import typer

from dimos.cli.commands.lifecycle import reports_launch_error
from dimos.constants import LAUNCH_ERROR_FILE


def _ending_with(error: BaseException) -> None:
    @reports_launch_error
    def command() -> None:
        raise error

    with pytest.raises(type(error)):
        command()


@pytest.fixture
def report(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    path = tmp_path / "error.json"
    monkeypatch.setenv(LAUNCH_ERROR_FILE, str(path))
    return path


def test_an_exception_that_escapes_the_command_is_reported(report: Path) -> None:
    _ending_with(ValueError("Blueprint cannot start because there are conflicting streams."))

    assert json.loads(report.read_text()) == {
        "type": "ValueError",
        "message": "Blueprint cannot start because there are conflicting streams.",
    }


def test_an_exit_reports_the_exception_that_caused_it(report: Path) -> None:
    exit_ = typer.Exit(1)
    exit_.__cause__ = ImportError("xArm vendor SDK unavailable")

    _ending_with(exit_)

    assert json.loads(report.read_text()) == {
        "type": "ImportError",
        "message": "xArm vendor SDK unavailable",
    }


@pytest.mark.parametrize("exit_", [typer.Exit(2), typer.Exit(0)], ids=["no cause", "success"])
def test_an_exit_with_nothing_to_report_writes_nothing(report: Path, exit_: typer.Exit) -> None:
    _ending_with(exit_)

    assert not report.exists()


def test_a_command_that_ends_normally_writes_nothing(report: Path) -> None:
    reports_launch_error(lambda: None)()

    assert not report.exists()


def test_nothing_is_written_unless_a_launcher_asked(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv(LAUNCH_ERROR_FILE, raising=False)
    monkeypatch.chdir(tmp_path)

    _ending_with(RuntimeError("no one is listening"))

    assert list(tmp_path.iterdir()) == []
