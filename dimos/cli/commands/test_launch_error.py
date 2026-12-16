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

from dimos.cli.commands import lifecycle
from dimos.cli.commands.lifecycle import reports_launch_error
from dimos.constants import LAUNCH_ERROR_FILE
from dimos.core.coordination import module_coordinator
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.run_registry import RunEntry
from dimos.hosted import machine
from dimos.protocol.service.system_configurator import base as system_configurator
from dimos.robot.external_blueprints import ExternalBlueprintError
from dimos.robot.get_all_blueprints import get_by_name_or_exit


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


def test_a_system_exit_reports_the_exception_that_caused_it(report: Path) -> None:
    exit_ = SystemExit(1)
    exit_.__cause__ = RuntimeError("Cannot connect to Ollama daemon.")

    _ending_with(exit_)

    assert json.loads(report.read_text()) == {
        "type": "RuntimeError",
        "message": "Cannot connect to Ollama daemon.",
    }


@pytest.mark.parametrize(
    "exit_",
    [typer.Exit(2), typer.Exit(0), SystemExit(1), SystemExit(0), SystemExit()],
    ids=["no cause", "success", "system exit, no cause", "system exit 0", "bare system exit"],
)
def test_an_exit_with_nothing_to_report_writes_nothing(report: Path, exit_: BaseException) -> None:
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


# Each refusal on the launch path that ends in an exit instead of an exception. The exit has
# to carry the exception behind it, or the launcher is told only an exit code.


class _Quiet(Module):
    pass


def test_a_failed_requirement_check_exits_with_its_errors() -> None:
    blueprint = _Quiet.blueprint().requirements(lambda: "no Ollama", lambda: None, lambda: "no GPU")

    with pytest.raises(SystemExit) as refused:
        module_coordinator._check_requirements(blueprint)

    assert refused.value.code == 1
    assert isinstance(refused.value.__cause__, RuntimeError)
    assert str(refused.value.__cause__) == "no Ollama\nno GPU"


def test_declined_system_configuration_exits_with_what_was_declined(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def decline(checks: list[object]) -> None:
        raise SystemExit(1)

    monkeypatch.setattr(system_configurator, "configure_system", decline)

    with pytest.raises(SystemExit) as refused:
        module_coordinator._run_configurators(_Quiet.blueprint())

    assert refused.value.code == 1
    assert isinstance(refused.value.__cause__, RuntimeError)
    assert str(refused.value.__cause__).startswith("Required system configuration was declined: ")


def test_an_external_blueprint_that_does_not_resolve_exits_with_the_lookup_error() -> None:
    with pytest.raises(typer.Exit) as refused:
        get_by_name_or_exit("nosuchpackage.no-such-blueprint")

    assert refused.value.exit_code == 1
    assert isinstance(refused.value.__cause__, ExternalBlueprintError)
    assert "nosuchpackage" in str(refused.value.__cause__)


def test_an_unknown_blueprint_exits_with_its_name() -> None:
    with pytest.raises(typer.Exit) as refused:
        get_by_name_or_exit("no-such-blueprint")

    assert refused.value.exit_code == 1
    assert str(refused.value.__cause__) == "Unknown blueprint or module: no-such-blueprint"


def test_a_config_file_at_the_old_path_exits_with_the_move_instructions(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    old_config = tmp_path / "dimos"
    old_config.write_text("{}")
    monkeypatch.setattr(lifecycle, "CONFIG_DIR", old_config)

    with pytest.raises(typer.Exit) as refused:
        lifecycle._reject_legacy_config()

    assert refused.value.exit_code == 2
    assert str(refused.value.__cause__).startswith(f"config found at old path {old_config}")


def test_a_hosted_run_with_no_host_exits_saying_so(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(machine, "local_host", lambda: None)
    monkeypatch.setattr(global_config, "zenoh_connect", "")

    entry = RunEntry(run_id="hosted-test", pid=0, blueprint="quiet", started_at="", log_dir="")

    with pytest.raises(typer.Exit) as refused:
        lifecycle._run_hosted(_Quiet.blueprint(), entry, {}, {})

    assert refused.value.exit_code == 2
    assert str(refused.value.__cause__) == (
        "no local Host is running: `dimos host start`, or --zenoh-connect"
    )
