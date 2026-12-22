# Copyright 2025-2026 Dimensional Inc.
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

from datetime import datetime, timedelta, timezone
import json
import os
import signal
import subprocess
import sys
import time
from typing import TYPE_CHECKING

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main
from dimos.core import log_viewer, run_registry
from dimos.core.coordination import process_lifecycle
from dimos.core.coordination.process_lifecycle import process_start_id
from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import global_config
from dimos.core.run_registry import RunEntry
from dimos.utils.testing.domain_process import run_in_workspace

if TYPE_CHECKING:
    from collections.abc import Callable
    from pathlib import Path

    from pytest_mock import MockerFixture


_OLDER_RUN_ID = "20261112-100000-aaaa-test"
_NEWER_RUN_ID = "20261112-110000-bbbb-test"


@pytest.fixture(autouse=True)
def _tmp_registry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Redirect registry to a temp dir for test isolation."""
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path)
    yield tmp_path


@pytest.fixture()
def sleeper():
    """Start a sleep subprocess, kill it on teardown."""
    procs: list[subprocess.Popen] = []

    def _make():
        p = subprocess.Popen(["sleep", "300"])
        procs.append(p)
        return p

    yield _make
    for p in procs:
        try:
            p.kill()
        except OSError:
            pass
        try:
            p.wait(timeout=2)
        except Exception:
            pass


def _entry(run_id: str, pid: int, blueprint: str = "test", **kwargs) -> RunEntry:
    defaults = dict(
        process_start_id=process_start_id(pid),
        started_at=datetime.now(timezone.utc).isoformat(),
        log_dir="/tmp/dimos-test",
        cli_args=[blueprint],
        config_overrides={},
    )
    defaults.update(kwargs)
    e = RunEntry(run_id=run_id, pid=pid, blueprint=blueprint, **defaults)
    e.save()
    return e


class TestStatusCLI:
    """Tests for `dimos status` command."""

    def test_status_no_instances(self):
        result = CliRunner().invoke(main, ["status"])
        assert result.exit_code == 0
        assert "No running" in result.output

    def test_status_shows_running_instance(self, sleeper):
        proc = sleeper()
        _entry("status-test-001", proc.pid, blueprint="unitree-go2")

        result = CliRunner().invoke(main, ["status"])
        assert result.exit_code == 0
        assert "status-test-001" in result.output
        assert str(proc.pid) in result.output
        assert "unitree-go2" in result.output

    def test_status_shows_uptime_minutes(self, sleeper):
        proc = sleeper()
        ago = (datetime.now(timezone.utc) - timedelta(minutes=7, seconds=30)).isoformat()
        _entry("uptime-min", proc.pid, started_at=ago)

        result = CliRunner().invoke(main, ["status"])
        assert "7m" in result.output

    def test_status_shows_uptime_hours(self, sleeper):
        proc = sleeper()
        ago = (datetime.now(timezone.utc) - timedelta(hours=3, minutes=22)).isoformat()
        _entry("uptime-hrs", proc.pid, started_at=ago)

        result = CliRunner().invoke(main, ["status"])
        assert "3h 22m" in result.output

    def test_status_shows_log_dir(self, sleeper):
        proc = sleeper()
        _entry("log-dir-test", proc.pid, log_dir="/tmp/custom-logs")

        result = CliRunner().invoke(main, ["status"])
        assert "/tmp/custom-logs" in result.output

    def test_status_shows_blueprint(self, sleeper):
        proc = sleeper()
        _entry("bp-test", proc.pid, blueprint="unitree-g1")

        result = CliRunner().invoke(main, ["status"])
        assert "unitree-g1" in result.output

    def test_status_filters_dead_pids(self):
        _entry("dead-one", pid=2_000_000_000)

        result = CliRunner().invoke(main, ["status"])
        assert "No running" in result.output


class TestLogCLI:
    """Tests for `dimos log` command. A run leaves the registry when it exits."""

    @pytest.fixture(autouse=True)
    def log_dir(self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
        log_dir = tmp_path / "logs"
        monkeypatch.setattr(log_viewer, "LOG_DIR", log_dir)
        # The older run writes last, after the newer run has failed to start.
        for run_id, event, modified_at in [
            (_NEWER_RUN_ID, "from newer", 1_700_000_000),
            (_OLDER_RUN_ID, "from older", 1_700_000_060),
        ]:
            path = log_dir / run_id / "main.jsonl"
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps({"event": event}) + "\n")
            os.utime(path, (modified_at, modified_at))
        yield log_dir

    def test_log_prefers_latest_started_run_over_latest_written_log(self):
        result = CliRunner().invoke(main, ["log"])
        assert result.exit_code == 0
        assert "from newer" in result.output
        assert "from older" not in result.output

    def test_log_run_option_finds_stopped_run(self):
        result = CliRunner().invoke(main, ["log", "-r", _OLDER_RUN_ID])
        assert result.exit_code == 0
        assert "from older" in result.output

    @pytest.mark.parametrize("domain", ["lab", ""], ids=["named", "empty"])
    def test_log_finds_stopped_run_when_only_another_domain_is_live(
        self, domain: str, log_dir: Path
    ) -> None:
        _entry(_NEWER_RUN_ID, os.getpid(), domain_id="other", log_dir=str(log_dir / _NEWER_RUN_ID))

        result = CliRunner().invoke(main, ["--domain-id", domain, "log"])

        assert result.exit_code == 0
        assert "from older" in result.output
        assert "from newer" not in result.output

    def test_log_prefers_running_instance(self, sleeper, log_dir: Path):
        _entry(_OLDER_RUN_ID, sleeper().pid, log_dir=str(log_dir / _OLDER_RUN_ID))

        result = CliRunner().invoke(main, ["log"])
        assert result.exit_code == 0
        assert "from older" in result.output

    def test_log_unknown_run(self):
        result = CliRunner().invoke(main, ["log", "-r", "missing"])
        assert result.exit_code == 1
        assert "No log files found" in result.output

    def test_log_rejects_traversal_and_symlinks(self, tmp_path: Path, log_dir: Path):
        outside = tmp_path / "outside"
        outside.mkdir()
        (outside / "main.jsonl").write_text(json.dumps({"event": "leaked"}) + "\n")
        (log_dir / "99999999-100000-symd").symlink_to(outside)
        (log_dir / "99999999-100001-symf").mkdir()
        (log_dir / "99999999-100001-symf" / "main.jsonl").symlink_to(outside / "main.jsonl")

        default = CliRunner().invoke(main, ["log"])
        assert default.exit_code == 0 and "from newer" in default.output

        _entry(
            "20261112-120000-regsym",
            os.getpid(),
            domain_id="sym",
            log_dir=str(log_dir / "99999999-100001-symf"),
        )
        for args in (
            ["log", "-r", f"{_NEWER_RUN_ID}/../{_OLDER_RUN_ID}"],
            ["log", "-r", "99999999-100000-symd"],
            ["log", "-r", "99999999-100001-symf"],
            ["log", "-r", "20261112-120000-regsym"],
            ["--domain-id", "sym", "log"],
        ):
            result = CliRunner().invoke(main, args)
            assert result.exit_code == 1, args
            assert "leaked" not in result.output and "from older" not in result.output


class TestStopCLI:
    """Tests for `dimos stop` command."""

    def test_invalid_start_id_never_redirects_a_command_to_an_older_run(
        self, mocker: MockerFixture
    ) -> None:
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)
        mocker.patch.object(
            process_lifecycle, "process_start_id", side_effect=lambda pid: f"boot:{pid}:10"
        )
        stop = mocker.patch("dimos.cli.commands.lifecycle.stop_entry")
        _entry("older", 22, domain_id="lab", process_start_id="boot:22:10")
        recent = _entry("recent", 11, domain_id="lab", process_start_id="boot:11:bad")
        assert run_registry.is_live_run(recent) is None
        for command in ("status", "stop", "restart"):
            result = CliRunner().invoke(main, ["--domain-id", "lab", command])
            assert result.exit_code == 1
            assert "Cannot verify registration recent" in result.output
        stop.assert_not_called()

    def test_legacy_entry_cannot_authorize_a_forced_stop(self, mocker: MockerFixture) -> None:
        signals = mocker.Mock(spec=["getpid", "kill"], getpid=lambda: 77)
        mocker.patch.object(run_registry, "os", signals)
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)
        entry = _entry("legacy", 11, process_start_id=None)
        assert not run_registry.stop_entry(entry, force=True)[1]
        signals.kill.assert_not_called()
        assert entry.still_registered()

    def test_timeout_after_run_unregisters_rechecks_the_original_identity(
        self, mocker: MockerFixture
    ) -> None:
        signals = mocker.Mock(spec=["getpid", "kill"], getpid=lambda: 77)
        mocker.patch.object(run_registry, "os", signals)
        mocker.patch.object(run_registry, "RUN_SHUTDOWN_TIMEOUT", 0)
        mocker.patch.object(
            run_registry, "is_pid_alive", side_effect=lambda pid: signals.kill.call_count < 2
        )
        identity = mocker.patch.object(
            process_lifecycle, "process_start_id", return_value="boot:11:10"
        )
        entry = _entry("demo", 11, process_start_id="boot:11:10")
        signals.kill.side_effect = lambda pid, sig: entry.remove()

        assert run_registry.stop_entry(entry)[1]
        assert signals.kill.call_args_list == [
            mocker.call(11, signal.SIGTERM),
            mocker.call(11, signal.SIGKILL),
        ]

        entry.save()
        signals.kill.reset_mock()
        identity.side_effect = ["boot:11:10", "boot:11:11"]
        assert not run_registry.stop_entry(entry)[1]
        signals.kill.assert_called_once_with(11, signal.SIGTERM)

    def test_stop_cleanup_preserves_a_replacement_registration(self, mocker: MockerFixture) -> None:
        signals = mocker.Mock(spec=["getpid", "kill"], getpid=lambda: 77)
        mocker.patch.object(run_registry, "os", signals)
        mocker.patch.object(
            run_registry, "is_pid_alive", side_effect=lambda pid: not signals.kill.called
        )
        mocker.patch.object(process_lifecycle, "process_start_id", return_value="boot:11:10")
        entry = _entry("demo", 11, process_start_id="boot:11:10")
        replacement = RunEntry("demo", 22, "new", "T1", "/tmp/new", process_start_id="boot:22:20")
        signals.kill.side_effect = lambda pid, sig: replacement.save()
        assert run_registry.stop_entry(entry)[1]
        assert replacement.still_registered()

    def test_grouped_domain_stops_only_the_requested_run(
        self,
        sleeper: Callable[[], subprocess.Popen[bytes]],
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
    ) -> None:
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "state" / "dimos" / "runs")
        selected, sibling = sleeper(), sleeper()
        _entry("alpha-run", selected.pid, domain_id="alpha")
        _entry("default-run", sibling.pid, domain_id=default_domain_id(tmp_path))

        result = run_in_workspace(
            [sys.executable, "-m", "dimos.cli.dimos", "stop", "--force"],
            cwd=tmp_path,
            env={"G__DOMAIN_ID": "alpha"},
        )

        assert result.returncode == 0, result.stdout
        assert selected.wait(timeout=5) == -signal.SIGKILL
        assert sibling.poll() is None

    def test_stop_no_instances(self):
        result = CliRunner().invoke(main, ["stop"])
        assert result.exit_code == 1

    def test_stop_default_most_recent(self, sleeper):
        proc = sleeper()
        entry = _entry("stop-default", proc.pid)

        result = CliRunner().invoke(main, ["stop"])
        assert result.exit_code == 0
        assert "Stopping" in result.output
        assert "stop-default" in result.output
        # Poll for registry cleanup
        for _ in range(30):
            if not entry.registry_path.exists():
                break
            time.sleep(0.1)
        assert not entry.registry_path.exists()

    def test_stop_force_sends_sigkill(self, sleeper):
        proc = sleeper()
        _entry("force-kill", proc.pid)

        result = CliRunner().invoke(main, ["stop", "--force"])
        assert result.exit_code == 0
        assert "SIGKILL" in result.output
        for _ in range(30):
            if proc.poll() is not None:
                break
            time.sleep(0.1)
        assert proc.poll() is not None

    def test_stop_sigterm_kills_process(self, sleeper):
        """Verify SIGTERM actually terminates the target process."""
        proc = sleeper()
        _entry("sigterm-verify", proc.pid)

        result = CliRunner().invoke(main, ["stop"])
        assert "SIGTERM" in result.output
        for _ in range(100):  # up to 10s
            if proc.poll() is not None:
                break
            time.sleep(0.1)
        assert proc.poll() is not None, "Process should be dead after SIGTERM"


class TestRestartCLI:
    """Tests for `dimos restart` command."""

    def test_hosted_restart_does_not_export_the_old_run_domain(
        self,
        sleeper: Callable[[], subprocess.Popen[bytes]],
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        mocker: MockerFixture,
    ) -> None:
        monkeypatch.chdir(tmp_path)
        monkeypatch.setattr(os, "environ", {})
        global_config.model_fields_set.discard("domain_id")
        proc = sleeper()
        _entry(
            _OLDER_RUN_ID,
            proc.pid,
            cwd=str(tmp_path),
            domain_id=_OLDER_RUN_ID,
            original_argv=["dimos", "run", "test"],
        )
        execute = mocker.patch.object(os, "execv")

        result = CliRunner().invoke(main, ["restart"])

        assert result.exit_code == 0, result.output
        assert proc.wait(timeout=10) == -signal.SIGTERM
        assert execute.call_args.args[1][-2:] == ["run", "test"]
        assert "DIMOS_DOMAIN_ID" not in os.environ

    def test_restart_missing_domain_leaves_sibling_running(
        self, sleeper: Callable[[], subprocess.Popen[bytes]], monkeypatch: pytest.MonkeyPatch
    ) -> None:
        proc = sleeper()
        entry = _entry(
            "sibling-run", proc.pid, domain_id="sibling", original_argv=["dimos", "run", "test"]
        )
        monkeypatch.setattr(os, "execv", lambda *_: pytest.fail("must not relaunch a sibling"))

        result = CliRunner().invoke(main, ["--domain-id", "missing", "restart"])

        assert result.exit_code == 1
        assert "No running DimOS instance to restart in domain 'missing'" in result.output
        assert "sibling-run" in result.output
        assert proc.poll() is None
        assert entry.registry_path.exists()

    @pytest.mark.parametrize("console_script", [True, False], ids=["console-script", "module"])
    def test_restart_runs_the_stored_arguments_on_this_python(
        self, sleeper, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, console_script: bool
    ):
        proc = sleeper()
        # Started from an install that has since been replaced by one in another folder.
        stored = ["/opt/dimos/old/bin/dimos", "--replay", "run", "test", "--daemon"]
        _entry("restart-test", proc.pid, original_argv=stored)
        script = tmp_path / "bin" / "dimos"
        script.parent.mkdir()
        script.touch()
        monkeypatch.setattr(sys, "argv", [str(script) if console_script else "entry.py", "restart"])
        executed: list[tuple[str, list[str]]] = []
        monkeypatch.setattr(os, "execv", lambda path, argv: executed.append((path, argv)))

        result = CliRunner().invoke(main, ["restart"])

        assert result.exit_code == 0
        launcher = [str(script)] if console_script else ["-m", "dimos.cli.entry"]
        command = [sys.executable, *launcher, *stored[1:]]
        assert executed == [(sys.executable, command)]
        assert proc.wait(timeout=10) is not None

    def test_restart_without_stored_arguments_leaves_the_run_alone(
        self, sleeper, monkeypatch: pytest.MonkeyPatch
    ):
        proc = sleeper()
        entry = _entry("restart-no-argv", proc.pid)
        monkeypatch.setattr(os, "execv", lambda path, argv: pytest.fail("must not relaunch"))

        result = CliRunner().invoke(main, ["restart"])

        assert result.exit_code == 1
        assert "missing original command" in result.output
        assert proc.poll() is None
        assert entry.registry_path.exists()
