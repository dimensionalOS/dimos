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
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import TYPE_CHECKING

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main
from dimos.core import log_viewer, run_registry
from dimos.core.coordination.process_lifecycle import process_identity
from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import global_config
from dimos.core.run_registry import RunEntry
from dimos.core.run_state import RunState, WorkerExit, WorkerState
from dimos.utils.testing.domain_process import run_in_workspace

if TYPE_CHECKING:
    from collections.abc import Callable

    from pytest_mock import MockerFixture


# Of another boot, so of no process that runs now.
_OTHER_IDENTITY = "00000000-0000-0000-0000-000000000000:1"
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
        pid_identity=process_identity(pid),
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

    @pytest.fixture()
    def log_dir(self, tmp_path: Path) -> Path:
        # Not the registry folder, where every JSON file is taken for an entry.
        log_dir = tmp_path / "log"
        log_dir.mkdir()
        return log_dir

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

    def test_status_shows_a_process_with_its_identity(self, sleeper):
        proc = sleeper()
        _entry("same-process", proc.pid, pid_identity=process_identity(proc.pid))

        result = CliRunner().invoke(main, ["status"])
        assert "same-process" in result.output

    @pytest.mark.parametrize("args", [["status"], ["status", "--all"]], ids=["one", "all"])
    def test_status_filters_a_pid_that_went_to_another_process(self, sleeper, args: list[str]):
        proc = sleeper()
        _entry("pid-reused", proc.pid, pid_identity=_OTHER_IDENTITY)

        result = CliRunner().invoke(main, args)
        assert result.exit_code == 0
        assert "No running DimOS instance" in result.output
        assert "pid-reused" not in result.output

    @pytest.mark.parametrize("args", [["status"], ["status", "--all"]], ids=["one", "all"])
    def test_status_fails_and_names_a_dead_worker(self, sleeper, log_dir: Path, args: list[str]):
        _entry("dead-worker", sleeper().pid, log_dir=str(log_dir))
        died_at = (datetime.now(timezone.utc) - timedelta(minutes=7, seconds=30)).isoformat()
        RunState(
            workers=[
                WorkerState(id=0, pid=101, modules=["Ticker"]),
                WorkerState(
                    id=1,
                    pid=102,
                    modules=["Faulty", "Other"],
                    exit=WorkerExit(code=-11, signal="SIGSEGV", time=died_at),
                ),
                WorkerState(
                    id=2, pid=103, modules=[], exit=WorkerExit(code=3, signal=None, time=died_at)
                ),
            ]
        ).save(log_dir)

        result = CliRunner().invoke(main, args)

        assert result.exit_code == 1
        assert "dead-worker" in result.output
        dead = [line.strip() for line in result.output.splitlines() if "Dead:" in line]
        assert dead[0].startswith("Dead:      worker 1 (PID 102), SIGSEGV, 7m 3")
        assert dead[0].endswith("s ago, modules: Faulty, Other")
        assert dead[1].startswith("Dead:      worker 2 (PID 103), exit code 3, 7m 3")
        assert dead[1].endswith("s ago, modules: none")
        assert len(dead) == 2

    def test_status_reads_the_state_of_every_fragment_in_the_log_folder(
        self, sleeper, log_dir: Path
    ):
        # A hosted run has its run ID as its domain.
        _entry("hosted-run", sleeper().pid, log_dir=str(log_dir), domain_id="hosted-run")
        died_at = datetime.now(timezone.utc).isoformat()
        RunState(
            host="host-a",
            workers=[
                WorkerState(
                    id=0,
                    pid=101,
                    modules=["left_wrist"],
                    exit=WorkerExit(code=-9, signal="SIGKILL", time=died_at),
                )
            ],
        ).save(log_dir)
        # Written later, and it has a worker with the same ID.
        RunState(host="host-b", workers=[WorkerState(id=0, pid=201, modules=[])]).save(log_dir)

        result = CliRunner().invoke(main, ["--domain-id", "hosted-run", "status"])

        assert result.exit_code == 1
        assert "Workers:   checked only for the fragments that log to this folder" in result.output
        assert "Dead:      worker 0 (PID 101, Host host-a), SIGKILL, " in result.output
        assert result.output.count("Dead:") == 1

    def test_status_succeeds_while_every_worker_runs(self, sleeper, log_dir: Path):
        _entry("healthy", sleeper().pid, log_dir=str(log_dir))
        RunState(workers=[WorkerState(id=0, pid=101, modules=["Ticker"])]).save(log_dir)

        result = CliRunner().invoke(main, ["status"])

        assert result.exit_code == 0
        assert "Dead:" not in result.output
        assert "Workers:" not in result.output

    def test_status_ignores_a_state_file_it_cannot_read(self, sleeper, log_dir: Path):
        _entry("other-version", sleeper().pid, log_dir=str(log_dir))
        (log_dir / "state.json").write_text('{"workers": "many"}')

        result = CliRunner().invoke(main, ["status"])

        assert result.exit_code == 0
        assert "other-version" in result.output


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


class TestStopCLI:
    """Tests for `dimos stop` command."""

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

    @pytest.mark.parametrize("args", [["stop"], ["stop", "--force"]], ids=["term", "kill"])
    def test_stop_leaves_a_pid_that_went_to_another_process(self, sleeper, args: list[str]):
        proc = sleeper()
        _entry("pid-reused", proc.pid, pid_identity=_OTHER_IDENTITY)

        result = CliRunner().invoke(main, args)
        assert result.exit_code == 1
        assert "No running DimOS instance" in result.output
        assert proc.poll() is None

    @pytest.mark.parametrize("year", [2000, 2100])
    def test_stop_leaves_the_process_of_an_entry_without_an_identity(self, sleeper, year: int):
        proc = sleeper()
        entry = _entry(
            "left-behind", proc.pid, pid_identity=None, started_at=f"{year}-01-01T00:00:00+00:00"
        )

        result = CliRunner().invoke(main, ["stop"])
        assert result.exit_code == 1
        assert f"Cannot verify that PID {proc.pid} is run left-behind" in result.output
        assert proc.poll() is None
        assert entry.registry_path.exists()

    def test_stop_fails_when_it_may_not_signal_the_run(self, sleeper, mocker: MockerFixture):
        proc = sleeper()
        entry = _entry("not-ours", proc.pid, pid_identity=process_identity(proc.pid))
        mocker.patch.object(run_registry.os, "kill", side_effect=PermissionError)

        result = CliRunner().invoke(main, ["stop"])
        assert result.exit_code == 1
        assert f"Not permitted to signal PID {proc.pid}" in result.output
        assert entry.registry_path.exists()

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

    def test_force_restart_waits_for_the_old_workers(
        self, sleeper: Callable[[], subprocess.Popen[bytes]], mocker: MockerFixture
    ) -> None:
        proc = sleeper()
        _entry("old-run", proc.pid, original_argv=["dimos", "run", "test"])
        live = mocker.patch(
            "dimos.cli.commands.lifecycle.has_run_processes", side_effect=[True, False]
        )
        launch = mocker.patch.object(os, "execv")

        result = CliRunner().invoke(main, ["restart", "--force"])

        assert result.exit_code == 0
        assert live.call_args_list == [mocker.call("old-run"), mocker.call("old-run")]
        launch.assert_called_once()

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

    def test_restart_reloads_saved_cwd_dotenv_and_preserves_exports(
        self, sleeper, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        install, saved, caller = tmp_path / "install", tmp_path / "saved", tmp_path / "caller"
        for directory in (install, saved, caller):
            directory.mkdir()
        (install / "dimos").symlink_to(Path(__file__).resolve().parents[1])
        (saved / ".env").write_text("N_WORKERS=3\nREPLAY_DB=saved.db\n")
        (caller / ".env").write_text("N_WORKERS=5\nROBOT_MODEL=stale\n")
        state = tmp_path / "state"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", state / "dimos" / "runs")
        domain = default_domain_id(saved)
        _entry(
            "restart-dotenv",
            sleeper().pid,
            cwd=str(saved),
            domain_id=domain,
            original_argv=["dimos", "show-config"],
        )
        env = {
            "HOME": str(tmp_path),
            "PATH": os.environ.get("PATH", ""),
            "PYTHONPATH": os.pathsep.join([str(install), os.environ.get("PYTHONPATH", "")]),
            "XDG_STATE_HOME": str(state),
            "REPLAY_DB": "exported.db",
            "_DIMOS_DOTENV_KEYS": json.dumps(["REPLAY_DB"]),
        }
        cmd = [sys.executable, "-m", "dimos.cli.entry", "--domain-id", domain, "restart", "--force"]
        res = subprocess.run(cmd, cwd=caller, env=env, capture_output=True, text=True, timeout=30)
        assert res.returncode == 0, res.stderr
        out = set(res.stdout.splitlines())
        assert {"n_workers: 3", "robot_model: None", "replay_db: exported.db"} <= out
        assert f"domain_id: {domain}" in out
