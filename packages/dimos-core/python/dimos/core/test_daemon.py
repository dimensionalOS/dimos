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

from collections.abc import Callable
from dataclasses import asdict
import json
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import sys
import threading
import time
from unittest import mock
import uuid

import psutil
import pytest
from pytest_mock import MockerFixture

from dimos.core import run_registry
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.coordination.process_lifecycle import (
    DIMOS_RUN_ID_ENV,
    kill_run_processes,
    process_identity,
)
from dimos.core.daemon import (
    fork_daemon,
    install_signal_handlers,
    read_daemon_status,
    run_coordinator,
    write_daemon_status,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.run_registry import (
    ProcessState,
    RunEntry,
    blueprint_from_run_id,
    cleanup_stale,
    generate_run_id,
    list_runs,
    stop_entry,
)
from dimos.utils.testing.waiting import wait_until


@pytest.fixture()
def tmp_registry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Redirect the registry to a temp dir for test isolation."""
    monkeypatch.setattr("dimos.core.run_registry.REGISTRY_DIR", tmp_path)
    return tmp_path


# Of another boot, so of no process that runs now.
_OTHER_IDENTITY = "00000000-0000-0000-0000-000000000000:1"


def _make_entry(
    run_id: str = "20260306-120000-test",
    pid: int | None = None,
    config_overrides: dict[str, object] | None = None,
    original_argv: list[str] | None = None,
    pid_identity: str | None = None,
    started_at: str = "2026-03-06T12:00:00Z",
) -> RunEntry:
    return RunEntry(
        run_id=run_id,
        pid=pid if pid is not None else os.getpid(),
        blueprint="test",
        started_at=started_at,
        log_dir="/tmp/test-logs",
        cli_args=["test"],
        config_overrides=config_overrides or {},
        original_argv=original_argv or [],
        pid_identity=pid_identity,
    )


class TestRunEntryCRUD:
    """test_run_entry_save_load_remove — full CRUD cycle."""

    def test_run_entry_save_load_remove(self, tmp_registry: Path):
        entry = _make_entry()
        entry.save()

        loaded = RunEntry.load(entry.registry_path)
        assert loaded.run_id == entry.run_id
        assert loaded.pid == entry.pid
        assert loaded.blueprint == entry.blueprint

        entry.remove()
        assert not entry.registry_path.exists()

    def test_scoped_secrets_are_not_persisted(self, tmp_registry: Path) -> None:
        entry = _make_entry(
            config_overrides={
                "go2connection": {"aes_128_key": "private-aes", "replay_exit": True},
                "typesafenavigationagent.api-key": "private-api",
                "relaybridgemodule": {"relay_key": "private-relay", "robot_id": "test-robot"},
            },
            original_argv=[
                "dimos",
                "run",
                "unitree-go2",
                "--go2connection.aes-128-key",
                "private-aes",
                "--typesafenavigationagent.api-key=private-api",
                "--relaybridgemodule.relay-key=private-relay",
                "--go2connection.replay-exit",
            ],
        )
        entry.save()
        loaded = RunEntry.load(entry.registry_path)

        assert loaded.config_overrides == {
            "go2connection": {"replay_exit": True},
            "relaybridgemodule": {"robot_id": "test-robot"},
        }
        assert loaded.original_argv == [
            "dimos",
            "run",
            "unitree-go2",
            "--go2connection.replay-exit",
        ]
        assert "private-" not in entry.registry_path.read_text()

    def test_save_creates_directory(self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
        nested = tmp_path / "a" / "b" / "c"
        monkeypatch.setattr("dimos.core.run_registry.REGISTRY_DIR", nested)
        entry = _make_entry()
        entry.save()
        assert entry.registry_path.exists()

    def test_a_reader_never_sees_an_entry_half_saved(self, tmp_registry: Path) -> None:
        entry = _make_entry()
        entry.save()
        done = threading.Event()
        listed: list[int] = []

        def read() -> None:
            while not done.is_set():
                listed.append(len(list_runs(alive_only=True)))

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        try:
            for _ in range(2000):
                entry.save()
        finally:
            done.set()
            reader.join(timeout=10)
        # list_runs deletes an entry it can't parse, so one read half written would be gone for good
        assert set(listed) == {1}
        assert [path.name for path in tmp_registry.iterdir()] == [entry.registry_path.name]

    def test_remove_idempotent(self, tmp_registry: Path):
        entry = _make_entry()
        entry.remove()  # file doesn't exist — should not raise
        entry.save()
        entry.remove()
        entry.remove()  # already gone — still fine

    def test_secrets_are_not_persisted_in_restart_metadata(self, tmp_registry: Path) -> None:
        secrets = {
            "relay_key": "relay-key-0123456789abcdef",
            "dimos_api_key": "api-key-0123456789abcdef",
            "unitree_aes_128_key": "aes-key-0123456789abcdef",
        }
        entry = _make_entry(
            config_overrides={"viewer": "none", **secrets},
            original_argv=[
                "dimos",
                "--relay-key",
                secrets["relay_key"],
                "run",
                "unitree-go2",
                f"--g.dimos-api-key={secrets['dimos_api_key']}",
                "--unitree-aes-128-key",
                secrets["unitree_aes_128_key"],
                "--g.relay-key=another-relay-key-0123456789abcdef",
                "--viewer",
                "none",
            ],
        )

        entry.save()

        assert entry.config_overrides == {"viewer": "none"}
        assert entry.original_argv == ["dimos", "run", "unitree-go2", "--viewer", "none"]
        persisted = entry.registry_path.read_text()
        for secret in (*secrets.values(), "another-relay-key-0123456789abcdef"):
            assert secret not in persisted
        loaded = RunEntry.load(entry.registry_path)
        assert loaded.config_overrides == {"viewer": "none"}
        assert loaded.original_argv == ["dimos", "run", "unitree-go2", "--viewer", "none"]


class TestProcessState:
    """What an entry says about the process at its PID."""

    def test_the_process_with_the_identity_is_running(self):
        entry = _make_entry(pid_identity=process_identity(os.getpid()))
        assert entry.process_state() is ProcessState.RUNNING

    def test_no_process_is_gone(self):
        assert _make_entry(pid=2_000_000_000).process_state() is ProcessState.GONE

    def test_another_identity_is_gone(self):
        assert _make_entry(pid_identity=_OTHER_IDENTITY).process_state() is ProcessState.GONE

    def test_an_identity_that_cannot_be_read_is_unverified(self, mocker):
        entry = _make_entry(pid_identity=process_identity(os.getpid()))
        mocker.patch.object(run_registry, "process_identity", return_value=None)

        assert entry.process_state() is ProcessState.UNVERIFIED
        assert entry.is_alive()

    def test_a_process_that_ends_during_the_check_is_gone(self, mocker):
        entry = _make_entry(pid_identity=process_identity(os.getpid()))
        mocker.patch.object(run_registry, "process_identity", return_value=None)
        mocker.patch.object(run_registry, "is_pid_alive", side_effect=[True, False])

        assert entry.process_state() is ProcessState.GONE

    @pytest.mark.parametrize(
        "started_at", ["2000-01-01T00:00:00+00:00", "2100-01-01T00:00:00+00:00", "not a time"]
    )
    def test_without_an_identity_a_live_process_is_unverified(self, started_at):
        entry = _make_entry(started_at=started_at)

        assert entry.process_state() is ProcessState.UNVERIFIED
        assert entry.is_alive()


class TestGenerateRunId:
    """test_generate_run_id_format — timestamp + sanitized blueprint name."""

    def test_generate_run_id_format(self):
        rid = generate_run_id("unitree-go2")
        # Pattern: YYYYMMDD-HHMMSS-<4 hex>-<name>
        assert re.match(r"^\d{8}-\d{6}-[0-9a-f]{4}-unitree-go2$", rid), f"unexpected format: {rid}"

    def test_same_second_runs_differ(self):
        assert generate_run_id("unitree-go2") != generate_run_id("unitree-go2")

    def test_blueprint_round_trips(self):
        assert blueprint_from_run_id(generate_run_id("unitree-go2")) == "unitree-go2"
        assert blueprint_from_run_id("20260830-155733-unitree-go2") == "unitree-go2"
        assert blueprint_from_run_id("20260830-155733-a3f1-nav-cafe") == "nav-cafe"
        assert blueprint_from_run_id("downloads") is None

    def test_sanitizes_slashes(self):
        rid = generate_run_id("path/to/bp")
        assert "/" not in rid

    def test_sanitizes_spaces(self):
        rid = generate_run_id("my blueprint")
        assert " " not in rid


class TestCleanupStale:
    """Stale PID cleanup tests."""

    def test_cleanup_stale_removes_dead_pids(self, tmp_registry: Path):
        # PID 2_000_000_000 is almost certainly not alive
        entry = _make_entry(pid=2_000_000_000)
        entry.save()
        assert entry.registry_path.exists()

        removed = cleanup_stale()
        assert removed == 1
        assert not entry.registry_path.exists()

    def test_cleanup_stale_lets_a_worker_of_the_dead_run_stop_its_modules(
        self, tmp_registry: Path, tmp_path: Path
    ):
        entry = _make_entry(pid=2_000_000_000)
        entry.save()
        stopped = tmp_path / "stopped"
        # Stands in for a worker whose module takes 3 s to stop.
        code = (
            "import pathlib, signal, sys, time\n"
            "def stop(*_):\n"
            "    time.sleep(3)\n"
            "    pathlib.Path(sys.argv[1]).touch()\n"
            "    sys.exit(0)\n"
            "signal.signal(signal.SIGTERM, stop)\n"
            "print('ready', flush=True)\n"
            "time.sleep(60)\n"
        )
        with subprocess.Popen(
            [sys.executable, "-c", code, str(stopped)],
            env=os.environ | {DIMOS_RUN_ID_ENV: entry.run_id},
            stdout=subprocess.PIPE,
        ) as worker:
            try:
                assert worker.stdout is not None
                assert worker.stdout.readline() == b"ready\n"

                assert cleanup_stale() == 1

                assert stopped.exists()
            finally:
                worker.kill()

    def test_cleanup_stale_keeps_alive_pids(self, tmp_registry: Path):
        # Our own PID is alive
        entry = _make_entry(pid=os.getpid())
        entry.save()

        removed = cleanup_stale()
        assert removed == 0
        assert entry.registry_path.exists()

    def test_cleanup_stale_keeps_a_process_with_its_identity(self, tmp_registry: Path):
        entry = _make_entry(pid=os.getpid(), pid_identity=process_identity(os.getpid()))
        entry.save()

        assert cleanup_stale() == 0
        assert entry.registry_path.exists()

    def test_cleanup_stale_removes_a_pid_that_went_to_another_process(self, tmp_registry: Path):
        entry = _make_entry(pid=os.getpid(), pid_identity=_OTHER_IDENTITY)
        entry.save()

        assert cleanup_stale() == 1
        assert not entry.registry_path.exists()

    @pytest.mark.parametrize("unverified", ["no identity read", "younger process"])
    def test_cleanup_stale_keeps_and_does_not_sweep_an_unverified_run(
        self, tmp_registry: Path, mocker, unverified
    ):
        run_id = f"test-{uuid.uuid4().hex[:12]}"
        if unverified == "no identity read":
            entry = _make_entry(run_id=run_id, pid_identity=process_identity(os.getpid()))
            mocker.patch.object(run_registry, "process_identity", return_value=None)
        else:
            entry = _make_entry(run_id=run_id, started_at="2000-01-01T00:00:00+00:00")
        entry.save()
        with subprocess.Popen(
            ["sleep", "300"], env=os.environ | {DIMOS_RUN_ID_ENV: run_id}
        ) as worker:
            try:
                assert cleanup_stale() == 0
                assert [run.run_id for run in list_runs(alive_only=True)] == [run_id]
                assert entry.registry_path.exists()
                assert worker.poll() is None
            finally:
                worker.kill()

    @pytest.mark.parametrize(
        "field, value",
        [("pid", "12"), ("pid", -1), ("pid", 0), ("pid", True), ("pid", 1.5), ("pid_identity", 7)],
    )
    def test_an_entry_with_a_bad_value_is_skipped_and_then_removed(
        self, tmp_registry: Path, field, value
    ):
        entry = _make_entry()
        entry.registry_path.write_text(json.dumps(asdict(entry) | {field: value}))

        assert list_runs(alive_only=True) == []
        assert entry.registry_path.exists()

        assert cleanup_stale() == 1
        assert not entry.registry_path.exists()

    def test_listing_leaves_a_dead_entry_for_the_sweep(self, tmp_registry: Path):
        entry = _make_entry(run_id=f"test-{uuid.uuid4().hex[:12]}", pid=2_000_000_000)
        entry.save()
        with subprocess.Popen(
            ["sleep", "300"], env=os.environ | {DIMOS_RUN_ID_ENV: entry.run_id}
        ) as leftover:
            try:
                assert list_runs(alive_only=True) == []
                assert entry.registry_path.exists()
                assert leftover.poll() is None

                assert cleanup_stale() == 1
                # The sweep collects the exit status, so only that it ended is known here.
                leftover.wait(timeout=5)
                assert not entry.registry_path.exists()
            finally:
                leftover.kill()

    def test_listing_leaves_a_corrupt_file(self, tmp_registry: Path):
        bad = tmp_registry / "corrupt.json"
        bad.write_text("not json{{{")

        assert list_runs(alive_only=True) == []
        assert bad.exists()

    def test_cleanup_corrupt_file(self, tmp_registry: Path):
        bad = tmp_registry / "corrupt.json"
        bad.write_text("not json{{{")
        removed = cleanup_stale()
        assert removed == 1
        assert not bad.exists()


def _mock_coordinator(manager_health: list[bool] | None = None) -> ModuleCoordinator:
    """Create a ModuleCoordinator with mocked managers and controllable health."""
    coord = mock.MagicMock(spec=ModuleCoordinator)
    # Bind the real health_check method so it runs actual logic
    coord.health_check = ModuleCoordinator.health_check.__get__(coord)
    if manager_health is not None:
        managers: dict[str, mock.MagicMock] = {}
        for i, healthy in enumerate(manager_health):
            m = mock.MagicMock()
            m.health_check.return_value = healthy
            managers[str(i)] = m
        coord._managers = managers
    else:
        coord._managers = {}
    return coord


class TestHealthCheck:
    """health_check delegates to managers and returns all() of their results."""

    def test_all_healthy(self):
        coord = _mock_coordinator([True, True])
        assert coord.health_check() is True

    def test_one_unhealthy(self):
        coord = _mock_coordinator([True, False])
        assert coord.health_check() is False

    def test_no_managers(self):
        coord = _mock_coordinator([])
        # all([]) is True — no managers means nothing to fail
        assert coord.health_check() is True

    def test_all_unhealthy(self):
        coord = _mock_coordinator([False, False])
        assert coord.health_check() is False


class TestForkDaemon:
    """Launcher-side fork_daemon behavior and the status pipe protocol."""

    def test_launcher_gets_pgid_and_readable_pipe(self, tmp_path: Path):
        log_dir = tmp_path / "nested" / "logs"

        # We can't actually double-fork in tests (the child's setsid would
        # detach the pytest worker), so exercise only the launcher path.
        with (
            mock.patch("os.fork", return_value=12345),
            mock.patch("os.waitpid") as waitpid,
        ):
            daemon_pgid, read_fd = fork_daemon(log_dir)

        assert log_dir.exists()
        assert daemon_pgid == 12345
        waitpid.assert_called_once_with(12345, 0)
        # The write end is closed in the launcher, so the pipe reports EOF.
        assert read_daemon_status(read_fd) is None

    def test_status_roundtrip(self):
        read_fd, write_fd = os.pipe()
        write_daemon_status(write_fd, {"ok": True, "n_modules": 3})
        os.close(write_fd)
        assert read_daemon_status(read_fd) == {"ok": True, "n_modules": 3}

    def test_status_error_roundtrip(self):
        read_fd, write_fd = os.pipe()
        write_daemon_status(write_fd, {"ok": False, "error": "boom"})
        os.close(write_fd)
        assert read_daemon_status(read_fd) == {"ok": False, "error": "boom"}

    def test_status_garbage_is_none(self):
        read_fd, write_fd = os.pipe()
        os.write(write_fd, b"not json\n")
        os.close(write_fd)
        assert read_daemon_status(read_fd) is None

    def test_write_tolerates_closed_reader(self):
        read_fd, write_fd = os.pipe()
        os.close(read_fd)
        # os.write raises BrokenPipeError (SIGPIPE is ignored in Python);
        # write_daemon_status must swallow it.
        write_daemon_status(write_fd, {"ok": True})
        os.close(write_fd)

    def test_print_goes_to_the_run_folder_after_detach(self, tmp_path):
        code = (
            "import sys\n"
            "from dimos.core.daemon import detach_stdio\n"
            "detach_stdio()\n"
            "print('after detach')\n"
            "assert sys.stdin.read() == ''\n"
        )
        result = subprocess.run(
            [sys.executable, "-c", code],
            env=os.environ | {"DIMOS_RUN_LOG_DIR": str(tmp_path)},
            capture_output=True,
            timeout=60,
        )
        assert (result.returncode, result.stdout, result.stderr) == (0, b"", b"")
        path = tmp_path / "stdio-coordinator.log"
        wait_until(lambda: path.read_text() == "after detach\n", timeout=5.0)


class TestSignalHandler:
    """Signal callbacks request shutdown without running cleanup reentrantly."""

    def test_signal_handler_requests_shutdown(self, mocker):
        coord = mocker.Mock()
        register = mocker.patch("signal.signal")
        mocker.patch("signal.getsignal", return_value=signal.SIG_DFL)
        install_signal_handlers("run-1", coord)
        handler = register.call_args_list[0].args[1]

        handler(signal.SIGTERM, None)

        coord.shutdown.assert_called_once_with()
        coord.stop.assert_not_called()
        assert [call.args[0] for call in register.call_args_list] == [
            signal.SIGTERM,
            signal.SIGINT,
            signal.SIGHUP,
        ]

    def test_foreground_preserves_sigint_handler(self, mocker):
        coord = mocker.Mock()
        register = mocker.patch("signal.signal")
        mocker.patch("signal.getsignal", return_value=signal.SIG_DFL)

        install_signal_handlers("run-1", coord, sigint=False)

        assert [call.args[0] for call in register.call_args_list] == [signal.SIGTERM, signal.SIGHUP]

    def test_hangup_stays_ignored_under_nohup(self, mocker):
        register = mocker.patch("signal.signal")
        mocker.patch("signal.getsignal", return_value=signal.SIG_IGN)

        install_signal_handlers("run-1", mocker.Mock())

        assert [call.args[0] for call in register.call_args_list] == [signal.SIGTERM, signal.SIGINT]

    def test_hangup_leaves_the_terminal_before_the_shutdown(self, mocker):
        steps = mocker.Mock()
        mocker.patch("dimos.core.daemon.detach_stdio", steps.detach_stdio)
        register = mocker.patch("signal.signal")
        mocker.patch("signal.getsignal", return_value=signal.SIG_DFL)
        received = install_signal_handlers("run-1", steps.coordinator)
        handler = register.call_args_list[-1].args[1]

        handler(signal.SIGHUP, None)

        assert received == {signal.SIGHUP}
        # Nothing here waits for a worker. Each is told with its shutdown request.
        assert steps.mock_calls == [
            mocker.call.detach_stdio(or_devnull=True),
            mocker.call.coordinator.shutdown(),
        ]
        # One more hangup does nothing.
        assert register.call_args_list[-1].args == (signal.SIGHUP, signal.SIG_IGN)


@pytest.mark.parametrize("shutdown", ["SIGTERM", "SIGINT", "SIGHUP", "rpc"])
def test_coordinator_shutdown_exits_cleanly_and_stops_modules_once(tmp_path, shutdown):
    run_id = f"shutdown-test-{uuid.uuid4().hex}"
    stop_file = tmp_path / "stops"
    ready_file = tmp_path / "ready"
    code = """
import os
from pathlib import Path
import signal
import sys
import time

from dimos.core.coordination._test_module import StopCountingModule
from dimos.core.daemon import run_coordinator

stop_file, ready_file, run_id, shutdown = sys.argv[1:]
# The tests may themselves run under nohup.
signal.signal(signal.SIGHUP, signal.SIG_DFL)
blueprint = StopCountingModule.blueprint(stop_file=stop_file).global_config(
    n_workers=2, viewer="none",
)
coordinators = []

def ready(coordinator):
    coordinators.append(coordinator)
    Path(ready_file).write_text(str(time.monotonic()))
    if shutdown == "rpc":
        coordinator.shutdown()
    else:
        os.kill(os.getpid(), getattr(signal, shutdown))
        os.kill(os.getpid(), getattr(signal, shutdown))

run_coordinator(blueprint, None, run_id=run_id, log_dir=Path(stop_file).parent, on_ready=ready)
coordinators[0].stop()
"""
    try:
        result = subprocess.run(
            [sys.executable, "-c", code, str(stop_file), str(ready_file), run_id, shutdown],
            env={key: value for key, value in os.environ.items() if key != "DIMOS_RUN_LOG_DIR"},
            capture_output=True,
            text=True,
            timeout=20,
        )
        assert result.returncode == 0, result.stdout + result.stderr
        assert time.monotonic() - float(ready_file.read_text()) < 5
        assert "Traceback" not in result.stderr, result.stderr
        assert stop_file.read_text().splitlines() == ["stop"]
    finally:
        kill_run_processes(run_id)


class TestStatusCommand:
    """Tests for `dimos status` CLI command."""

    def test_status_no_instances(self, tmp_path, monkeypatch):
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
        entries = list_runs(alive_only=True)
        assert entries == []

    def test_status_shows_alive_instance(self, tmp_path, monkeypatch):
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)

        entry = RunEntry(
            run_id="20260306-120000-test",
            pid=os.getpid(),  # our own PID — alive
            blueprint="test",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["test"],
            config_overrides={},
        )
        entry.save()

        entries = list_runs(alive_only=True)
        assert len(entries) == 1
        assert entries[0].run_id == "20260306-120000-test"
        assert entries[0].pid == os.getpid()

    def test_status_filters_dead(self, tmp_path, monkeypatch):
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)

        entry = RunEntry(
            run_id="20260306-120000-dead",
            pid=99999999,  # fake PID, not alive
            blueprint="dead",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["dead"],
            config_overrides={},
        )
        entry.save()

        entries = list_runs(alive_only=True)
        assert len(entries) == 0


class TestStopCommand:
    """Tests for `dimos stop` CLI command."""

    @pytest.fixture
    def clock(self, mocker):
        clock = mocker.Mock(spec=time)
        clock.monotonic.return_value = 0.0

        def sleep(seconds):
            clock.monotonic.return_value += seconds

        clock.sleep.side_effect = sleep
        mocker.patch.object(run_registry, "time", clock)
        return clock

    @pytest.fixture
    def entry(self, tmp_registry, mocker):
        """The entry of a process that only the registry sees. A test says when it is alive."""
        mocker.patch.object(run_registry, "process_identity", return_value="made-up")
        entry = _make_entry(pid=12345, pid_identity="made-up")
        entry.save()
        return entry

    @pytest.mark.parametrize("cleanup_seconds", [0.0, 6.5, 22.0, 45.0])
    def test_stop_waits_for_cleanup(self, entry, mocker, clock, cleanup_seconds):
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(
            run_registry,
            "is_pid_alive",
            side_effect=lambda pid: not kill.called or clock.monotonic() < cleanup_seconds,
        )

        assert stop_entry(entry) == ("Stopped with SIGTERM", True)

        kill.assert_called_once_with(entry.pid, signal.SIGTERM)
        assert not entry.registry_path.exists()

    def test_force_stop_skips_cleanup_wait(self, entry, mocker, clock):
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)

        assert stop_entry(entry, force=True) == ("Stopped with SIGKILL", True)

        kill.assert_called_once_with(entry.pid, signal.SIGKILL)
        clock.sleep.assert_not_called()
        assert not entry.registry_path.exists()

    @pytest.mark.parametrize("force", [False, True])
    def test_stop_never_signals_a_pid_that_went_to_another_process(
        self, tmp_registry, mocker, force
    ):
        entry = _make_entry(pid=os.getpid(), pid_identity=_OTHER_IDENTITY)
        entry.save()
        kill = mocker.patch.object(run_registry.os, "kill")

        assert stop_entry(entry, force=force) == ("Process already dead, cleaning registry", True)

        kill.assert_not_called()
        assert not entry.registry_path.exists()

    def test_stop_stops_waiting_when_the_pid_goes_to_another_process(
        self, tmp_registry, mocker, clock
    ):
        entry = _make_entry(pid=os.getpid(), pid_identity=process_identity(os.getpid()))
        entry.save()
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(
            run_registry,
            "process_identity",
            side_effect=lambda pid: _OTHER_IDENTITY if kill.called else entry.pid_identity,
        )

        assert stop_entry(entry) == ("Stopped with SIGTERM", True)

        kill.assert_called_once_with(entry.pid, signal.SIGTERM)
        clock.sleep.assert_not_called()

    @pytest.mark.parametrize("force", [False, True])
    @pytest.mark.parametrize("unverified", ["no identity read", "younger process"])
    def test_stop_never_signals_a_process_it_cannot_verify(
        self, tmp_registry, mocker, force, unverified
    ):
        if unverified == "no identity read":
            entry = _make_entry(pid_identity=process_identity(os.getpid()))
            mocker.patch.object(run_registry, "process_identity", return_value=None)
        else:
            entry = _make_entry(started_at="2000-01-01T00:00:00+00:00")
        entry.save()
        kill = mocker.patch.object(run_registry.os, "kill")

        message, stopped = stop_entry(entry, force=force)

        assert not stopped
        assert f"Cannot verify that PID {entry.pid} is run {entry.run_id}" in message
        kill.assert_not_called()
        assert entry.registry_path.exists()

    def test_stop_does_not_escalate_on_a_process_it_can_no_longer_verify(
        self, entry, mocker, clock
    ):
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)
        mocker.patch.object(
            run_registry,
            "process_identity",
            side_effect=lambda pid: None if kill.called else entry.pid_identity,
        )

        message, stopped = stop_entry(entry)

        assert not stopped
        assert "Cannot verify" in message
        kill.assert_called_once_with(entry.pid, signal.SIGTERM)
        assert entry.registry_path.exists()

    def test_stop_reports_a_process_it_may_not_signal(self, entry, mocker):
        mocker.patch.object(run_registry.os, "kill", side_effect=PermissionError)
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)

        message, stopped = stop_entry(entry)

        assert not stopped
        assert "12345" in message
        assert entry.registry_path.exists()

    def test_stop_recognizes_exited_child_without_reaping_it(self, tmp_registry, mocker):
        with subprocess.Popen([sys.executable, "-c", "raise SystemExit(23)"]) as child:
            wait_until(
                lambda: psutil.Process(child.pid).status() == psutil.STATUS_ZOMBIE, timeout=5
            )
            entry = _make_entry(pid=child.pid)
            entry.save()
            mocker.patch(
                "dimos.core.run_registry.time.sleep",
                side_effect=AssertionError("An exited process must not delay shutdown"),
            )

            assert stop_entry(entry) == ("Process already dead, cleaning registry", True)
            assert not entry.registry_path.exists()
            # The status still belongs to Popen, not the liveness check.
            assert child.wait(timeout=1) == 23

    def test_stop_sends_sigterm(self, tmp_path, monkeypatch):
        """Verify stop sends SIGTERM to the correct PID."""
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)

        killed_pids = []
        killed_signals = []

        def mock_kill(pid, sig):
            killed_pids.append(pid)
            killed_signals.append(sig)
            raise ProcessLookupError  # pretend it died immediately

        monkeypatch.setattr(os, "kill", mock_kill)
        monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: True)
        monkeypatch.setattr(run_registry, "process_identity", lambda pid: "made-up")

        entry = RunEntry(
            run_id="20260306-120000-test",
            pid=12345,
            blueprint="test",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["test"],
            config_overrides={},
            pid_identity="made-up",
        )
        entry.save()

        # Import the stop helper
        sys.path.insert(0, str(Path(__file__).parent.parent))
        from dimos.core.run_registry import stop_entry

        stop_entry(entry, force=False)

        assert 12345 in killed_pids
        import signal

        assert signal.SIGTERM in killed_signals
        # Registry entry should be removed
        assert not entry.registry_path.exists()

    def test_stop_force_sends_sigkill(self, tmp_path, monkeypatch):
        """Verify --force sends SIGKILL."""
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)

        killed_signals = []

        def mock_kill(pid, sig):
            killed_signals.append(sig)
            raise ProcessLookupError

        monkeypatch.setattr(os, "kill", mock_kill)
        monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: True)
        monkeypatch.setattr(run_registry, "process_identity", lambda pid: "made-up")

        entry = RunEntry(
            run_id="20260306-120000-test",
            pid=12345,
            blueprint="test",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["test"],
            config_overrides={},
            pid_identity="made-up",
        )
        entry.save()

        from dimos.core.run_registry import stop_entry

        stop_entry(entry, force=True)

        import signal

        assert signal.SIGKILL in killed_signals
        assert not entry.registry_path.exists()

    def test_stop_cleans_registry_on_already_dead(self, tmp_path, monkeypatch):
        """If process is already dead, just clean registry."""
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)

        def mock_kill(pid, sig):
            raise ProcessLookupError

        monkeypatch.setattr(os, "kill", mock_kill)

        entry = RunEntry(
            run_id="20260306-120000-dead",
            pid=99999999,
            blueprint="dead",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["dead"],
            config_overrides={},
        )
        entry.save()
        assert entry.registry_path.exists()

        from dimos.core.run_registry import stop_entry

        stop_entry(entry, force=False)
        assert not entry.registry_path.exists()

    def test_stop_escalates_to_sigkill_after_timeout(self, entry, mocker, clock):
        """A stuck process is killed after the graceful shutdown budget."""
        signals_sent = []

        def kill(pid, sig):
            signals_sent.append((pid, sig, clock.monotonic()))

        mocker.patch.object(run_registry.os, "kill", side_effect=kill)
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)

        assert stop_entry(entry) == ("Escalated to SIGKILL after SIGTERM timeout", True)

        assert signals_sent == [
            (entry.pid, signal.SIGTERM, 0.0),
            (entry.pid, signal.SIGKILL, pytest.approx(70.0)),
        ]
        assert not entry.registry_path.exists()

    def test_get_most_recent_returns_latest(self, tmp_path, monkeypatch):
        """Verify get_most_recent returns the most recently created entry."""
        reg_dir = tmp_path / "runs"
        monkeypatch.setattr(run_registry, "REGISTRY_DIR", reg_dir)
        monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: True)

        entry1 = RunEntry(
            run_id="20260306-100000-first",
            pid=os.getpid(),
            blueprint="first",
            started_at="2026-03-06T10:00:00Z",
            log_dir=str(tmp_path / "logs1"),
            cli_args=["first"],
            config_overrides={},
        )
        entry1.save()

        entry2 = RunEntry(
            run_id="20260306-110000-second",
            pid=os.getpid(),
            blueprint="second",
            started_at="2026-03-06T11:00:00Z",
            log_dir=str(tmp_path / "logs2"),
            cli_args=["second"],
            config_overrides={},
        )
        entry2.save()

        from dimos.core.run_registry import get_most_recent

        latest = get_most_recent(alive_only=True)
        assert latest is not None
        assert latest.run_id == "20260306-110000-second"


def test_run_coordinator_serves_and_leaves_the_registry_alone(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    coordinator = mock.MagicMock(shutdown_requested=False)
    coordinator.health_check.return_value = True
    entry = RunEntry("run-x", os.getpid(), "bp", "now", str(tmp_path))
    entry.save()
    readiness: list[bool] = []
    with (
        mock.patch("dimos.core.coordination.module_coordinator.ModuleCoordinator.build") as build,
        mock.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog") as watchdog,
        mock.patch("dimos.core.daemon.install_signal_handlers", return_value=set()) as handlers,
        mock.patch.dict(os.environ, {}, clear=False),
    ):
        build.return_value = coordinator
        coordinator.loop.side_effect = lambda: readiness.append(
            os.environ["DIMOS_RUN_ID"] == "run-x"
        )
        run_coordinator(
            "bp",  # type: ignore[arg-type]
            "cfg",  # type: ignore[arg-type]
            run_id="run-x",
            log_dir=str(tmp_path),
            rpc_name="runs/x",
            sigint=False,
            on_ready=lambda _: readiness.append(True),
        )

    build.assert_called_once_with(
        "bp",
        "cfg",
        reserve_rpc_name="runs/x",
        check_startup=mock.ANY,
        module_rpc_namespace=None,
        remote_module_refs=None,
    )
    coordinator.start_rpc_service.assert_called_once_with(name="runs/x")
    watchdog.assert_called_once_with("run-x", log_dir=str(tmp_path))
    handlers.assert_called_once_with("run-x", coordinator, sigint=False)
    assert readiness == [True, True]
    # A fragment shares its controller's run id: the entry is never this function's to remove.
    assert entry.registry_path.exists()


@pytest.fixture
def stopping_coordinator(
    mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> ModuleCoordinator:
    monkeypatch.setenv(DIMOS_RUN_ID_ENV, "starting")
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", "")
    coordinator = ModuleCoordinator()
    mocker.patch.object(ModuleCoordinator, "build", return_value=coordinator)
    mocker.patch.object(coordinator, "health_check", return_value=True)
    mocker.patch.object(coordinator, "start_rpc_service")
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    coordinator.shutdown()
    return coordinator


def test_hangup_during_startup_stops_modules_without_reporting_ready(
    tmp_path: Path, mocker: MockerFixture, stopping_coordinator: ModuleCoordinator
) -> None:
    mocker.patch("dimos.core.daemon.install_signal_handlers", return_value={signal.SIGHUP})
    stopped = mocker.spy(stopping_coordinator, "stop")
    ready = mocker.stub()
    with pytest.raises(RuntimeError, match="shutdown requested during startup"):
        run_coordinator(
            mocker.Mock(), mocker.Mock(), run_id="starting", log_dir=tmp_path, on_ready=ready
        )

    ready.assert_not_called()
    stopped.assert_called_once_with()


def test_replay_that_finishes_during_startup_exits_successfully(
    tmp_path: Path, mocker: MockerFixture, stopping_coordinator: ModuleCoordinator
) -> None:
    # A short replay can request shutdown over RPC as soon as the service starts.
    mocker.patch("dimos.core.daemon.install_signal_handlers", return_value=set())
    stopped = mocker.spy(stopping_coordinator, "stop")
    ready = mocker.stub()
    run_coordinator(
        mocker.Mock(), mocker.Mock(), run_id="starting", log_dir=tmp_path, on_ready=ready
    )

    ready.assert_called_once_with(stopping_coordinator)
    stopped.assert_called_once_with()


def test_run_coordinator_stops_the_build_when_the_health_check_fails(mocker, monkeypatch) -> None:
    coordinator = mock.MagicMock()
    coordinator.health_check.return_value = False
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    monkeypatch.setenv("DIMOS_RUN_ID", "run-y")
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", "")
    build = "dimos.core.coordination.module_coordinator.ModuleCoordinator.build"
    with (
        mock.patch(build, return_value=coordinator),
        pytest.raises(RuntimeError, match="health check failed"),
    ):
        run_coordinator("bp", "cfg", run_id="run-y", log_dir="/logs")  # type: ignore[arg-type]
    coordinator.stop.assert_called_once_with()


def test_run_coordinator_stops_before_readiness_when_store_open_fails(mocker, monkeypatch) -> None:
    coordinator = mock.MagicMock(
        shutdown_requested=False, transports={("odom", object): mock.MagicMock()}
    )
    coordinator.health_check.return_value = True
    on_ready = mock.MagicMock()
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    handlers = mocker.patch("dimos.core.daemon.install_signal_handlers", return_value=set())
    mocker.patch.object(ModuleCoordinator, "build", return_value=coordinator)
    err = sqlite3.OperationalError("store open failed")
    mocker.patch("dimos.memory.tap.SqliteStore", side_effect=err)
    monkeypatch.setenv("DIMOS_RUN_ID", "run-y")
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", "")
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(global_config, "record_topics", "*")
    monkeypatch.setattr(global_config, "replay", False)
    with pytest.raises(sqlite3.OperationalError, match="store open failed"):
        run_coordinator("bp", "cfg", run_id="run-y", log_dir="/logs", on_ready=on_ready)  # type: ignore[arg-type]
    on_ready.assert_not_called()
    handlers.assert_called_once_with("run-y", coordinator, sigint=True)
    coordinator.loop.assert_not_called()
    coordinator.stop.assert_called_once_with()


@pytest.fixture
def starting_coordinator(mocker, monkeypatch):
    coordinator = ModuleCoordinator(GlobalConfig(serve_coordinator_rpc=False))
    mocker.patch.object(coordinator, "health_check", return_value=True)
    mocker.patch.object(coordinator, "loop")
    mocker.spy(coordinator, "stop")
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    mocker.patch.object(ModuleCoordinator, "build", return_value=coordinator)
    monkeypatch.setenv("DIMOS_RUN_ID", "run-y")
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", "")
    return coordinator


@pytest.mark.parametrize("with_callback", [False, True])
def test_run_coordinator_returns_when_replay_finishes_during_rpc_start(
    starting_coordinator, mocker, with_callback
) -> None:
    coordinator = starting_coordinator
    mocker.patch.object(
        coordinator, "start_rpc_service", side_effect=lambda **_: coordinator.shutdown()
    )
    mocker.patch("dimos.core.daemon.install_signal_handlers", return_value=set())
    recording = mocker.patch("dimos.memory.tap.recording")
    on_ready = mock.Mock()

    run_coordinator(
        mock.sentinel.blueprint,
        mock.sentinel.config,
        run_id="run-y",
        log_dir="/logs",
        on_ready=on_ready if with_callback else None,
    )

    recording.assert_called_once_with(coordinator)
    recording.return_value.__enter__.assert_called_once_with()
    assert on_ready.call_count == int(with_callback)
    coordinator.loop.assert_not_called()
    coordinator.stop.assert_called_once_with()


def test_run_coordinator_aborts_before_readiness_when_signaled_during_recording_start(
    starting_coordinator, mocker, monkeypatch
) -> None:
    coordinator = starting_coordinator
    mocker.patch.object(ModuleCoordinator, "transports", {("odom", object): mock.Mock()})
    registered: dict[int, Callable[[int, object], None]] = {}
    on_ready = mock.Mock()
    store = mock.MagicMock()
    store.start.side_effect = lambda: registered[signal.SIGTERM](signal.SIGTERM, None)
    mocker.patch("signal.getsignal", return_value=signal.SIG_DFL)
    mocker.patch("signal.signal", side_effect=registered.__setitem__)
    mocker.patch("dimos.memory.tap.SqliteStore", return_value=store)
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(global_config, "record_topics", "*")
    monkeypatch.setattr(global_config, "replay", False)

    run_coordinator(
        mock.sentinel.blueprint,
        mock.sentinel.config,
        run_id="run-y",
        log_dir="/logs",
        sigint=False,
        on_ready=on_ready,
    )
    assert list(registered) == [signal.SIGHUP, signal.SIGTERM]
    assert coordinator.shutdown_requested is True
    on_ready.assert_not_called()
    coordinator.loop.assert_not_called()
    store.stop.assert_called_once_with()
    coordinator.stop.assert_called_once_with()
