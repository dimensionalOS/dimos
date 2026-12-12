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

from contextlib import closing, redirect_stdout, suppress
from io import StringIO
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import sys
import threading
import time
from typing import Any
from unittest import mock
import uuid

from mcap.reader import make_reader
import psutil
import pytest

from dimos.cli.commands.lifecycle import _run_registered, status as cli_status
from dimos.core import run_registry
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.coordination.process_lifecycle import (
    DIMOS_RUN_ID_ENV,
    is_pid_alive,
    kill_run_processes,
)
from dimos.core.core import rpc
from dimos.core.daemon import run_coordinator
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.run_registry import (
    RunEntry,
    blueprint_from_run_id,
    cleanup_stale,
    generate_run_id,
    list_runs,
    stop_entry,
)
from dimos.core.transport import ZenohTransport
from dimos.experimental.memory import rust_cli_recorder
from dimos.hosted.daemon import _run_fragment
from dimos.hosted.fragment import HostFragment, PythonFragmentPayload
from dimos.memory import tap
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.protocol.pubsub.impl.zenohpubsub import Topic
from dimos.utils.testing.waiting import wait_until
from experimental.gateway.launches import run_of


@pytest.fixture()
def tmp_registry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Redirect the registry to a temp dir for test isolation."""
    monkeypatch.setattr("dimos.core.run_registry.REGISTRY_DIR", tmp_path)
    return tmp_path


def _make_entry(
    run_id: str = "20260306-120000-test",
    pid: int | None = None,
    config_overrides: dict[str, object] | None = None,
    original_argv: list[str] | None = None,
) -> RunEntry:
    return RunEntry(
        run_id=run_id,
        pid=pid if pid is not None else os.getpid(),
        blueprint="test",
        started_at="2026-03-06T12:00:00Z",
        log_dir="/tmp/test-logs",
        cli_args=["test"],
        config_overrides=config_overrides or {},
        original_argv=original_argv or [],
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

    def test_cleanup_stale_keeps_alive_pids(self, tmp_registry: Path):
        # Our own PID is alive
        entry = _make_entry(pid=os.getpid())
        entry.save()

        removed = cleanup_stale()
        assert removed == 0
        assert entry.registry_path.exists()

    def test_cleanup_corrupt_file(self, tmp_registry: Path):
        bad = tmp_registry / "corrupt.json"
        bad.write_text("not json{{{")
        removed = cleanup_stale()
        assert removed == 1
        assert not bad.exists()


from dimos.core.coordination.module_coordinator import ModuleCoordinator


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


from dimos.core.daemon import (
    fork_daemon,
    install_signal_handlers,
    read_daemon_status,
    write_daemon_status,
)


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

    def test_stdout_is_writable_after_redirect_to_devnull(self):
        # A worker started after the daemon detached (load, restart) flushes stdout first.
        code = (
            "import sys\n"
            "from dimos.core.daemon import redirect_stdio_to_devnull\n"
            "redirect_stdio_to_devnull()\n"
            "print('after detach')\n"
            "sys.stdout.flush()\n"
        )
        result = subprocess.run([sys.executable, "-c", code], capture_output=True, timeout=60)
        assert result.returncode == 0


class TestSignalHandler:
    """Signal callbacks request shutdown without running cleanup reentrantly."""

    def test_signal_handler_requests_shutdown(self, mocker):
        coord = mocker.Mock()
        register = mocker.patch("signal.signal")
        install_signal_handlers("run-1", coord)
        handler = register.call_args_list[0].args[1]

        handler(signal.SIGTERM, None)

        coord.shutdown.assert_called_once_with()
        coord.stop.assert_not_called()
        assert [call.args[0] for call in register.call_args_list] == [signal.SIGTERM, signal.SIGINT]

    def test_foreground_preserves_sigint_handler(self, mocker):
        coord = mocker.Mock()
        register = mocker.patch("signal.signal")

        install_signal_handlers("run-1", coord, sigint=False)

        assert [call.args[0] for call in register.call_args_list] == [signal.SIGTERM]


@pytest.mark.parametrize("shutdown", ["SIGTERM", "SIGINT", "rpc"])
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


@pytest.mark.parametrize("sig", ["SIGTERM", "SIGINT"])
def test_signal_during_recorder_startup_aborts_before_readiness(tmp_path: Path, sig: str) -> None:
    run_id = f"recorder-signal-{uuid.uuid4().hex}"
    recorder_pid_file, release_file, ready_file = (
        tmp_path / n for n in ("pid", "release", "ready")
    )
    registry_dir, recorder = tmp_path / "runs", tmp_path / "dimos-memory-recorder"
    recorder.write_text(
        f"#!{sys.executable}\n"
        "import json, os, signal, sys, time\n"
        "from pathlib import Path\n"
        "sys.stdin.readline()\n"
        f"Path({str(recorder_pid_file)!r}).write_text(f'{{os.getpid()}}\\n')\n"
        f"while not Path({str(release_file)!r}).exists():\n"
        "    time.sleep(0.01)\n"
        'print(json.dumps({"level": "INFO", "target": "dimos_memory_recorder", "fields": {"message": "memory recorder ready", "streams": 1}}), file=sys.stderr, flush=True)\n'
        "signal.pause()\n"
    )
    recorder.chmod(0o755)
    code = """
from pathlib import Path
import sys
from unittest.mock import patch

from dimos.cli.commands.lifecycle import _run_registered
from dimos.core import run_registry
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.run_registry import RunEntry
from dimos.core.transport import ZenohTransport
from dimos.experimental.memory import rust_cli_recorder
from dimos.memory import tap
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.protocol.pubsub.impl.zenohpubsub import Topic

recorder, ready_file, registry_dir, recordings_dir, run_id = sys.argv[1:]
run_registry.REGISTRY_DIR = Path(registry_dir)
tap.RECORDINGS_DIR = Path(recordings_dir)
global_config.update(record="sqlite", record_engine="rust", record_topics="*", replay=False)
blueprint = autoconnect().solidify()
config = BlueprintConfigParser(blueprint).parse(
    global_overrides={"record": "sqlite", "record_engine": "rust", "viewer": "none"}
)
coordinator = ModuleCoordinator(GlobalConfig(serve_coordinator_rpc=False))
coordinator._managers = {}
coordinator._transport_registry = {
    ("odom", PoseStamped): ZenohTransport(Topic("/odom", PoseStamped))
}
entry = RunEntry(run_id, 0, "bp", "now", str(Path(ready_file).parent))

with (
    patch.object(ModuleCoordinator, "build", return_value=coordinator),
    patch.object(rust_cli_recorder, "prepare_rust_recorder", return_value=Path(recorder)),
):
    _run_registered(
        blueprint,
        config,
        entry,
        on_ready=lambda _: Path(ready_file).write_text("ready"),
    )
"""
    try:
        with subprocess.Popen(
            [
                sys.executable,
                "-c",
                code,
                str(recorder),
                str(ready_file),
                str(registry_dir),
                str(tmp_path / "recordings"),
                run_id,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        ) as child:
            try:
                wait_until(
                    lambda: (
                        recorder_pid_file.exists() and recorder_pid_file.read_text().endswith("\n")
                    ),
                    timeout=10,
                )
                recorder_pid = int(recorder_pid_file.read_text())
                os.kill(child.pid, getattr(signal, sig))
                release_file.touch()
                output, _ = child.communicate(timeout=15)
            finally:
                if child.poll() is None:
                    with suppress(ProcessLookupError):
                        os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5)
                    kill_run_processes(run_id)
        assert child.returncode != 0, output
        assert not ready_file.exists(), output
        assert not registry_dir.exists() or not list(registry_dir.iterdir())
        wait_until(
            lambda: not is_pid_alive(recorder_pid),
            timeout=10,
            message="Failed startup left its recorder subprocess running",
        )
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

    @pytest.mark.parametrize("cleanup_seconds", [0.0, 6.5, 22.0])
    def test_stop_waits_for_cleanup(self, tmp_registry, mocker, clock, cleanup_seconds):
        entry = _make_entry(pid=12345)
        entry.save()
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(
            run_registry,
            "is_pid_alive",
            side_effect=lambda pid: clock.monotonic() < cleanup_seconds,
        )

        assert stop_entry(entry) == ("Stopped with SIGTERM", True)

        kill.assert_called_once_with(entry.pid, signal.SIGTERM)
        assert not entry.registry_path.exists()

    def test_force_stop_skips_cleanup_wait(self, tmp_registry, mocker, clock):
        entry = _make_entry(pid=12345)
        entry.save()
        kill = mocker.patch.object(run_registry.os, "kill")
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)

        assert stop_entry(entry, force=True) == ("Stopped with SIGKILL", True)

        kill.assert_called_once_with(entry.pid, signal.SIGKILL)
        clock.sleep.assert_not_called()
        assert not entry.registry_path.exists()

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

            assert stop_entry(entry) == ("Stopped with SIGTERM", True)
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

        entry = RunEntry(
            run_id="20260306-120000-test",
            pid=12345,
            blueprint="test",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["test"],
            config_overrides={},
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

        entry = RunEntry(
            run_id="20260306-120000-test",
            pid=12345,
            blueprint="test",
            started_at="2026-03-06T12:00:00Z",
            log_dir=str(tmp_path / "logs"),
            cli_args=["test"],
            config_overrides={},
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

    def test_stop_escalates_to_sigkill_after_timeout(self, tmp_registry, mocker, clock):
        """A stuck process is killed after the graceful shutdown budget."""
        entry = _make_entry(pid=12345)
        entry.save()
        signals_sent = []

        def kill(pid, sig):
            signals_sent.append((pid, sig, clock.monotonic()))

        mocker.patch.object(run_registry.os, "kill", side_effect=kill)
        mocker.patch.object(run_registry, "is_pid_alive", return_value=True)

        assert stop_entry(entry) == ("Escalated to SIGKILL after SIGTERM timeout", True)

        assert signals_sent == [
            (entry.pid, signal.SIGTERM, 0.0),
            (entry.pid, signal.SIGKILL, pytest.approx(30.0)),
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
    coordinator = mock.MagicMock()
    coordinator.health_check.return_value = True
    blueprint = autoconnect().solidify()
    entry = RunEntry("run-x", os.getpid(), "bp", "now", str(tmp_path))
    entry.save()
    readiness: list[bool] = []
    with (
        mock.patch("dimos.core.coordination.module_coordinator.ModuleCoordinator.build") as build,
        mock.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog") as watchdog,
        mock.patch("dimos.core.daemon.install_signal_handlers") as handlers,
        mock.patch.dict(os.environ, {}, clear=False),
    ):
        build.return_value = coordinator
        coordinator.loop.side_effect = lambda: readiness.append(
            os.environ["DIMOS_RUN_ID"] == "run-x"
        )
        run_coordinator(
            blueprint,
            None,
            run_id="run-x",
            log_dir=str(tmp_path),
            rpc_name="runs/x",
            sigint=False,
            on_ready=lambda _: readiness.append(True),
        )

    build.assert_called_once_with(
        blueprint,
        None,
        reserve_rpc_name="runs/x",
        module_rpc_namespace=None,
        remote_module_refs=None,
    )
    coordinator.start_rpc_service.assert_called_once_with(name="runs/x")
    watchdog.assert_called_once_with("run-x", log_dir=str(tmp_path))
    handlers.assert_called_once_with("run-x", coordinator, sigint=False)
    assert readiness == [True, True]
    # A fragment shares its controller's run id: the entry is never this function's to remove.
    assert entry.registry_path.exists()


def test_run_coordinator_stops_the_build_when_the_health_check_fails(mocker, monkeypatch) -> None:
    coordinator = mock.MagicMock()
    coordinator.health_check.return_value = False
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    mocker.patch("dimos.core.daemon.install_signal_handlers")
    monkeypatch.setenv("DIMOS_RUN_ID", "run-y")
    build = "dimos.core.coordination.module_coordinator.ModuleCoordinator.build"
    with (
        mock.patch(build, return_value=coordinator),
        pytest.raises(RuntimeError, match="health check failed"),
    ):
        run_coordinator(autoconnect().solidify(), None, run_id="run-y", log_dir="/logs")
    coordinator.stop.assert_called_once_with()


@pytest.fixture
def recording_launch(mocker, monkeypatch, tmp_path):
    monkeypatch.setenv(DIMOS_RUN_ID_ENV, "recording-test")
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(global_config, "record_topics", "*")
    monkeypatch.setattr(global_config, "replay", False)
    blueprint = autoconnect().solidify()
    coordinator = mocker.MagicMock(spec=ModuleCoordinator)
    coordinator.transports = {("odom", PoseStamped): ZenohTransport(Topic("/odom", PoseStamped))}
    mocker.patch.object(ModuleCoordinator, "build", return_value=coordinator)
    mocker.patch("dimos.core.coordination.process_lifecycle.spawn_watchdog")
    mocker.patch("dimos.core.daemon.install_signal_handlers")
    entry = RunEntry("recording-test", os.getpid(), "bp", "now", str(tmp_path))

    def launch(
        engine,
        *,
        record_format: str = "sqlite",
        blueprint_override: Blueprint | None = None,
        on_ready=None,
    ):
        active_blueprint = blueprint_override or blueprint
        monkeypatch.setattr(global_config, "record_engine", engine)
        monkeypatch.setattr(global_config, "record", record_format)
        config = BlueprintConfigParser(active_blueprint).parse(
            global_overrides={
                "record": record_format,
                "record_engine": engine,
                "build_native": True,
            }
        )
        _run_registered(active_blueprint, config, entry, on_ready=on_ready)

    return launch, coordinator, entry


def test_failed_rust_build_never_starts_workers_or_registers(recording_launch, mocker):
    launch, _, entry = recording_launch
    prepare = mocker.patch.object(
        rust_cli_recorder, "prepare_rust_recorder", side_effect=RuntimeError("compiler failed")
    )
    ready = mocker.Mock()

    with pytest.raises(RuntimeError, match="compiler failed"):
        launch("rust", on_ready=ready)

    ModuleCoordinator.build.assert_not_called()
    prepare.assert_called_once_with(build_native=True)
    ready.assert_not_called()
    assert not entry.registry_path.exists()


def test_missing_prebuilt_recorder_never_starts_workers_or_registers(
    recording_launch, monkeypatch, mocker, tmp_path
):
    launch, _, entry = recording_launch
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path / "empty"))
    ready = mocker.Mock()

    with pytest.raises(FileNotFoundError, match="'dimos-memory-recorder' has no prebuilt binary"):
        launch("rust", on_ready=ready)

    ModuleCoordinator.build.assert_not_called()
    ready.assert_not_called()
    assert not entry.registry_path.exists()


def test_python_store_error_never_registers(recording_launch, monkeypatch, tmp_path):
    launch, coordinator, entry = recording_launch
    invalid_dir = tmp_path / "file"
    invalid_dir.touch()
    monkeypatch.setattr(tap, "recording_dir", lambda: invalid_dir)
    ready = mock.Mock()

    with pytest.raises(OSError):
        launch("python", on_ready=ready)

    ready.assert_not_called()
    assert not entry.registry_path.exists()
    coordinator.stop.assert_called_once_with()


@pytest.mark.parametrize("healthy", [True, False])
def test_registers_only_after_the_recorder_and_workers_are_ready(
    recording_launch, mocker, tmp_path, healthy
):
    launch, coordinator, entry = recording_launch
    executable = tmp_path / "built-recorder"
    prepare = mocker.patch.object(
        rust_cli_recorder, "prepare_rust_recorder", return_value=executable
    )
    mocker.patch.object(rust_cli_recorder, "make_plan")
    session = mocker.patch.object(rust_cli_recorder, "RustRecordingSession").return_value
    coordinator.health_check.return_value = True

    def start(path):
        assert path == executable
        assert not entry.registry_path.exists()
        coordinator.health_check.return_value = healthy

    def ready(_):
        assert entry.registry_path.exists()
        session.start.assert_called_once_with(executable)

    session.start.side_effect = start
    if healthy:
        launch("rust", on_ready=ready)
        coordinator.loop.assert_called_once_with()
    else:
        with pytest.raises(RuntimeError, match="health check failed"):
            launch("rust", on_ready=ready)
        coordinator.loop.assert_not_called()
        coordinator.stop.assert_called_once_with()
    prepare.assert_called_once_with(build_native=True)
    session.stop.assert_called_once_with()
    assert not entry.registry_path.exists()


class _MetadataModule(Module):
    @rpc
    def mcp_url(self) -> str:
        return "http://127.0.0.1:9990/mcp"


def _reopen_sample(path: Path) -> list[str]:
    if not path.is_file():
        return []
    if path.suffix == ".mcap":
        with path.open("rb") as stream:
            return [msg.data.decode() for _, _, msg in make_reader(stream).iter_messages()]
    with closing(sqlite3.connect(f"{path.as_uri()}?mode=ro", uri=True)) as db:
        if db.execute("SELECT name FROM sqlite_master WHERE name='probe_output'").fetchone():
            return [value for (value,) in db.execute("SELECT value FROM probe_output")]
    return []


@pytest.mark.parametrize(
    ("record_format", "phase"),
    [
        ("sqlite", "control"),
        ("mcap", "control"),
        ("sqlite", "health"),
        ("mcap", "hosted_rpc"),
        ("sqlite", "mcp_url"),
        ("mcap", "mcp_url"),
    ],
)
def test_dead_recorder_during_worker_check_never_registers(
    recording_launch: Any,
    monkeypatch: pytest.MonkeyPatch,
    mocker: Any,
    tmp_path: Path,
    record_format: str,
    phase: str,
) -> None:
    launch, coordinator, entry = recording_launch
    recordings_dir = tmp_path / "recordings"
    monkeypatch.setattr(tap, "RECORDINGS_DIR", recordings_dir)
    monkeypatch.setattr(global_config, "record_engine", "rust")
    monkeypatch.setattr(global_config, "record", record_format)
    pid_file, exit_fifo = tmp_path / "pid", tmp_path / "exit.fifo"
    os.mkfifo(exit_fifo)
    recorder = tmp_path / "dimos-memory-recorder"
    recorder.write_text(
        f"#!{sys.executable}\n"
        "from contextlib import closing\n"
        "import json, os, signal, sqlite3, sys\n"
        "from pathlib import Path\n"
        "signal.signal(signal.SIGTERM, lambda *_: os._exit(0))\n"
        "data = json.loads(sys.stdin.readline())\n"
        "store = data['config']['store']\n"
        "target = Path(store['path'])\n"
        "if store['kind'] == 'mcap':\n"
        "    from mcap.writer import Writer\n"
        "    with target.open('wb') as out:\n"
        "        writer = Writer(out)\n"
        "        writer.start()\n"
        "        ch = writer.register_channel('fixture', 'text/plain', 0)\n"
        "        writer.add_message(channel_id=ch, log_time=1, publish_time=1, data=b'local-consumer')\n"
        "        writer.finish()\n"
        "else:\n"
        "    with closing(sqlite3.connect(target)) as db, db:\n"
        "        db.execute('CREATE TABLE probe_output(value TEXT)')\n"
        "        db.execute(\"INSERT INTO probe_output VALUES ('local-consumer')\")\n"
        f"Path({str(pid_file)!r}).write_text(str(os.getpid()))\n"
        'print(json.dumps({"level": "INFO", "target": "dimos_memory_recorder", '
        '"fields": {"message": "memory recorder ready", "streams": 1}}), file=sys.stderr, flush=True)\n'
        f"fd = os.open({str(exit_fifo)!r}, os.O_RDONLY)\n"
        "os.read(fd, 1)\n"
        "os._exit(101)\n"
    )
    recorder.chmod(0o755)
    mocker.patch.object(rust_cli_recorder, "prepare_rust_recorder", return_value=recorder)

    def public_consumers(run_id: str, blueprint_name: str) -> dict[str, bool]:
        out = StringIO()
        with redirect_stdout(out):
            cli_status()
        return {
            "cli": run_id in out.getvalue(),
            "gateway": (run_of(blueprint_name) or {}).get("run_id") == run_id,
        }

    original_save = RunEntry.save
    saves: list[dict[str, object]] = []

    def observe_save(record: RunEntry) -> None:
        original_save(record)
        saves.append(
            {
                **public_consumers(record.run_id, record.blueprint),
                "child_alive": is_pid_alive(int(pid_file.read_text())),
                "url": RunEntry.load(record.registry_path).mcp_url,
            }
        )

    mocker.patch.object(RunEntry, "save", observe_save)

    def kill_recorder() -> None:
        pid = int(pid_file.read_text())
        with exit_fifo.open("wb", buffering=0) as gate:
            gate.write(b"x")
            for _ in range(20_000):
                if not is_pid_alive(pid):
                    return
            wait_until(lambda: not is_pid_alive(pid), timeout=5)

    suffix = "mcap" if record_format == "mcap" else "db"
    if phase == "hosted_rpc":
        coordinator.health_check.return_value = True
        coordinator.start_rpc_service.side_effect = lambda **_: kill_recorder()
        mocker.patch("dimos.hosted.daemon.set_run_log_dir")
        mocker.patch("dimos.hosted.daemon.time.sleep")
        fragment = HostFragment.create(
            run_id="recording-hosted",
            host_id="host-1",
            revision="rev-1",
            payload=PythonFragmentPayload(
                blueprint=_MetadataModule.blueprint(),
                global_overrides={
                    "record": record_format,
                    "record_engine": "rust",
                    "viewer": "none",
                },
            ),
        )
        ready_pipe = mock.MagicMock()
        with pytest.raises(RuntimeError, match="process exited with status 101"):
            _run_fragment(fragment, tmp_path, ready_pipe, router="tcp/127.0.0.1:7447")
        sent = [call.args[0] for call in ready_pipe.send.call_args_list]
        assert len(sent) == 1 and sent[0][0] is False
        artifact = recordings_dir / fragment.run_id / f"memory.{suffix}"
    elif phase == "control":
        coordinator.health_check.return_value = True
        blueprint_override = autoconnect(_MetadataModule.blueprint()).solidify()
        coordinator.get_instance.return_value.mcp_url.return_value = "http://127.0.0.1:9990/mcp"
        ready = mock.Mock()
        launch(
            "rust",
            record_format=record_format,
            blueprint_override=blueprint_override,
            on_ready=ready,
        )
        assert saves == [
            {
                "cli": True,
                "gateway": True,
                "child_alive": True,
                "url": "http://127.0.0.1:9990/mcp",
            }
        ]
        ready.assert_called_once_with(coordinator)
        coordinator.loop.assert_called_once_with()
        assert public_consumers(entry.run_id, entry.blueprint) == {"cli": False, "gateway": False}
        assert not is_pid_alive(int(pid_file.read_text()))
        assert not entry.registry_path.exists()
        assert _reopen_sample(recordings_dir / entry.run_id / f"memory.{suffix}") == [
            "local-consumer"
        ]
        return
    else:
        blueprint_override = None
        if phase == "health":
            coordinator.health_check.side_effect = lambda: (kill_recorder(), True)[1]
        else:
            coordinator.health_check.return_value = True
            blueprint_override = autoconnect(_MetadataModule.blueprint()).solidify()
            coordinator.get_instance.return_value.mcp_url.side_effect = lambda: (
                kill_recorder(),
                "http://127.0.0.1:9990/mcp",
            )[1]
        ready = mock.Mock()
        with pytest.raises(RuntimeError, match="process exited with status 101"):
            launch(
                "rust",
                record_format=record_format,
                blueprint_override=blueprint_override,
                on_ready=ready,
            )
        ready.assert_not_called()
        artifact = recordings_dir / entry.run_id / f"memory.{suffix}"

    assert saves == []
    assert public_consumers(entry.run_id, entry.blueprint) == {"cli": False, "gateway": False}
    assert list_runs(alive_only=True) == []
    coordinator.loop.assert_not_called()
    coordinator.stop.assert_called_once_with()
    assert not is_pid_alive(int(pid_file.read_text()))
    assert not entry.registry_path.exists()
    assert _reopen_sample(artifact) == ["local-consumer"]
