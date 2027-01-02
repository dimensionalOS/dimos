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
import signal
import subprocess
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest

from dimos.hosted import machine
from dimos.hosted.machine import HostRecord

_real_locked = machine._locked


@pytest.fixture(autouse=True)
def sandbox(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.setattr(machine, "WRITE_ROOT", tmp_path / "state")
    monkeypatch.setattr(machine, "HOST_FILE", tmp_path / "run" / "host.json")
    monkeypatch.setattr(machine, "LOCK_FILE", tmp_path / "run" / "host.lock")
    monkeypatch.setattr(machine, "LOG_FILE", tmp_path / "run" / "host.log")
    monkeypatch.setattr(machine, "unit_path", lambda: tmp_path / "unit" / machine.UNIT_NAME)
    # A record counts while the lock is held; the daemon under test is this process.
    monkeypatch.setattr(machine, "_locked", lambda: (tmp_path / "run" / "host.json").exists())
    return tmp_path


def _ok(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.CompletedProcess(args, 0, "active\n", "")


def _record(pid: int) -> HostRecord:
    return HostRecord("id", "name", pid, ("tcp/0.0.0.0:7447",), "tcp/127.0.0.1:7447")


def test_installed_host_uses_package_version_inside_another_git_repo(monkeypatch, mocker) -> None:
    monkeypatch.setattr(machine, "IS_CHECKOUT", False)
    git = mocker.patch.object(machine, "_git", return_value="unrelated-commit")

    assert machine.code_revision.__wrapped__() == machine.package_version("dimos-core")
    git.assert_not_called()


def test_host_record_counts_only_while_the_lock_is_held(monkeypatch: pytest.MonkeyPatch) -> None:
    assert machine.local_host() is None
    machine.write_host_file(_record(os.getpid()))
    assert machine.local_host() == _record(os.getpid())
    monkeypatch.setattr(machine, "_locked", lambda: False)
    assert machine.local_host() is None


def test_host_lock_is_exclusive(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(machine, "_locked", _real_locked)
    assert not machine._locked()
    with machine.host_lock():
        assert machine._locked()
        with pytest.raises(RuntimeError, match="already running"):
            with machine.host_lock():
                pass
    assert not machine._locked()


def test_unit_runs_host_run_from_the_checkout() -> None:
    unit = machine.render_unit("/venv/bin/dimos", Path("/repo"))
    assert "ExecStart=/venv/bin/dimos host start --foreground" in unit
    assert "WorkingDirectory=/repo" in unit
    assert "Environment=PATH=/venv/bin:" in unit
    assert "KillSignal=SIGINT" in unit and "Restart=on-failure" in unit


def test_installed_service_uses_the_config_directory_of_the_installer(tmp_path, monkeypatch):
    config_home = tmp_path / "my config"
    monkeypatch.setattr(machine, "IS_CHECKOUT", False)
    monkeypatch.setattr(machine, "CONFIG_DIR", config_home / "dimos")
    monkeypatch.setattr(machine, "WRITE_ROOT", tmp_path / "state")

    unit = machine.install(run=_ok)

    lines = unit.read_text().splitlines()
    assert f'Environment="XDG_CONFIG_HOME={config_home}"' in lines
    assert f"WorkingDirectory={tmp_path / 'state'}" in lines
    assert (tmp_path / "state").is_dir()


def test_install_writes_reloads_and_enables() -> None:
    calls: list[list[str]] = []
    path = machine.install(run=lambda a: (calls.append(a), _ok(a))[1])
    assert path.exists() and machine.installed()
    assert calls == [
        ["daemon-reload"],
        ["enable", machine.UNIT_NAME],
        ["is-active", machine.UNIT_NAME],
        ["restart", machine.UNIT_NAME],
    ]
    assert machine.unit_current()
    machine.unit_path().write_text("[Service]\nExecStart=/old/dimos host run\n")
    assert not machine.unit_current()


def test_installed_unit_drives_systemctl() -> None:
    machine.unit_path().parent.mkdir(parents=True)
    machine.unit_path().write_text("x")
    calls: list[list[str]] = []

    def run(args: list[str]) -> subprocess.CompletedProcess[str]:
        calls.append(args)
        return _ok(args)

    def spawn(*_: Any, **__: Any) -> None:
        raise AssertionError("must not spawn with a unit installed")

    machine.start(run=run, spawn=spawn)
    machine.stop(run=run)
    assert machine.status(run=run).startswith("active")
    assert [c[0] for c in calls] == ["start", "is-active", "stop", "is-active"]


def test_without_unit_start_spawns_once_and_stop_signals(monkeypatch: pytest.MonkeyPatch) -> None:
    spawned: list[list[str]] = []
    alive = {12345}

    def spawn(cmd: list[str], **_: Any) -> SimpleNamespace:
        spawned.append(cmd)
        machine.write_host_file(_record(12345))
        return SimpleNamespace(pid=12345)

    def kill(pid: int, sig: int) -> None:
        if pid not in alive:
            raise ProcessLookupError
        if sig:
            alive.discard(pid)

    monkeypatch.setattr(machine.os, "kill", kill)
    assert machine.start(spawn=spawn).startswith("started (pid 12345)")
    assert machine.start(spawn=spawn) == "already running (pid 12345)"
    assert spawned == [[machine.dimos_executable(), "host", "start", "--foreground"]]
    assert machine.status() == "running (pid 12345)"
    assert machine.stop() == "stopped (pid 12345)"
    assert machine.status() == "not running"


def test_unit_start_refuses_while_a_detached_host_runs(monkeypatch: pytest.MonkeyPatch) -> None:
    machine.unit_path().parent.mkdir(parents=True)
    machine.unit_path().write_text("x")
    machine.write_host_file(_record(4242))

    def run(args: list[str]) -> subprocess.CompletedProcess[str]:
        raise AssertionError("must not start the unit")

    assert machine.start(run=run) == "already running (pid 4242)"


def test_restart_uses_the_unit_when_installed() -> None:
    machine.unit_path().parent.mkdir(parents=True)
    machine.unit_path().write_text("x")
    calls: list[list[str]] = []
    machine.restart(run=lambda a: (calls.append(a), _ok(a))[1])
    assert calls == [["restart", machine.UNIT_NAME]]


def _git(cwd: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-C", str(cwd), *args], check=True, capture_output=True, text=True
    ).stdout.strip()


@pytest.fixture
def clone(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[Path, Path, list[bool]]:
    """An origin, a working clone of it standing in for this checkout, and the restarts asked for."""
    origin, work = tmp_path / "origin", tmp_path / "work"
    _git(tmp_path, "init", "-q", "-b", "main", str(origin))
    for args in (("config", "user.email", "t@t"), ("config", "user.name", "t")):
        _git(origin, *args)
    _git(origin, "commit", "-q", "--allow-empty", "-m", "one")
    _git(tmp_path, "clone", "-q", str(origin), str(work))
    restarts: list[bool] = []
    monkeypatch.setattr(machine, "DIMOS_PROJECT_ROOT", work)
    monkeypatch.setattr(machine, "_restart_detached", lambda: restarts.append(True))
    monkeypatch.setattr(machine.threading, "Timer", lambda _delay, fn: SimpleNamespace(start=fn))
    return origin, work, restarts


def test_sync_checkout_fast_forwards_to_the_commit_and_restarts(
    clone: tuple[Path, Path, list[bool]],
) -> None:
    origin, work, restarts = clone
    _git(origin, "commit", "-q", "--allow-empty", "-m", "two")
    commit = _git(origin, "rev-parse", "HEAD")

    machine.sync_checkout("main", commit)

    assert _git(work, "rev-parse", "HEAD") == commit
    assert _git(work, "rev-parse", "--abbrev-ref", "HEAD") == "main"
    assert restarts == [True]


def test_sync_checkout_refuses_an_unusable_unit_before_changing_revision(
    clone: tuple[Path, Path, list[bool]],
) -> None:
    origin, work, restarts = clone
    previous = _git(work, "rev-parse", "HEAD")
    _git(origin, "commit", "-q", "--allow-empty", "-m", "two")
    unit = machine.unit_path()
    unit.parent.mkdir()
    unit.write_bytes(b"original")
    unit.with_suffix(".backup").hardlink_to(unit)

    with pytest.raises(RuntimeError, match="regular file"):
        machine.sync_checkout("main", _git(origin, "rev-parse", "HEAD"))
    assert _git(work, "rev-parse", "HEAD") == previous
    assert not restarts


def test_sync_checkout_refuses_what_is_not_a_fast_forward(
    clone: tuple[Path, Path, list[bool]],
) -> None:
    origin, work, restarts = clone
    for args in (("config", "user.email", "t@t"), ("config", "user.name", "t")):
        _git(work, *args)
    _git(work, "commit", "-q", "--allow-empty", "-m", "local only")
    _git(origin, "commit", "-q", "--allow-empty", "-m", "two")

    with pytest.raises(RuntimeError, match="git merge --ff-only"):
        machine.sync_checkout("main", _git(origin, "rev-parse", "HEAD"))
    assert restarts == []


def test_install_inactive_unit_does_not_restart() -> None:
    run = Mock(side_effect=[_ok([]), _ok([]), subprocess.CompletedProcess([], 3, "inactive", "")])
    assert machine.install(run=run) == machine.unit_path()
    assert [call.args[0][0] for call in run.call_args_list] == [
        "daemon-reload",
        "enable",
        "is-active",
    ]
    run.side_effect = [subprocess.CompletedProcess([], 1, "disabled", "")]
    assert not machine.enabled(run=run)


@pytest.mark.parametrize(
    ("code", "state", "error"),
    [
        (-9, "", ""),
        (1, "", "bus down"),
        (1, "inactive", ""),
        (3, "unknown", ""),
        (3, "active", ""),
        (3, "inactive", "bus down"),
        (0, "", ""),
        (0, "unknown", ""),
        (0, "inactive", ""),
        (0, "activating", ""),
        (0, "active", "unexpected error"),
        (0, "active\ninactive", ""),
    ],
)
def test_is_active_probe_contracts_and_no_pid_fallback(
    monkeypatch: pytest.MonkeyPatch, code: int, state: str, error: str
) -> None:
    monkeypatch.setattr(machine, "installed", lambda: True)
    machine.write_host_file(_record(4242))
    monkeypatch.setattr(machine.os, "kill", pytest.fail)
    run = Mock(return_value=subprocess.CompletedProcess([], code, state, error))
    for action in (machine.status, machine.stop):
        with pytest.raises(RuntimeError, match="is-active") as exc:
            action(run=run)
        assert (error or state or str(code)) in str(exc.value)
        run.assert_called_once_with(["is-active", machine.UNIT_NAME])
        run.reset_mock()


@pytest.mark.parametrize("kind", ["dangling", "symlink", "hardlink", "directory"])
def test_unsafe_unit_entry_prevents_mutation_and_detached_fallback(
    monkeypatch: pytest.MonkeyPatch, kind: str
) -> None:
    unit = machine.unit_path()
    unit.parent.mkdir()
    target = unit.with_name("other")
    if kind in {"symlink", "hardlink"}:
        target.write_bytes(b"keep")
    if kind == "directory":
        unit.mkdir()
    elif kind == "hardlink":
        unit.hardlink_to(target)
    else:
        unit.symlink_to(target)
    record = _record(4242)
    machine.write_host_file(record)
    monkeypatch.setattr(machine.os, "kill", Mock(side_effect=AssertionError("unexpected signal")))
    run = Mock(return_value=subprocess.CompletedProcess([], 1, "", "reload refused"))

    for action in (machine.install, machine.uninstall, machine.status, machine.stop):
        with pytest.raises(RuntimeError, match="regular file") as error:
            action(run=run)
        assert str(unit) in str(error.value)
    run.assert_not_called()
    assert machine.local_host() == record
    if kind in {"symlink", "dangling"}:
        assert unit.readlink() == target
    elif kind == "hardlink":
        assert unit.samefile(target)
    else:
        assert unit.is_dir()
    if kind in {"symlink", "hardlink"}:
        assert target.read_bytes() == b"keep"
    else:
        assert not target.exists()


@pytest.mark.parametrize("operation", ["new", "update", "uninstall"])
@pytest.mark.parametrize("replacement", ["symlink", "copy"])
def test_unit_cleanup_leaves_a_replacement_alone(operation: str, replacement: str) -> None:
    unit = machine.unit_path()
    target = unit.with_name("other")
    if operation != "new":
        unit.parent.mkdir()
        unit.write_text("previous")

    def replace_unit(args: list[str]) -> subprocess.CompletedProcess[str]:
        if operation == "uninstall" and args == ["daemon-reload"]:
            return _ok(args)
        unit.rename(target)
        if replacement == "symlink":
            unit.symlink_to(target)
        else:
            unit.write_bytes(target.read_bytes())
        if operation == "uninstall":
            assert args == ["disable", "--now", machine.UNIT_NAME]
            return _ok(args)
        assert args == ["daemon-reload"]
        return subprocess.CompletedProcess(args, 1, "", "reload refused")

    if operation == "uninstall":
        with pytest.raises(RuntimeError, match="accepted disable.*Failed to remove"):
            machine.uninstall(run=replace_unit)
        assert target.read_text() == "previous"
    else:
        with pytest.raises(RuntimeError, match="reload refused.*rollback failed"):
            machine.install(run=replace_unit)
        expected = machine.render_unit(machine.dimos_executable(), machine.WRITE_ROOT)
        assert target.read_text() == expected
    if replacement == "symlink":
        assert unit.readlink() == target
    else:
        assert unit.read_bytes() == target.read_bytes()


@pytest.mark.parametrize("previous", [None, b"previous config\n"])
@pytest.mark.parametrize("fail_mode", ["reload", "enable", "enable+rollback"])
def test_install_rollback_keeps_disk_and_manager_coherent(
    previous: bytes | None, fail_mode: str
) -> None:
    unit = machine.unit_path()
    if previous is not None:
        unit.parent.mkdir(parents=True, exist_ok=True)
        unit.write_bytes(previous)
    loaded, ops = previous, []

    def run(args: list[str]) -> subprocess.CompletedProcess[str]:
        nonlocal loaded
        ops.append(args[0])
        if args[0] == "enable" and fail_mode != "reload":
            return subprocess.CompletedProcess(args, 1, "", "policy denied")
        if args[0] == "daemon-reload":
            if fail_mode == "reload" or (
                fail_mode == "enable+rollback" and ops.count("daemon-reload") > 1
            ):
                return subprocess.CompletedProcess(args, 1, "", "reload denied")
            loaded = unit.read_bytes() if unit.exists() else None
        return subprocess.CompletedProcess(args, 0, "", "")

    expected = "reload denied" if fail_mode == "reload" else "policy denied"
    with pytest.raises(RuntimeError, match=expected) as exc_info:
        machine.install(run=run)

    assert (unit.read_bytes() if unit.exists() else None) == previous
    assert ops == (
        ["daemon-reload"] if fail_mode == "reload" else ["daemon-reload", "enable", "daemon-reload"]
    )
    if fail_mode == "enable+rollback":
        assert "reload denied" in str(exc_info.value)
    else:
        assert loaded == previous


def test_uninstall_preserves_unit_on_refused_disable_and_checks_reload() -> None:
    machine.uninstall(run=lambda args: pytest.fail(f"unexpected {args}"))

    unit = machine.unit_path()
    unit.parent.mkdir(parents=True)
    unit.write_text("keep-me")
    refused = subprocess.CompletedProcess([], 1, "", "refused")
    with pytest.raises(RuntimeError, match="disable.*refused"):
        machine.uninstall(run=Mock(return_value=refused))
    assert unit.read_text() == "keep-me"

    run = Mock(side_effect=[_ok([]), refused])
    with pytest.raises(RuntimeError, match="removed.*daemon-reload.*refused"):
        machine.uninstall(run=run)
    assert not unit.exists()
    assert [call.args[0] for call in run.call_args_list] == [
        ["disable", "--now", machine.UNIT_NAME],
        ["daemon-reload"],
    ]

    unit.write_text("remove-me")
    machine.uninstall(run=_ok)
    assert not unit.exists()


@pytest.mark.parametrize("state", ["inactive", "failed", "activating"])
def test_status_shows_only_a_lock_held_pid_beside_the_unit(
    monkeypatch: pytest.MonkeyPatch, state: str
) -> None:
    machine.unit_path().parent.mkdir(parents=True)
    machine.unit_path().write_text("unit")
    machine.write_host_file(_record(4242))
    probe = Mock(return_value=subprocess.CompletedProcess([], 3, state, ""))
    unit = f"{state} ({machine.UNIT_NAME})"

    assert machine.status(run=probe) == f"running (pid 4242), {unit}"
    machine.write_host_file(_record(5555))
    assert machine.status(run=probe) == f"running (pid 5555), {unit}"
    monkeypatch.setattr(machine, "_locked", lambda: False)
    assert machine.status(run=probe) == unit


@pytest.mark.parametrize("state", ["activating", "deactivating", "maintenance"])
def test_stop_reports_uncertain_ownership_without_acting(
    monkeypatch: pytest.MonkeyPatch, state: str
) -> None:
    monkeypatch.setattr(machine, "installed", lambda: True)
    monkeypatch.setattr(machine, "local_host", pytest.fail)
    monkeypatch.setattr(machine.os, "kill", pytest.fail)
    run = Mock(return_value=subprocess.CompletedProcess([], 3, state, ""))
    with pytest.raises(RuntimeError, match=state):
        machine.stop(run=run)
    run.assert_called_once_with(["is-active", machine.UNIT_NAME])


@pytest.mark.parametrize("installed", [False, True])
def test_missing_or_inactive_unit_keeps_detached_stop(
    monkeypatch: pytest.MonkeyPatch, installed: bool
) -> None:
    if installed:
        machine.unit_path().parent.mkdir(parents=True)
        machine.unit_path().write_text("unit")
    machine.write_host_file(_record(4242))
    run = Mock(return_value=subprocess.CompletedProcess([], 3, "inactive", ""))
    kill = Mock()
    monkeypatch.setattr(machine.os, "kill", kill)
    monkeypatch.setattr(machine, "is_pid_alive", lambda pid: False)

    assert machine.stop(run=run) == "stopped (pid 4242)"
    kill.assert_called_once_with(4242, signal.SIGINT)
    if installed:
        run.assert_called_once_with(["is-active", machine.UNIT_NAME])
    else:
        run.assert_not_called()
