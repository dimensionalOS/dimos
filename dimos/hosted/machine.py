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

"""This machine's Host: identity, revision, lock and record, systemd unit, process control."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from functools import lru_cache
import hashlib
from importlib.metadata import version as package_version
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import TYPE_CHECKING, Any, NoReturn
import uuid

from filelock import FileLock, Timeout

from dimos.constants import (
    CONFIG_DIR,
    DIMOS_PROJECT_ROOT,
    IS_CHECKOUT,
    RUNTIME_DIR,
    STATE_DIR,
    WRITE_ROOT,
)
from dimos.core.run_registry import is_pid_alive
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.hosted.daemon import HostDaemon

logger = setup_logger()

UNIT_NAME = "dimos-host.service"
HOST_ID_PATH = STATE_DIR / "hosted" / "host_id"
HOST_FILE = RUNTIME_DIR / "host.json"
# Held by the running daemon for its lifetime; the record is only trusted while it is.
LOCK_FILE = RUNTIME_DIR / "host.lock"
LOG_FILE = RUNTIME_DIR / "host.log"
# Above 2 x HostConfig.stop_timeout: the daemon terminates, then kills, its fragments first.
STOP_TIMEOUT = 40.0


@dataclass(frozen=True, slots=True)
class HostRecord:
    """What the running local daemon leaves for the CLI and doctors."""

    host_id: str
    name: str
    pid: int
    listen: tuple[str, ...]
    client_endpoint: str


def load_host_id(path: Path = HOST_ID_PATH) -> str:
    """This machine's persistent Host ID, created on first use."""
    try:
        host_id = path.read_text().strip()
    except FileNotFoundError:
        path.parent.mkdir(parents=True, exist_ok=True)
        host_id = uuid.uuid4().hex
        try:
            with path.open("x") as identity_file:
                identity_file.write(f"{host_id}\n")
        except FileExistsError:
            host_id = path.read_text().strip()
    if not host_id:
        raise ValueError(f"Host identity file is empty: {path}")
    return host_id


def _git(*args: str) -> str:
    return subprocess.run(
        ["git", "-C", str(DIMOS_PROJECT_ROOT), *args], capture_output=True, text=True, check=True
    ).stdout


@lru_cache(maxsize=1)
def code_revision() -> str:
    """The commit this checkout runs, plus a digest of its uncommitted diff; else the package version."""
    if not IS_CHECKOUT:
        return package_version("dimos")
    try:
        commit = _git("rev-parse", "HEAD").strip()
        # Full blob ids: git shortens them by repo size, so the same change hashed differently per clone.
        diff = _git("diff", "HEAD", "--full-index", "--no-ext-diff", "--no-color")
    except (OSError, subprocess.CalledProcessError):
        return package_version("dimos")
    return f"{commit}+{hashlib.sha256(diff.encode()).hexdigest()[:8]}" if diff else commit


def sync_checkout(branch: str, commit: str) -> None:
    """Fetch, check out ``branch`` and fast-forward it to ``commit``, then restart into it."""
    try:
        _git("fetch", "origin")
        if branch:
            _git("checkout", branch)
            _git("merge", "--ff-only", commit)
        else:
            _git("checkout", "--detach", commit)
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(f"git {' '.join(exc.cmd[3:])}: {exc.stderr.strip()}") from None
    # Give the RPC reply time to leave before this daemon goes down.
    threading.Timer(1.0, _restart_detached).start()


def _restart_detached() -> None:
    """Restart this Host from outside it: through its unit, or a fresh `dimos host restart`."""
    if installed():
        subprocess.Popen(["systemctl", "--user", "--no-block", "restart", UNIT_NAME])
    else:
        subprocess.Popen(
            [dimos_executable(), "host", "restart"],
            start_new_session=True,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


def unit_path() -> Path:
    return Path.home() / ".config" / "systemd" / "user" / UNIT_NAME


@contextmanager
def host_lock() -> Iterator[None]:
    """Be this machine's one Host daemon for the block, or raise if another is."""
    LOCK_FILE.parent.mkdir(parents=True, exist_ok=True)
    lock = FileLock(LOCK_FILE, timeout=0)
    try:
        lock.acquire()
    except Timeout:
        raise RuntimeError("A Host daemon is already running on this machine") from None
    try:
        yield
    finally:
        lock.release()


def _locked() -> bool:
    """Whether some process holds the Host lock."""
    if not LOCK_FILE.exists():
        return False
    try:
        with FileLock(LOCK_FILE, timeout=0):
            return False
    except Timeout:
        return True


def write_host_file(record: HostRecord) -> None:
    HOST_FILE.parent.mkdir(parents=True, exist_ok=True)
    HOST_FILE.with_suffix(".tmp").write_text(json.dumps(asdict(record)))
    HOST_FILE.with_suffix(".tmp").replace(HOST_FILE)


def local_host() -> HostRecord | None:
    """The running local daemon's record, if any."""
    if not _locked():
        return None
    try:
        info = json.loads(HOST_FILE.read_text())
        return HostRecord(**{**info, "listen": tuple(info["listen"])})
    except (OSError, ValueError, TypeError, KeyError):
        return None


def run_foreground(daemon: HostDaemon, stop: threading.Event) -> None:
    """Run ``daemon`` as this machine's Host: hold the lock and leave the record."""
    with host_lock():
        record = HostRecord(
            daemon.host_id,
            daemon.config.name,
            os.getpid(),
            tuple(daemon.listen),
            daemon.client_endpoint,
        )
        write_host_file(record)
        try:
            daemon.run(stop)
        finally:
            HOST_FILE.unlink(missing_ok=True)


def dimos_executable() -> str:
    """This venv's dimos entry point, absolute."""
    return str(Path(sys.executable).with_name("dimos"))


def render_unit(executable: str, working_directory: Path) -> str:
    # systemd does not inherit an XDG_CONFIG_HOME set by the installing shell or .env.
    config_env = ""
    if not IS_CHECKOUT:
        setting = f"XDG_CONFIG_HOME={CONFIG_DIR.parent}".replace("%", "%%")
        config_env = f"Environment={json.dumps(setting, ensure_ascii=False)}\n"
    return f"""[Unit]
Description=DimOS Host daemon (zenoh router + fragment supervisor)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart={executable} host start --foreground
WorkingDirectory={str(working_directory).replace("%", "%%")}
{config_env}# The venv's tools (dimos-viewer, rerun) are spawned by name.
Environment=PATH={Path(executable).parent}:/usr/local/bin:/usr/bin:/bin
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=45

[Install]
WantedBy=default.target
"""


Run = Callable[[list[str]], subprocess.CompletedProcess[str]]

_INACTIVE_UNIT_STATES = frozenset(
    {"inactive", "failed", "activating", "deactivating", "maintenance", "unknown"}
)


def _systemctl(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(["systemctl", "--user", *args], capture_output=True, text=True)


def _raise_systemctl_error(args: list[str], result: subprocess.CompletedProcess[str]) -> NoReturn:
    detail = (result.stderr or "").strip() or (result.stdout or "").strip()
    command = f"systemctl --user {' '.join(args)}"
    message = (
        f"{command}: {detail}" if detail else f"{command} exited with status {result.returncode}"
    )
    raise RuntimeError(message)


def _run_systemctl(run: Run, args: list[str]) -> subprocess.CompletedProcess[str]:
    result = run(args)
    if result.returncode != 0:
        _raise_systemctl_error(args, result)
    return result


def _probe_unit(run: Run) -> tuple[bool, str]:
    args = ["is-active", UNIT_NAME]
    result = run(args)
    state = (result.stdout or "").strip()
    if result.returncode == 0:
        return True, state or "active"
    if (
        result.returncode > 0
        and state in _INACTIVE_UNIT_STATES
        and not (result.stderr or "").strip()
    ):
        return False, state
    _raise_systemctl_error(args, result)


def unit_current() -> bool:
    """Whether the installed unit is what ``install`` would write now."""
    return unit_path().read_text() == render_unit(dimos_executable(), WRITE_ROOT)


def install(run: Run = _systemctl) -> Path:
    path = unit_path()
    previous = path.read_bytes() if path.exists() else None
    path.parent.mkdir(parents=True, exist_ok=True)
    WRITE_ROOT.mkdir(parents=True, exist_ok=True)
    path.write_text(render_unit(dimos_executable(), WRITE_ROOT))
    reloaded = False
    try:
        _run_systemctl(run, ["daemon-reload"])
        reloaded = True
        _run_systemctl(run, ["enable", UNIT_NAME])
    except Exception as exc:
        rollback_error: Exception | None = None
        try:
            if previous is None:
                path.unlink(missing_ok=True)
            else:
                path.write_bytes(previous)
            if reloaded:
                _run_systemctl(run, ["daemon-reload"])
        except Exception as err:
            rollback_error = err
        if rollback_error is not None:
            raise RuntimeError(f"{exc} (rollback failed: {rollback_error})") from exc
        raise
    if _probe_unit(run)[0]:
        _run_systemctl(run, ["restart", UNIT_NAME])
    return path


def uninstall(run: Run = _systemctl) -> None:
    if not installed():
        return
    _run_systemctl(run, ["disable", "--now", UNIT_NAME])
    unit_path().unlink(missing_ok=True)
    _run_systemctl(run, ["daemon-reload"])


def installed() -> bool:
    return unit_path().exists()


def enabled(run: Run = _systemctl) -> bool:
    return run(["is-enabled", UNIT_NAME]).returncode == 0


def _unit_active(run: Run) -> bool:
    return installed() and _probe_unit(run)[0]


def start(run: Run = _systemctl, spawn: Callable[..., Any] = subprocess.Popen) -> str:
    """Start the Host through its unit if installed, else detached; the daemon writes its record."""
    if (record := local_host()) is not None:
        return f"already running (pid {record.pid})"
    if installed():
        _run_systemctl(run, ["start", UNIT_NAME])
        return f"started {UNIT_NAME}"
    WRITE_ROOT.mkdir(parents=True, exist_ok=True)
    LOG_FILE.parent.mkdir(parents=True, exist_ok=True)
    with LOG_FILE.open("ab") as log:
        process = spawn(
            [dimos_executable(), "host", "start", "--foreground"],
            cwd=WRITE_ROOT,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    return f"started (pid {process.pid}), log {LOG_FILE}"


def stop(run: Run = _systemctl, timeout: float = STOP_TIMEOUT) -> str:
    if _unit_active(run):
        _run_systemctl(run, ["stop", UNIT_NAME])
        return f"stopped {UNIT_NAME}"
    record = local_host()
    if record is None:
        return "not running"
    os.kill(record.pid, signal.SIGINT)
    deadline = time.monotonic() + timeout
    while is_pid_alive(record.pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    if is_pid_alive(record.pid):
        os.kill(record.pid, signal.SIGKILL)
    HOST_FILE.unlink(missing_ok=True)
    return f"stopped (pid {record.pid})"


def restart(run: Run = _systemctl) -> str:
    if installed():
        _run_systemctl(run, ["restart", UNIT_NAME])
        return f"restarted {UNIT_NAME}"
    stop(run)
    return start(run)


def status(run: Run = _systemctl) -> str:
    if installed():
        return f"{_probe_unit(run)[1]} ({UNIT_NAME})"
    record = local_host()
    return f"running (pid {record.pid})" if record is not None else "not running"
