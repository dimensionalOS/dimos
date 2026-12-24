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
from contextlib import ExitStack, contextmanager
from dataclasses import asdict, dataclass
from functools import lru_cache
import hashlib
from importlib.metadata import version as package_version
import json
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import threading
import time
from typing import TYPE_CHECKING, Any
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
    from typing import BinaryIO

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
        return package_version("dimos-core")
    try:
        commit = _git("rev-parse", "HEAD").strip()
        # Full blob ids: git shortens them by repo size, so the same change hashed differently per clone.
        diff = _git("diff", "HEAD", "--full-index", "--no-ext-diff", "--no-color")
    except (OSError, subprocess.CalledProcessError):
        return package_version("dimos-core")
    return f"{commit}+{hashlib.sha256(diff.encode()).hexdigest()[:8]}" if diff else commit


def sync_checkout(branch: str, commit: str) -> None:
    """Fetch, check out ``branch`` and fast-forward it to ``commit``, then restart into it."""
    # Reject an unsafe service entry before advancing a checkout we cannot restart.
    installed()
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

# A transition still belongs to the manager, even if there is no running process yet.
_ACTIVE = {"active", "reloading", "refreshing"}
_INACTIVE = {"inactive", "failed"}
_TRANSITION = {"activating", "deactivating", "maintenance"}


def _systemctl(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(["systemctl", "--user", *args], capture_output=True, text=True)


def _run_systemctl(run: Run, args: list[str]) -> None:
    result = run(args)
    if result.returncode:
        detail = (result.stderr or "").strip() or (result.stdout or "").strip()
        reason = detail or f"exited with status {result.returncode}"
        raise RuntimeError(f"systemctl --user {' '.join(args)}: {reason}")


def _probe_unit(run: Run) -> str:
    """Require agreement between the state and exit status for this single unit."""
    result = run(["is-active", UNIT_NAME])
    state = (result.stdout or "").strip()
    error = (result.stderr or "").strip()
    if not error:
        if result.returncode == 0 and state in _ACTIVE:
            return state
        if result.returncode == 3 and (state in _INACTIVE or state in _TRANSITION):
            return state
    raise _invalid_probe("is-active", result)


def _invalid_probe(command: str, result: subprocess.CompletedProcess[str]) -> RuntimeError:
    detail = (result.stderr or "").strip() or (result.stdout or "").strip() or "empty reply"
    return RuntimeError(
        f"systemctl --user {command} {UNIT_NAME}: {detail} "
        f"(invalid probe, exit {result.returncode})"
    )


def unit_current() -> bool:
    """Whether the installed unit is what ``install`` would write now."""
    return unit_path().read_text() == render_unit(dimos_executable(), WRITE_ROOT)


def _write_unit(unit: BinaryIO, contents: bytes) -> None:
    unit.seek(0)
    unit.write(contents)
    unit.truncate()
    unit.flush()  # The manager must see the whole file before reload.


class UnitGuard:
    """Keep the first unit open across doctor's checks, including blocking probes."""

    def __init__(self, files: ExitStack) -> None:
        self.files = files
        path = unit_path()
        self.unit: BinaryIO | None = (
            files.enter_context(path.open("rb")) if _unit_file_exists(path) else None
        )
        self.contents = self.unit.read() if self.unit is not None else None

    def verify(self) -> None:
        _verify_unit(unit_path(), self.unit, self.contents)


def install(run: Run = _systemctl, *, guard: UnitGuard | None = None) -> Path:
    path = unit_path()
    exists = _unit_file_exists(path) if guard is None else guard.unit is not None
    path.parent.mkdir(parents=True, exist_ok=True)
    WRITE_ROOT.mkdir(parents=True, exist_ok=True)
    contents = render_unit(dimos_executable(), WRITE_ROOT).encode()
    with ExitStack() as files:
        owner = files if guard is None else guard.files
        unit = owner.enter_context(path.open("r+b" if exists else "x+b"))
        previous = unit.read() if exists else None
        if exists and guard is not None:
            guard.verify()
        _write_unit(unit, contents)

        reloaded = False
        try:
            _run_systemctl(run, ["daemon-reload"])
            reloaded = True
            _verify_unit(path, unit, contents)
            _run_systemctl(run, ["enable", UNIT_NAME])
        except UnitChangedError:
            # A replacement belongs to someone else, including during rollback.
            raise
        except Exception as exc:
            try:
                _verify_unit(path, unit, contents)
                if previous is None:
                    path.unlink()
                else:
                    _write_unit(unit, previous)
                if reloaded:
                    _run_systemctl(run, ["daemon-reload"])
                    _verify_unit(path, unit, previous)
            except Exception as err:
                # We cannot rely on the manager and disk agreeing after a failed rollback.
                raise UnitChangedError(f"{exc} (rollback failed: {err})") from exc
            raise

        _verify_unit(path, unit, contents)
        if guard is not None:
            # Enable committed this install. Rollback above retains the original expectation.
            guard.unit = unit
            guard.contents = contents
        action = "status probe"
        try:
            state = _probe_unit(run)
            if state in _ACTIVE:
                _verify_unit(path, unit, contents)
                action = "restart"
                _run_systemctl(run, ["restart", UNIT_NAME])
        except UnitChangedError:
            raise
        except Exception as exc:
            _verify_unit(path, unit, contents, failure=exc)
            raise RuntimeError(
                f"{path} is installed and enabled, but {action} failed: {exc}"
            ) from exc
        _verify_unit(path, unit, contents)
    return path


def uninstall(run: Run = _systemctl) -> Path | None:
    """Return the removed unit path, or None if it was already absent."""
    path = unit_path()
    if not _unit_file_exists(path):
        return None
    with path.open("rb") as unit:
        contents = unit.read()
        _run_systemctl(run, ["disable", "--now", UNIT_NAME])
        try:
            if _unit_file_exists(path, expected=(unit, contents)):
                path.unlink(missing_ok=True)
        except (RuntimeError, OSError) as exc:
            raise RuntimeError(
                f"systemd accepted disable --now for {UNIT_NAME}. Failed to remove {path}: {exc}"
            ) from exc
    try:
        _run_systemctl(run, ["daemon-reload"])
    except (RuntimeError, OSError) as exc:
        raise RuntimeError(f"{path} was removed, but reload failed: {exc}") from exc
    return path


def installed() -> bool:
    return _unit_file_exists(unit_path())


def _unit_file_exists(path: Path, *, expected: tuple[BinaryIO, bytes] | None = None) -> bool:
    # Inspect the entry itself. Following a dangling link would report a missing unit.
    try:
        entry = path.stat(follow_symlinks=False)
    except FileNotFoundError:
        return False
    except OSError as exc:
        raise RuntimeError(f"Cannot check {path}: {exc}") from exc
    if not stat.S_ISREG(entry.st_mode) or entry.st_nlink != 1:
        raise RuntimeError(f"Cannot use {path}: expected a regular file without links")
    if expected is not None:
        # Holding the file open across systemctl also prevents reuse of its inode.
        unit, contents = expected
        unit.seek(0)
        if not os.path.samestat(entry, os.fstat(unit.fileno())) or unit.read() != contents:
            raise RuntimeError(f"{path} changed since it was checked")
    return True


class UnitChangedError(RuntimeError):
    """The manager's reply could not be tied to the original unit file."""


def _verify_unit(
    path: Path, unit: BinaryIO | None, contents: bytes | None, *, failure: Exception | None = None
) -> None:
    """Check the same open file and bytes, or continued absence."""
    try:
        if unit is None or contents is None:
            if _unit_file_exists(path):
                raise RuntimeError(f"{path} appeared unexpectedly")
        elif not _unit_file_exists(path, expected=(unit, contents)):
            raise RuntimeError(f"{path} disappeared since it was checked")
    except (RuntimeError, OSError) as exc:
        reason = str(exc) if failure is None else f"{failure} ({exc})"
        raise UnitChangedError(reason) from exc


def enabled(run: Run = _systemctl) -> bool:
    path = unit_path()
    if not _unit_file_exists(path):
        return False
    with path.open("rb") as unit:
        contents = unit.read()
        try:
            result = run(["is-enabled", UNIT_NAME])
        except Exception as exc:
            # Even a failed probe can leave a different file for doctor's next check.
            _verify_unit(path, unit, contents, failure=exc)
            raise
        _verify_unit(path, unit, contents)

    # Only a confirmed disabled unit warrants reinstalling it under doctor --fix.
    state = (result.stdout or "").strip()
    if not (result.stderr or "").strip():
        if result.returncode == 0 and state in {"enabled", "enabled-runtime"}:
            return True
        if result.returncode == 1 and state == "disabled":
            return False
    raise _invalid_probe("is-enabled", result)


def _unit_active(run: Run) -> bool:
    if not installed():
        return False
    state = _probe_unit(run)
    if state in _TRANSITION:
        raise RuntimeError(f"{UNIT_NAME} is {state}. Retry `dimos host stop` when it settles.")
    return state in _ACTIVE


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


def restart(run: Run = _systemctl, *, guard: UnitGuard | None = None) -> str:
    if installed():
        _run_systemctl(run, ["restart", UNIT_NAME])
        return f"restarted {UNIT_NAME}"
    stop(run)
    if guard is not None:
        # A unit may have appeared while the detached Host was stopping.
        guard.verify()
    return start(run)


def status(run: Run = _systemctl) -> str:
    if installed():
        state = _probe_unit(run)
        unit = f"{state} ({UNIT_NAME})"
        # A foreground Host can still hold the lock beside an inactive unit.
        if state not in _ACTIVE and (record := local_host()) is not None:
            return f"running (pid {record.pid}), {unit}"
        return unit
    record = local_host()
    return f"running (pid {record.pid})" if record is not None else "not running"
