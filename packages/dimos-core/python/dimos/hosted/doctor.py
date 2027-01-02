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

"""Health checks for this machine's Host setup, in the order ``--fix`` should apply them."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from contextlib import ExitStack
from dataclasses import dataclass
import getpass
import re
import socket
import subprocess
import time

from dimos.hosted import machine
from dimos.hosted.config import HostConfig
from dimos.hosted.discovery import probe


@dataclass(frozen=True, slots=True)
class Skipped:
    reason: str


@dataclass(frozen=True, slots=True)
class Check:
    description: str
    # None when fine, a reason when skipped, else what is wrong.
    check: Callable[[], str | Skipped | None]
    fix: Callable[[], None] | None = None
    # A failing warning is reported but does not fail the doctor run.
    warning: bool = False


@dataclass(frozen=True, slots=True)
class Result:
    description: str
    ok: bool
    error: str | None = None
    # None: not attempted; otherwise what the fix did.
    fix_note: str | None = None
    warning: bool = False
    skip_reason: str | None = None


def _config() -> str | None:
    HostConfig()
    return None


def _identity() -> str | None:
    return None if machine.load_host_id() else "empty Host identity"


def port_free(host: str, port: int) -> bool:
    bind_host = host.strip("[]") or "0.0.0.0"
    with socket.socket(socket.AF_INET6 if ":" in bind_host else socket.AF_INET) as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind((bind_host, port))
        except OSError:
            return False
    return True


def _port() -> str | None:
    """The daemon is the machine's router on its port; anything else there blocks it."""
    first = HostConfig().listen_endpoints[0].partition("#")[0]
    host, _, port = first.partition("/")[2].rpartition(":")
    local = machine.local_host()
    if local is not None and any(e.partition("#")[0].endswith(f":{port}") for e in local.listen):
        return None
    if port_free(host, int(port)):
        return None
    out = subprocess.run(
        ["ss", "-ltnpH", f"sport = :{port}"], capture_output=True, text=True
    ).stdout
    owner = re.search(r'users:\(\("([^"]+)",pid=(\d+)', out)
    who = f"{owner.group(1)} (pid {owner.group(2)})" if owner else "another user's process"
    return f"port {port} is held by {who}, not a dimos Host"


def _revision() -> str | None:
    """Hosts match on the commit, plus the digest of the uncommitted diff, so clean is best."""
    revision = machine.code_revision()
    if re.fullmatch(r"[0-9a-f]{40}", revision):
        return None
    if "+" in revision:
        return f"uncommitted changes ({revision[-8:]}); every Host needs the same ones"
    return f"not a commit: {revision}"


def _unit_installed() -> str | None:
    return None if machine.enabled() else "not installed"


def _unit_current() -> str | Skipped | None:
    if not machine.installed():
        return Skipped("unit not installed")
    return None if machine.unit_current() else "stale unit file"


def _linger() -> str | Skipped | None:
    if not machine.installed():
        return Skipped("unit not installed")
    user = getpass.getuser()
    out = subprocess.run(
        ["loginctl", "show-user", user, "-p", "Linger"], capture_output=True, text=True
    ).stdout
    return None if "Linger=yes" in out else f"run: sudo loginctl enable-linger {user}"


def _running() -> str | None:
    local = machine.local_host()
    if local is None:
        return "no local Host"
    return None if probe(local.client_endpoint) is not None else "the local Host does not answer"


def _running_revision() -> str | Skipped | None:
    local = machine.local_host()
    if local is None:
        return Skipped("no local Host")
    found = probe(local.client_endpoint)
    if found is None:
        return Skipped("the local Host does not answer")
    mine = [h for h in found.hosts if h.host_id == local.host_id]
    revision = machine.code_revision()
    if mine and mine[0].revision == revision:
        return None
    return (
        f"Host serves {mine[0].revision[:10] if mine else 'unknown'}, checkout is {revision[:10]}"
    )


def _wait(check: Callable[[], str | Skipped | None], timeout: float = 30.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = check()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        if result is None:
            return
        time.sleep(min(1.0, remaining))
    raise TimeoutError(f"Host did not recover within {timeout:g}s")


def _install(guard: machine.UnitGuard | None = None) -> None:
    machine.install(guard=guard)


def _start() -> None:
    machine.start()
    _wait(_running)


def _restart(guard: machine.UnitGuard | None = None) -> None:
    machine.restart(guard=guard)
    _wait(_running_revision)


def _reachable() -> str | None:
    """Other machines can only link to a Host that listens beyond loopback."""
    endpoints = [e.partition("#")[0] for e in HostConfig().listen_endpoints]
    if all("/127." in e or "/[::1]" in e for e in endpoints):
        return "Only this machine can reach it: dimos host config listen=iface/<name>"
    return None


CHECKS: tuple[Check, ...] = (
    Check("Host config (HOST__* in the environment or .env) is valid", _config),
    Check("Host identity is readable", _identity),
    Check("The configured Host port is free or held by this Host", _port),
    Check("Other machines can reach this Host", _reachable, warning=True),
    Check("Code revision is a clean git commit, so Hosts can match on it", _revision, warning=True),
    Check("The dimos-host systemd user unit is installed and enabled", _unit_installed, _install),
    Check("The installed systemd unit matches this checkout", _unit_current, _install),
    Check("Lingering is on, so the unit starts at boot without a login", _linger, warning=True),
    Check("The local Host is running and answers on its router", _running, _start),
    Check("The running Host serves this checkout's code revision", _running_revision, _restart),
)


def _run_check(check: Check) -> str | Skipped | Exception | None:
    try:
        return check.check()
    except Exception as exc:
        # Only a diagnosis returned by the check can authorize its repair.
        return exc


def run(checks: Iterable[Check] = CHECKS, fix: bool = False) -> list[Result]:
    """Run every check; with ``fix``, fix the failing ones that can and check again.

    A fix that raised fails its check whatever the second look finds: a refused restart
    can leave the unit file current, or the Host gone so the check is skipped.
    Install at most once. If the unit changes under us, keep checking but never
    install, start or restart that name again in this run.
    """
    with ExitStack() as files:
        return _run_checks(checks, fix, files)


def _run_checks(checks: Iterable[Check], fix: bool, files: ExitStack) -> list[Result]:
    results = []
    install_attempted = False
    unit_changed = False
    guard = None
    for check in checks:
        service = fix and check.fix in (_install, _start, _restart)
        try:
            if service and guard is None and not unit_changed:
                guard = machine.UnitGuard(files)
            error = _run_check(check)
        except (OSError, RuntimeError) as exc:
            # A failed initial lookup gives us no unit to authorize later repairs.
            unit_changed = True
            error = exc
        note = None
        fix_failed = False
        repair = check.fix if fix and isinstance(error, str) else None
        if unit_changed and service and repair is not None:
            note = "unit verification failed"
        elif repair is _install and install_attempted:
            note = "install already attempted"
        elif repair is not None:
            try:
                if service and guard is not None:
                    guard.verify()
                if repair is _install:
                    install_attempted = True
                    _install(guard)
                elif repair is _restart:
                    _restart(guard)
                else:
                    repair()
            except Exception as exc:
                note = f"fix failed: {type(exc).__name__}: {exc}"
                fix_failed = True
                if isinstance(exc, machine.UnitChangedError):
                    unit_changed = True
            error = _run_check(check)
            if not fix_failed:
                note = "fixed" if error is None else "fix attempted"
            if isinstance(error, Skipped):
                # A skipped recheck cannot confirm a fix. Keep its reason as the error.
                error = error.reason
        elif fix and isinstance(error, (str, Exception)):
            note = "no automatic fix"
        if isinstance(error, Exception):
            if isinstance(error, machine.UnitChangedError):
                unit_changed = True
            error = f"{type(error).__name__}: {error}"
        # A successful rollback can leave the original, stale checkout installed.
        # A missing unit is different: a guarded detached restart is still valid.
        if check.check is _unit_current and isinstance(error, str):
            unit_changed = True
        results.append(
            Result(
                description=check.description,
                ok=error is None and not fix_failed,
                error=error if isinstance(error, str) else None,
                fix_note=note,
                warning=check.warning,
                skip_reason=error.reason if isinstance(error, Skipped) else None,
            )
        )
    return results
