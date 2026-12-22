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
from dataclasses import dataclass
import errno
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
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            return False
    return True


def _port_owner(host: str, port: int) -> str:
    """Only name a process for a single unambiguous listener on this address."""
    try:
        result = subprocess.run(
            ["ss", "-ltnpH", f"sport = :{port}"], capture_output=True, text=True
        )
    except (OSError, UnicodeError):
        return "unknown"
    if result.returncode:
        return "unknown"

    matches = []
    for line in result.stdout.splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) >= 4 and fields[0] == "LISTEN" and fields[3] == f"{host}:{port}":
            matches.append(fields)
    if len(matches) != 1 or len(matches[0]) != 6:
        return "unknown"
    owner = re.fullmatch(r'users:\(\("([^"]+)",pid=(\d+)(?:,fd=\d+)?\)\)', matches[0][5].strip())
    return f"{owner.group(1)} (pid {owner.group(2)})" if owner else "unknown"


def _address(endpoint: str) -> tuple[str, str]:
    host, _, port = endpoint.partition("#")[0].partition("/")[2].rpartition(":")
    return host or "0.0.0.0", port


def _port() -> str | None:
    endpoints = HostConfig().listen_endpoints
    if not endpoints:
        return "no Host listen endpoint configured"
    local = machine.local_host()
    held = [_address(listener) for listener in local.listen] if local is not None else []
    errors = []
    for endpoint in endpoints:
        host, port = _address(endpoint)
        # Before a restart, switching between a specific address and the wildcard
        # can hit the running Host's own socket. Still probe other specific addresses.
        if any(
            port == bound_port and (host == bound_host or "0.0.0.0" in (host, bound_host))
            for bound_host, bound_port in held
        ):
            continue
        try:
            number = int(port)
            if not port_free(host, number):
                errors.append(f"{endpoint} is in use (owner: {_port_owner(host, number)})")
        except (OSError, ValueError, OverflowError) as exc:
            errors.append(f"cannot bind {endpoint}: {exc}")
    return "; ".join(errors) or None


def _revision() -> str | None:
    """Hosts match on the commit, plus the digest of the uncommitted diff, so clean is best."""
    revision = machine.code_revision()
    if re.fullmatch(r"[0-9a-f]{40}", revision):
        return None
    if "+" in revision:
        return f"uncommitted changes ({revision[-8:]}); every Host needs the same ones"
    return f"not a commit: {revision}"


def _unit_installed() -> str | None:
    return None if machine.installed() and machine.enabled() else "not installed"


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
    while check() is not None and time.monotonic() < deadline:
        time.sleep(1.0)


def _install() -> None:
    machine.install()


def _start() -> None:
    machine.start()
    _wait(_running)


def _restart() -> None:
    machine.restart()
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


def _run_check(check: Check) -> str | Skipped | None:
    try:
        return check.check()
    except Exception as exc:
        return f"{type(exc).__name__}: {exc}"


def run(checks: Iterable[Check] = CHECKS, fix: bool = False) -> list[Result]:
    """Run every check; with ``fix``, fix the failing ones that can and check again."""
    results = []
    for check in checks:
        error = _run_check(check)
        note = None
        if isinstance(error, str) and fix:
            if check.fix is None:
                note = "no automatic fix"
            else:
                try:
                    check.fix()
                    note = "fixed"
                except Exception as exc:
                    note = f"fix failed: {type(exc).__name__}: {exc}"
                error = _run_check(check)
        results.append(
            Result(
                description=check.description,
                ok=error is None,
                error=error if isinstance(error, str) else None,
                fix_note=note,
                warning=check.warning,
                skip_reason=error.reason if isinstance(error, Skipped) else None,
            )
        )
    return results
