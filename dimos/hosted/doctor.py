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
from functools import cache
import getpass
from ipaddress import IPv4Address, IPv6Address, ip_address
import re
import socket
import subprocess
import time

import psutil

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


def port_free(host: str, port: int, kind: int = socket.SOCK_STREAM) -> bool:
    """Return False only for contention. Other bind errors cannot establish an owner."""
    bind_host = host.strip("[]") or "0.0.0.0"
    family = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
    with socket.socket(family, kind) as probe:
        if kind == socket.SOCK_STREAM:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind((bind_host, port))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                raise
            return False
    return True


def _listeners(port: str) -> str:
    """A failed lookup cannot establish ownership, even if it produced partial output."""
    try:
        result = subprocess.run(
            ["ss", "-ltnpH", f"sport = :{port}"], capture_output=True, text=True
        )
    except (OSError, UnicodeError):
        return ""
    if result.returncode or (result.stderr or "").strip():
        return ""
    return result.stdout or ""


def _listener_owner(rows: str, host: str, port: str, iface: str | None) -> str | None:
    """Name a process only when all matching listeners identify the same owner."""
    address, _, zone = host.strip("[]").partition("%")
    if zone and iface and zone != iface:
        return None
    scope = iface or zone
    owners: set[tuple[str, str]] = set()
    try:
        target = ip_address(address)
        for row in rows.splitlines():
            fields = row.split(maxsplit=5)
            if len(fields) < 5 or fields[0] != "LISTEN":
                return None
            local, _, number = fields[3].rpartition(":")
            if number != port:
                continue
            # Keep the device in e.g. 0.0.0.0%eth0:7447. A bare * has no known family.
            addr, _, device = local.partition("%")
            listener = ip_address(addr.strip("[]"))
            if listener.version != target.version:
                continue
            if listener != target and not (listener.is_unspecified or target.is_unspecified):
                continue
            if device and device.removesuffix("]") != scope:
                if not scope:
                    return None
                continue
            if len(fields) < 6:
                return None
            users = re.fullmatch(r"users:\(\((.+)\)\)", fields[5])
            if not users:
                return None
            for entry in users[1].split("),("):
                owner = re.fullmatch(r'"([^"]+)",pid=(\d+),fd=\d+', entry)
                if not owner:
                    return None
                owners.add((owner[1], owner[2]))
    except ValueError:
        return None
    if len(owners) != 1:
        return None
    name, pid = owners.pop()
    return f"{name} (pid {pid})"


def _parse_listener(endpoint: str) -> tuple[str, str, int, str | None]:
    address, _, options = endpoint.partition("#")
    protocol, _, locator = address.partition("/")
    host, _, port = locator.rpartition(":")
    iface = dict(option.partition("=")[::2] for option in options.split(";") if option).get("iface")
    return protocol, host or "0.0.0.0", int(port), iface


def _listener_addresses(host: str, kind: int) -> list[str]:
    """Use the same numeric targets for coverage and bind, even for a multi-address name."""
    try:
        ip_address(host.strip("[]"))
        return [host]
    except ValueError:
        pass
    targets: list[str] = []
    for info in socket.getaddrinfo(host, None, type=kind):
        address = info[4]
        target = str(address[0])
        if len(address) == 4 and address[3]:
            target += f"%{address[3]}"
        if target not in targets:
            targets.append(target)
    if not targets:
        raise ValueError(f"no addresses for {host}")
    return targets


def _port() -> str | None:
    """Check each configured address the running local Host does not already serve."""
    endpoints = HostConfig().listen_endpoints
    if not endpoints:
        return "Host needs a listen endpoint"
    local = machine.local_host()
    owned = local.listen if local else ()
    owned_ports: set[int] = set()
    listeners: dict[tuple[str, int], list[tuple[str, str | None]]] = {}
    for endpoint in owned:
        try:
            protocol, host, number, iface = _parse_listener(endpoint)
        except ValueError:
            continue
        if 0 < number <= 65535:
            owned_ports.add(number)
            listeners.setdefault((protocol, number), []).append((host, iface))

    @cache
    def interfaces() -> dict[str, set[IPv4Address | IPv6Address]] | str:
        # Share one snapshot (including a failed lookup) across all targets in this check.
        try:
            return {
                name: {
                    ip_address(addr.address)
                    for addr in addresses
                    if addr.family in (socket.AF_INET, socket.AF_INET6)
                }
                for name, addresses in psutil.net_if_addrs().items()
            }
        except (OSError, ValueError, psutil.Error) as error:
            return str(error)

    addresses_for = cache(_listener_addresses)

    def covers(host: str, device: str | None, target: str, iface: str | None, kind: int) -> bool:
        try:
            # A recorded name with several addresses does not tell us which one was bound.
            (resolved,) = addresses_for(host, kind)
            listener = ip_address(resolved.strip("[]"))
            address = ip_address(target.strip("[]"))
        except (OSError, ValueError):
            return False
        if listener.version != address.version:
            return False
        # A bracketed literal and a target expanded from #iface name the same zone.
        zone = address.scope_id if isinstance(address, IPv6Address) else None
        scope = device or iface or zone
        if (iface and iface != scope) or (zone and zone != scope):
            return False
        if listener != address and not listener.is_unspecified:
            return False
        if not scope and (listener == address or address.is_loopback):
            return True
        local_addresses = interfaces()
        if isinstance(local_addresses, str):
            return False
        if scope:
            return address in local_addresses.get(scope, ())
        return any(address in addresses for addresses in local_addresses.values())

    snapshots: dict[str, str] = {}
    problems = []
    for endpoint in endpoints:
        if endpoint in owned:
            continue
        try:
            protocol, host, number, iface = _parse_listener(endpoint)
            port = str(number)
            kind = {"tcp": socket.SOCK_STREAM, "udp": socket.SOCK_DGRAM}.get(protocol)
            if kind is None:
                raise ValueError(f"unsupported protocol {protocol!r}")
            if iface and host in ("0.0.0.0", "[::]", "::"):
                # Unlike a client dialing one address, the router listens on the whole interface.
                version = ip_address(host.strip("[]")).version
                local_addresses = interfaces()
                if isinstance(local_addresses, str):
                    raise ValueError(local_addresses)
                hosts = sorted(
                    str(addr) for addr in local_addresses.get(iface, ()) if addr.version == version
                )
                if not hosts:
                    raise ValueError(
                        f"Interface {iface!r} has no IPv{version} address to reach this Host on"
                    )
            else:
                hosts = addresses_for(host, kind)
        except (OSError, ValueError) as error:
            problems.append(f"{endpoint}: {error}")
            continue
        for target in hosts:
            if any(
                covers(listener, device, target, iface, kind)
                for listener, device in listeners.get((protocol, number), ())
            ):
                continue
            try:
                if port_free(target, number, kind):
                    continue
            except (OSError, ValueError, OverflowError) as error:
                if isinstance(error, OSError) and error.errno == errno.EADDRNOTAVAIL:
                    problems.append(f"address {target} unavailable for port {port}: {error}")
                else:
                    problems.append(f"cannot bind port {port} on {target}: {error}")
                continue
            # A port-only lookup can name this Host on another address.
            owner = None
            if number not in owned_ports and protocol == "tcp":
                if port not in snapshots:
                    snapshots[port] = _listeners(port)
                owner = _listener_owner(snapshots[port], target, port, iface)
            if owner:
                problems.append(f"port {port} on {target} is held by {owner}")
            else:
                problems.append(f"port {port} is in use on {target}")
    return ", ".join(problems) or None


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
