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


def port_free(
    host: str, port: int, kind: int = socket.SOCK_STREAM, iface: str | None = None
) -> bool | Skipped:
    """Return False only for contention. Never substitute an unscoped bind for a device probe."""
    device_binding = None
    if iface:
        option = getattr(socket, "SO_BINDTODEVICE", None)
        if option is None:
            return Skipped("SO_BINDTODEVICE unavailable")
        device_binding = (option, iface.encode() + b"\0")
    bind_host = host.strip("[]") or "0.0.0.0"
    family = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
    with socket.socket(family, kind) as probe:
        if kind == socket.SOCK_STREAM:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if device_binding is not None:
            try:
                probe.setsockopt(socket.SOL_SOCKET, *device_binding)
            except OSError as error:
                if error.errno in (errno.ENOPROTOOPT, errno.EOPNOTSUPP):
                    return Skipped(f"SO_BINDTODEVICE unsupported: {error}")
                raise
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


def _bind_address(literal: str) -> IPv4Address | IPv6Address:
    # IPv4-mapped IPv6 addresses compete for the corresponding IPv4 bind.
    parsed = ip_address(literal)
    if isinstance(parsed, IPv6Address):
        return parsed.ipv4_mapped or parsed
    return parsed


def _matches_bind(target: IPv4Address | IPv6Address, listener: IPv4Address | IPv6Address) -> bool:
    # A bind to [::] can also conflict with IPv4 listeners.
    if target.version != listener.version:
        return target.version == 6 and target.is_unspecified
    return target == listener or target.is_unspecified or listener.is_unspecified


def _listener_owners(
    rows: str, host: str, port: str, iface: str | None
) -> set[tuple[str, int] | None]:
    """Keep known owners distinct from missing attribution, including partially visible rows."""
    address, _, zone = host.strip("[]").partition("%")
    if zone and iface and zone != iface:
        return {None}
    scope = iface or zone
    owners: set[tuple[str, int] | None] = set()
    target = _bind_address(address)
    for row in rows.splitlines():
        try:
            fields = row.strip().split(maxsplit=5)
            if len(fields) < 5 or fields[0] != "LISTEN":
                owners.add(None)
                continue
            local, _, number = fields[3].rpartition(":")
            if number != port:
                continue
            # A star matches either family.
            addr, _, device = local.partition("%")
            if addr != "*" and not _matches_bind(target, _bind_address(addr.strip("[]"))):
                continue
            if scope and device and device.removesuffix("]") != scope:
                continue
            users = re.fullmatch(r"users:\(\((.+)\)\)", fields[5]) if len(fields) == 6 else None
            if not users:
                owners.add(None)
                continue
            for entry in users[1].split("),("):
                owner = re.fullmatch(r'"([^"]+)",pid=(\d+),fd=\d+', entry)
                owners.add((owner[1], int(owner[2])) if owner else None)
        except ValueError:
            owners.add(None)
    return owners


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


def _port() -> str | Skipped | None:
    """Check that each configured endpoint has a usable address."""
    endpoints = HostConfig().listen_endpoints
    if not endpoints:
        return "Host needs a listen endpoint"
    local = machine.local_host()
    owned = local.listen if local else ()
    listeners: dict[tuple[str, int], list[tuple[str, str | None, str]]] = {}
    for endpoint in owned:
        try:
            protocol, host, number, iface = _parse_listener(endpoint)
        except ValueError:
            continue
        if 0 < number <= 65535:
            listeners.setdefault((protocol, number), []).append((host, iface, endpoint))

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

    def covers(host: str, device: str | None, target: str, iface: str | None) -> bool:
        try:
            # HostRecord stores the configured name. Even a single DNS answer can change.
            listener = _bind_address(host.strip("[]"))
            address = _bind_address(target.strip("[]"))
        except ValueError:
            return False
        if listener.version != address.version:
            return False
        if listener != address and not listener.is_unspecified:
            return False
        if address.is_unspecified and device:
            return device == iface
        zone = address.scope_id if isinstance(address, IPv6Address) else None
        # An unscoped address can belong to more than one device.
        scope = iface or zone
        if (device and device != scope) or (zone and zone != scope):
            return False
        if not scope and (listener == address or address.is_loopback):
            return True
        local_addresses = interfaces()
        if isinstance(local_addresses, str):
            return False
        if scope:
            # An unscoped wildcard cannot tell us whether a new device exists.
            if address.is_unspecified:
                return scope in local_addresses
            return address in local_addresses.get(scope, ())
        return any(address in addresses for addresses in local_addresses.values())

    def may_conflict(host: str, device: str | None, target: str, iface: str | None) -> bool:
        literal, _, bound_zone = host.strip("[]").partition("%")
        address, _, zone = target.strip("[]").partition("%")
        bound_scope = device or bound_zone
        scope = iface or zone
        if bound_scope and scope and bound_scope != scope:
            return False
        try:
            bound = _bind_address(literal)
        except ValueError:
            # A recorded name could still own an address no longer returned by DNS.
            return True
        requested = _bind_address(address)
        return _matches_bind(requested, bound) or _matches_bind(bound, requested)

    listeners_for = cache(_listeners)

    kinds = {"tcp": socket.SOCK_STREAM, "udp": socket.SOCK_DGRAM}

    def check_address(
        protocol: str, number: int, target: str, iface: str | None
    ) -> str | Skipped | None:
        """A restart releases this Host's current binds before opening the list."""
        running = listeners.get((protocol, number), ())
        if any(covers(listener, device, target, iface) for listener, device, _ in running):
            return None
        port = str(number)
        label = f"{target}%{iface}" if iface else target
        try:
            available = port_free(target, number, kinds[protocol], iface)
        except (OSError, ValueError, OverflowError) as error:
            if isinstance(error, OSError) and error.errno == errno.EADDRNOTAVAIL:
                return f"address {label} unavailable for port {port}: {error}"
            return f"cannot bind port {port} on {label}: {error}"
        if isinstance(available, Skipped):
            return Skipped(
                f"{protocol.upper()} port {port} on {label} not checked: {available.reason}"
            )
        if available:
            return None
        rows = listeners_for(port) if protocol == "tcp" else ""
        owners = _listener_owners(rows, target, port, iface) if rows else set()
        owner = next(iter(owners)) if len(owners) == 1 else None
        if owner:
            name, pid = owner
            if local is not None and pid == local.pid:
                return None
            return f"port {port} on {label} is held by {name} (pid {pid})"
        if not any(owners) and any(
            may_conflict(listener, device, target, iface) for listener, device, _ in running
        ):
            return Skipped(
                f"{protocol.upper()} port {port} on {label} not checked: "
                "this Host may own the listener"
            )
        return f"port {port} is in use on {label}"

    check_fixed = cache(check_address)
    problems = []
    unchecked = []
    requests: dict[tuple[str, int], list[tuple[str, str | None, str]]] = {}
    seen: set[str] = set()
    for index, endpoint in enumerate(endpoints):
        try:
            protocol, host, number, iface = _parse_listener(endpoint)
            if index == 0 and number == 0:
                raise ValueError("the first listener needs a fixed port")
            if number and endpoint in seen:
                raise ValueError("duplicate listen endpoint")
            seen.add(endpoint)
            # Even a running secondary listener needs IPv4 for HostDaemon.client_endpoint
            # when it becomes the first interface wildcard.
            new_first = index == 0 and (not owned or endpoint != owned[0])
            if new_first and iface and host in ("0.0.0.0", "[::]"):
                local_addresses = interfaces()
                if isinstance(local_addresses, str):
                    raise ValueError(local_addresses)
                if not any(addr.version == 4 for addr in local_addresses.get(iface, ())):
                    raise ValueError(
                        f"Interface {iface!r} has no IPv4 address to reach this Host on"
                    )
            if endpoint in owned and (number == 0 or protocol not in kinds):
                continue
            if protocol not in kinds:
                raise ValueError(f"unsupported protocol {protocol!r}")
            requests.setdefault((protocol, number), []).append((host, iface, endpoint))
        except ValueError as error:
            problems.append(f"{endpoint}: {error}")

    for (protocol, number), group in requests.items():
        if group == listeners.get((protocol, number)):
            continue
        # Restart opens the changed list in order. Each listener keeps its first
        # usable address, even if a later listener has no other choice.
        claimed: dict[str, tuple[str, str | None]] = {}
        alternatives: dict[str, list[str]] = {}
        uncertain: dict[str, list[str]] = {}
        for host, iface, endpoint in group:
            try:
                hosts = addresses_for(host, kinds[protocol])
            except (OSError, ValueError) as error:
                problems.append(f"{endpoint}: {error}")
                continue
            selected = None
            overlaps = []
            failures = []
            skipped = []
            for target in hosts:
                result = (
                    check_fixed(protocol, number, target, iface)
                    if number
                    else check_address(protocol, number, target, iface)
                )
                if isinstance(result, str):
                    failures.append(result)
                    continue
                if selected is not None:
                    continue
                conflict = next(
                    (
                        previous
                        for previous, (address, device) in claimed.items()
                        if may_conflict(address, device, target, iface)
                    ),
                    None,
                )
                if conflict is not None:
                    if uncertain[conflict]:
                        skipped.extend(uncertain[conflict])
                    else:
                        overlaps.append(conflict)
                elif isinstance(result, Skipped):
                    skipped.append(result.reason)
                else:
                    selected = target
                    # Keep busy alternative diagnostics if a later bind overlaps.
                    if not number or endpoint == group[-1][2]:
                        break
            if selected is not None:
                if number:
                    claimed[endpoint] = (selected, iface)
                    alternatives[endpoint] = failures
                    uncertain[endpoint] = skipped
            elif skipped:
                unchecked.extend(skipped)
            else:
                if overlaps:
                    names = ", ".join(dict.fromkeys([*overlaps, endpoint]))
                    problems.append(f"overlapping listeners on port {number}: {names}")
                    for previous in overlaps:
                        failures.extend(alternatives[previous])
                problems.extend(dict.fromkeys(failures))
    if unchecked and not problems:
        return Skipped(", ".join(unchecked))
    return ", ".join(problems + unchecked) or None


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
