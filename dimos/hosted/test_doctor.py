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

import errno
from pathlib import Path
import socket
import subprocess
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from pytest_mock import MockerFixture

from dimos.hosted import doctor, machine
from dimos.hosted.config import HostConfig
from dimos.hosted.discovery import Probe
from dimos.hosted.doctor import CHECKS, Check, Result, Skipped, run
from dimos.hosted.protocol import HostDescriptor


def test_doctor_runner_outcomes() -> None:
    state = {"ok": False}

    def boom() -> str | None:
        raise OSError("gone")

    results = run(
        [
            Check("fine", lambda: None),
            Check("broken", lambda: "bad"),
            Check("fixable", lambda: None if state["ok"] else "off", lambda: state.update(ok=True)),
            Check("raising", boom),
        ],
        fix=True,
    )
    assert [(r.ok, r.fix_note) for r in results] == [
        (True, None),
        (False, "no automatic fix"),
        (True, "fixed"),
        (False, "no automatic fix"),
    ]
    assert results[3].error == "OSError: gone"


def test_doctor_runner_without_fix_only_checks() -> None:
    fixed = []
    (result,) = run([Check("d", lambda: "off", lambda: fixed.append(1))])
    assert not result.ok and result.fix_note is None and not fixed


def test_a_failing_warning_is_reported_not_fatal() -> None:
    (result,) = run([Check("d", lambda: "off", warning=True)])
    assert not result.ok and result.warning


def test_fixes_install_before_they_start_or_restart() -> None:
    order = [c.description for c in CHECKS]
    assert order.index("The installed systemd unit matches this checkout") < order.index(
        "The local Host is running and answers on its router"
    )
    assert order.index("The local Host is running and answers on its router") < order.index(
        "The running Host serves this checkout's code revision"
    )


_ALPHA = '("alpha",pid=11,fd=3)'
_BETA = '("beta",pid=22,fd=4)'
_FIRST = "127.0.0.1"
_SECOND = "192.168.1.20"
_LOOPBACK_V4 = (socket.AF_INET, socket.SOCK_STREAM, socket.IPPROTO_TCP, "", (_FIRST, 0))
Ports = tuple[HostConfig, Mock, Mock]


def _row(host: str, users: str = _ALPHA, port: str = "7447") -> str:
    return f"LISTEN 0 4096 {host}:{port} *:*" + (f" users:({users})" if users else "")


@pytest.fixture
def interfaces(mocker: MockerFixture) -> Mock:
    return mocker.patch(
        "psutil.net_if_addrs",
        return_value={
            "lo": [
                SimpleNamespace(family=socket.AF_INET, address=_FIRST),
                SimpleNamespace(family=socket.AF_INET6, address="::1"),
            ],
            "eth0": [
                SimpleNamespace(family=socket.AF_INET, address=_SECOND),
                SimpleNamespace(family=socket.AF_INET6, address="fd00::2"),
                SimpleNamespace(family=socket.AF_INET6, address="fe80::2%eth0"),
            ],
        },
    )


@pytest.fixture
def sockets(mocker: MockerFixture) -> Mock:
    return mocker.patch("socket.socket")


@pytest.fixture
def ports(mocker: MockerFixture, interfaces: Mock, sockets: Mock) -> Ports:
    config = HostConfig(name="lab", listen=f"tcp/{_FIRST}", _env_file=None)
    mocker.patch.object(doctor, "HostConfig", return_value=config)
    mocker.patch.object(machine, "local_host", return_value=None)
    bind = sockets.return_value.__enter__.return_value.bind
    bind.side_effect = OSError(errno.EADDRINUSE, "busy")
    lookup = mocker.patch.object(subprocess, "run")
    return config, bind, lookup


@pytest.mark.parametrize(
    ("listen", "host", "rows", "named"),
    [
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST), True),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f"{_ALPHA},{_BETA}"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f"{_BETA},{_ALPHA}"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f'{_ALPHA},("alpha",pid=11,fd=4)'), True),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f"{_ALPHA},(?)"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, ""), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST) + "\n" + _row(_FIRST, ""), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, port="7448"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_SECOND), False),
        (f"tcp/{_FIRST}", _FIRST, _row("0.0.0.0"), True),
        (f"tcp/{_FIRST}", _FIRST, _row("0.0.0.0") + "\n" + _row(_FIRST, _BETA), False),
        (f"tcp/{_FIRST}", _FIRST, _row("[::]"), False),
        (f"tcp/{_FIRST}", _FIRST, _row("*"), False),
        ("tcp/[::1]", "[::1]", _row("0.0.0.0"), False),
        ("tcp/[::1]", "[::1]", _row("[::]"), True),
        ("iface/eth0", _SECOND, _row("0.0.0.0%eth1"), False),
        ("iface/eth0", _SECOND, _row("0.0.0.0%eth0"), True),
    ],
)
def test_doctor_names_an_owner_only_when_its_listener_covers_the_busy_address(
    ports: Ports, listen: str, host: str, rows: str, named: bool
) -> None:
    config, bind, lookup = ports
    config.listen = listen
    lookup.return_value = subprocess.CompletedProcess([], 0, rows, "")

    if named:
        assert doctor._port() == f"port 7447 on {host} is held by alpha (pid 11)"
    else:
        assert doctor._port() == f"port 7447 is in use on {host}"
    bind.assert_called_once_with((host.strip("[]"), 7447))


@pytest.mark.parametrize("reverse", [False, True])
def test_doctor_matches_each_busy_address_from_one_lookup(ports: Ports, reverse: bool) -> None:
    config, _, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/{_SECOND}"
    rows = [_row(_FIRST), _row(_SECOND, _BETA)]
    if reverse:
        rows.reverse()
    lookup.return_value = subprocess.CompletedProcess([], 0, "\n".join(rows))

    assert doctor._port() == (
        f"port 7447 on {_FIRST} is held by alpha (pid 11), "
        f"port 7447 on {_SECOND} is held by beta (pid 22)"
    )
    lookup.assert_called_once()


@pytest.mark.parametrize(
    "failure",
    [
        PermissionError("denied"),
        FileNotFoundError("no ss"),
        subprocess.CompletedProcess([], 1, _row(_FIRST), ""),
        subprocess.CompletedProcess([], 0, _row(_FIRST), "incomplete"),
    ],
)
def test_doctor_keeps_checking_after_a_failed_lookup(
    ports: Ports, failure: OSError | subprocess.CompletedProcess[str]
) -> None:
    config, _, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/{_SECOND}:7448"
    lookup.side_effect = [failure, subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA, "7448"))]

    assert doctor._port() == (
        f"port 7447 is in use on {_FIRST}, port 7448 on {_SECOND} is held by beta (pid 22)"
    )


@pytest.mark.parametrize(
    ("owned", "first"),
    [
        (None, f"tcp/{_FIRST}"),
        (f"tcp/{_FIRST}:7447", f"tcp/{_FIRST}"),
        ("tcp/0.0.0.0:7447", f"tcp/{_FIRST}"),
        ("tcp/0.0.0.0:7447", "tcp/localhost"),
        ("tcp/localhost:7447", f"tcp/{_FIRST}"),
        ("tcp/[::]:7447", "tcp/[::]:7447#iface=lo"),
        ("tcp/[::]:7447", "tcp/[::]:7447#iface=eth0"),
        ("tcp/[::]:7447", "tcp/[fe80::2%eth0]:7447"),
        ("tcp/0.0.0.0:07447", f"tcp/{_SECOND},iface/lo"),
        ("tcp/0.0.0.0:7447#iface=eth0", f"tcp/{_SECOND}"),
        (f"tcp/{_SECOND}:7447", "iface/eth0"),
    ],
)
def test_doctor_reports_a_busy_second_port(
    mocker: MockerFixture, ports: Ports, interfaces: Mock, owned: str | None, first: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"{first},tcp/{_SECOND}:7448"
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4])
    if owned:
        mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=(owned,)))
    else:
        bind.side_effect = [None, OSError(errno.EADDRINUSE, "busy")]
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA, "7448"))

    assert doctor._port() == f"port 7448 on {_SECOND} is held by beta (pid 22)"
    if owned:
        bind.assert_called_once_with((_SECOND, 7448))
    assert interfaces.call_count <= 1


@pytest.mark.parametrize("busy_type", [socket.SOCK_DGRAM, socket.SOCK_STREAM])
def test_doctor_checks_a_second_udp_listener(ports: Ports, sockets: Mock, busy_type: int) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},udp/{_FIRST}:7448"

    def occupied(address: tuple[str, int]) -> None:
        if address == (_FIRST, 7448):
            raise OSError(errno.EADDRINUSE, "busy")

    def open_socket(family: int, kind: int = socket.SOCK_STREAM) -> Mock:
        bind.side_effect = occupied if kind == busy_type else None
        return sockets.return_value

    sockets.side_effect = open_socket
    expected = f"port 7448 is in use on {_FIRST}" if busy_type == socket.SOCK_DGRAM else None
    assert doctor._port() == expected
    lookup.assert_not_called()


@pytest.mark.parametrize(
    ("first", "added", "target"),
    [
        ("tcp/[::1]:7447", f"tcp/{_FIRST}", _FIRST),
        ("tcp/[::1]:7447", "iface/lo", _FIRST),
        ("tcp/[::]:7447", f"tcp/{_FIRST}", _FIRST),
        ("tcp/0.0.0.0:7447#iface=eth0", "iface/lo", _FIRST),
        ("tcp/0.0.0.0:7447", "tcp/192.0.2.1", "192.0.2.1"),
        ("tcp/0.0.0.0:7447", "tcp/localhost", "::1"),
        ("tcp/localhost:7447", f"tcp/{_FIRST}", _FIRST),
        ("udp/0.0.0.0:7447", f"tcp/{_FIRST}", _FIRST),
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0"),
    ],
)
def test_doctor_checks_a_new_address_on_the_hosts_port(
    mocker: MockerFixture, ports: Ports, first: str, added: str, target: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"{first},{added}"
    mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=(first,)))
    loopback_v6 = (socket.AF_INET6, socket.SOCK_STREAM, socket.IPPROTO_TCP, "", ("::1", 0, 0, 0))
    resolve = mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4, loopback_v6])

    assert doctor._port() == f"port 7447 is in use on {target}"
    bind.assert_called_once_with((target, 7447))
    if added == "tcp/localhost":
        resolve.assert_called_once()
    lookup.assert_not_called()


@pytest.mark.parametrize(
    ("added", "problem"),
    [("tcp/lab.invalid", "unknown host"), (f"other/{_FIRST}", "unsupported protocol 'other'")],
)
def test_doctor_reports_an_uncheckable_listener_on_the_hosts_port(
    mocker: MockerFixture, ports: Ports, added: str, problem: str
) -> None:
    config, bind, lookup = ports
    first = "tcp/0.0.0.0:7447"
    config.listen = f"{first},{added}"
    mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=(first,)))
    mocker.patch("socket.getaddrinfo", side_effect=socket.gaierror("unknown host"))

    assert doctor._port() == f"{config.listen_endpoints[1]}: {problem}"
    bind.assert_not_called()
    lookup.assert_not_called()


def test_doctor_still_probes_literals_when_interface_lookup_fails(
    mocker: MockerFixture, ports: Ports, interfaces: Mock
) -> None:
    config, bind, lookup = ports
    config.listen = f"iface/eth0,tcp/{_SECOND},tcp/{_FIRST}"
    local = mocker.Mock(listen=("tcp/0.0.0.0:7447",))
    mocker.patch.object(machine, "local_host", return_value=local)
    interfaces.side_effect = OSError("no interfaces")
    lost = OSError(errno.EADDRNOTAVAIL, "address gone")
    bind.side_effect = lost

    assert doctor._port() == (
        f"{config.listen_endpoints[0]}: no interfaces, "
        f"address {_SECOND} unavailable for port 7447: {lost}"
    )
    interfaces.assert_called_once_with()
    bind.assert_called_once_with((_SECOND, 7447))
    lookup.assert_not_called()


def test_doctor_reports_an_interface_without_ipv4_and_checks_the_next_port(ports: Ports) -> None:
    config, bind, lookup = ports
    config.listen = f"iface/nope,tcp/{_SECOND}"
    missing = ValueError("Interface 'nope' has no IPv4 address to reach this Host on")
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA))

    assert doctor._port() == (
        f"{config.listen_endpoints[0]}: {missing}, port 7447 on {_SECOND} is held by beta (pid 22)"
    )
    bind.assert_called_once_with((_SECOND, 7447))


def test_doctor_probes_nothing_the_running_host_already_serves(
    mocker: MockerFixture, ports: Ports, interfaces: Mock
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},iface/eth0"
    served = tuple(config.listen_endpoints)
    mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=served))

    assert doctor._port() is None
    bind.assert_not_called()
    interfaces.assert_not_called()
    lookup.assert_not_called()


@pytest.mark.parametrize("reverse_addresses", [False, True])
@pytest.mark.parametrize("reverse_endpoints", [False, True])
@pytest.mark.parametrize("unavailable", [False, True])
def test_doctor_checks_every_ipv4_on_an_interface_and_the_next_port(
    ports: Ports,
    interfaces: Mock,
    reverse_addresses: bool,
    reverse_endpoints: bool,
    unavailable: bool,
) -> None:
    config, bind, lookup = ports
    secondary = "192.168.1.21"
    addresses = [
        SimpleNamespace(family=socket.AF_INET, address=_SECOND),
        SimpleNamespace(family=socket.AF_INET6, address="::1"),
        SimpleNamespace(family=socket.AF_INET, address=secondary),
    ]
    interfaces.return_value["eth0"] = addresses[::-1] if reverse_addresses else addresses
    endpoints = ["iface/eth0", f"tcp/{_FIRST}:7448"]
    config.listen = ",".join(reversed(endpoints) if reverse_endpoints else endpoints)
    lost = OSError(errno.EADDRNOTAVAIL, "address gone")

    def try_bind(address: tuple[str, int]) -> None:
        if address == (_SECOND, 7447):
            if unavailable:
                raise lost
            return
        raise OSError(errno.EADDRINUSE, "busy")

    def listeners(cmd: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        row = _row("0.0.0.0%eth0") if cmd[-1] == "sport = :7447" else _row(_FIRST, _BETA, "7448")
        return subprocess.CompletedProcess(cmd, 0, row, "")

    bind.side_effect = try_bind
    lookup.side_effect = listeners
    problems = [f"port 7447 on {secondary} is held by alpha (pid 11)"]
    if unavailable:
        problems.insert(0, f"address {_SECOND} unavailable for port 7447: {lost}")
    other = f"port 7448 on {_FIRST} is held by beta (pid 22)"
    problems.insert(0 if reverse_endpoints else len(problems), other)

    assert doctor._port() == ", ".join(problems)
    assert sorted(call.args[0] for call in bind.call_args_list) == [
        (_FIRST, 7448),
        (_SECOND, 7447),
        (secondary, 7447),
    ]
    interfaces.assert_called_once_with()
    ports_checked = sorted(call.args[0][-1] for call in lookup.call_args_list)
    assert ports_checked == ["sport = :7447", "sport = :7448"]


@pytest.mark.parametrize("code", [errno.EADDRNOTAVAIL, errno.EACCES, errno.EADDRINUSE])
def test_doctor_needs_a_bind_conflict_before_naming_a_wildcard_owner(
    ports: Ports, code: int
) -> None:
    _, bind, lookup = ports
    error = OSError(code, "bind failed")
    bind.side_effect = error
    lookup.return_value = subprocess.CompletedProcess([], 0, _row("0.0.0.0"), "")
    check = next(check for check in CHECKS if check.check is doctor._port)

    (result,) = run([check])

    assert not result.ok and not result.warning
    bind.assert_called_once_with((_FIRST, 7447))
    if code == errno.EADDRINUSE:
        assert result.error == f"port 7447 on {_FIRST} is held by alpha (pid 11)"
        lookup.assert_called_once()
    else:
        prefix = (
            f"address {_FIRST} unavailable for port 7447"
            if code == errno.EADDRNOTAVAIL
            else f"cannot bind port 7447 on {_FIRST}"
        )
        assert result.error == f"{prefix}: {error}"
        lookup.assert_not_called()


def test_a_loopback_only_host_is_flagged_unreachable(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(doctor, "HostConfig", lambda: HostConfig(listen="tcp/127.0.0.1:7447"))
    assert "Only this machine" in (doctor._reachable() or "")
    monkeypatch.setattr(
        doctor, "HostConfig", lambda: HostConfig(listen="tcp/127.0.0.1:7447,iface/eth0")
    )
    assert doctor._reachable() is None


@pytest.mark.parametrize("fix", [False, True])
def test_skipped_check_is_neither_passed_nor_fixed(mocker: MockerFixture, fix: bool) -> None:
    repair = mocker.Mock()

    results = run([Check("dependent", lambda: Skipped("prerequisite missing"), repair)], fix=fix)

    assert results == [Result("dependent", ok=False, skip_reason="prerequisite missing")]
    repair.assert_not_called()


def test_check_skipped_after_fix_is_not_reported_as_passed(mocker: MockerFixture) -> None:
    check = mocker.Mock(side_effect=["stale", Skipped("no local Host")])
    repair = mocker.Mock()

    results = run([Check("revision", check, repair)], fix=True)

    assert results == [Result("revision", ok=False, fix_note="fixed", skip_reason="no local Host")]
    repair.assert_called_once_with()


@pytest.mark.parametrize("fix", [False, True])
@pytest.mark.parametrize(
    ("local", "reason"),
    [
        (None, "no local Host"),
        (
            machine.HostRecord("host", "lab", 123, (), "tcp/127.0.0.1:7447"),
            "the local Host does not answer",
        ),
    ],
)
def test_running_revision_is_skipped_without_an_answering_host(
    mocker: MockerFixture, local: machine.HostRecord | None, reason: str, fix: bool
) -> None:
    mocker.patch.object(machine, "local_host", return_value=local)
    mocker.patch.object(doctor, "probe", return_value=None)
    restart = mocker.patch.object(machine, "restart")
    check = next(
        c
        for c in CHECKS
        if c.description == "The running Host serves this checkout's code revision"
    )

    results = run([check], fix=fix)

    assert results == [Result(check.description, ok=False, skip_reason=reason)]
    restart.assert_not_called()


@pytest.mark.parametrize(
    ("revision", "error"),
    [("checkout", None), ("outdated", "Host serves outdated, checkout is checkout")],
)
def test_running_revision_is_evaluated_when_host_answers(
    mocker: MockerFixture, revision: str, error: str | None
) -> None:
    local = machine.HostRecord("host", "lab", 123, (), "tcp/127.0.0.1:7447")
    host = HostDescriptor(local.host_id, local.name, {}, revision, ())
    mocker.patch.object(machine, "local_host", return_value=local)
    mocker.patch.object(
        doctor, "probe", return_value=Probe(local.client_endpoint, "router", (host,))
    )
    mocker.patch.object(machine, "code_revision", return_value="checkout")
    check = next(
        c
        for c in CHECKS
        if c.description == "The running Host serves this checkout's code revision"
    )

    assert run([check]) == [Result(check.description, ok=error is None, error=error)]


@pytest.mark.parametrize(
    ("linger", "ok", "error", "fix_note"),
    [
        ("yes", True, None, None),
        ("no", False, "run: sudo loginctl enable-linger tester", "no automatic fix"),
    ],
)
def test_fix_evaluates_dependent_checks_after_installing_unit(
    mocker: MockerFixture,
    tmp_path: Path,
    linger: str,
    ok: bool,
    error: str | None,
    fix_note: str | None,
) -> None:
    path = tmp_path / machine.UNIT_NAME
    mocker.patch.object(machine, "unit_path", return_value=path)
    mocker.patch.object(machine, "enabled", return_value=True)
    mocker.patch.object(doctor.getpass, "getuser", return_value="tester")
    loginctl = mocker.patch.object(
        doctor.subprocess,
        "run",
        return_value=subprocess.CompletedProcess([], 0, stdout=f"Linger={linger}\n"),
    )

    def install() -> Path:
        path.write_text(machine.render_unit(machine.dimos_executable(), machine.WRITE_ROOT))
        return path

    repair = mocker.patch.object(machine, "install", side_effect=install)
    descriptions = (
        "The dimos-host systemd user unit is installed and enabled",
        "The installed systemd unit matches this checkout",
        "Lingering is on, so the unit starts at boot without a login",
    )
    checks = [check for check in CHECKS if check.description in descriptions]

    results = run(checks, fix=True)

    assert results == [
        Result(descriptions[0], ok=True, fix_note="fixed"),
        Result(descriptions[1], ok=True),
        Result(
            descriptions[2],
            ok=ok,
            error=error,
            fix_note=fix_note,
            warning=True,
        ),
    ]
    repair.assert_called_once_with()
    loginctl.assert_called_once_with(
        ["loginctl", "show-user", "tester", "-p", "Linger"], capture_output=True, text=True
    )
