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
_MAPPED = f"::ffff:{_SECOND}"
_ETH0_WILDCARD = "tcp/0.0.0.0:7447#iface=eth0"
_DEVICE = 25
_LOOPBACK_V4 = (socket.AF_INET, socket.SOCK_STREAM, socket.IPPROTO_TCP, "", (_FIRST, 0))
_LOOPBACK_V6 = (socket.AF_INET6, socket.SOCK_STREAM, socket.IPPROTO_TCP, "", ("::1", 0, 0, 0))
Ports = tuple[HostConfig, Mock, Mock]


def _row(host: str, users: str = _ALPHA, port: str = "7447") -> str:
    return f"LISTEN 0 4096 {host}:{port} *:*" + (f" users:({users})" if users else "")


_ETH0_ROW = _row("0.0.0.0%eth0")
_ETH1_ROW = _row("0.0.0.0%eth1", _BETA)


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
            "eth1": [SimpleNamespace(family=socket.AF_INET, address=_SECOND)],
            "v6only": [SimpleNamespace(family=socket.AF_INET6, address="fd00::3")],
        },
    )


@pytest.fixture
def sockets(mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch) -> Mock:
    monkeypatch.setattr(socket, "SO_BINDTODEVICE", _DEVICE, raising=False)
    return mocker.patch("socket.socket")


@pytest.fixture
def ports(mocker: MockerFixture, interfaces: Mock, sockets: Mock) -> Ports:
    config = HostConfig.model_construct(name="lab", listen=f"tcp/{_FIRST}")
    mocker.patch.object(doctor, "HostConfig", return_value=config)
    mocker.patch.object(machine, "local_host", return_value=None)
    bind = sockets.return_value.__enter__.return_value.bind
    bind.side_effect = OSError(errno.EADDRINUSE, "busy")
    lookup = mocker.patch.object(
        subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "")
    )
    return config, bind, lookup


@pytest.mark.parametrize(
    ("listen", "host", "rows", "named"),
    [
        (f"tcp/{_FIRST}", _FIRST, f"  {_row(_FIRST)}   \t\n", True),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f"{_ALPHA},{_BETA}"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f'{_ALPHA},("alpha",pid=11,fd=4)'), True),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, f"{_ALPHA},(?)"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, ""), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST) + "\n" + _row(_FIRST, ""), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_FIRST, port="7448"), False),
        (f"tcp/{_FIRST}", _FIRST, _row(_SECOND), False),
        (f"tcp/{_FIRST}", _FIRST, _row("0.0.0.0"), True),
        (f"tcp/{_FIRST}", _FIRST, _row("0.0.0.0") + "\n" + _row(_FIRST, _BETA), False),
        (f"tcp/{_FIRST}", _FIRST, _row("[::]"), False),
        (f"tcp/[{_MAPPED}]", f"[{_MAPPED}]", _row("[::]"), False),
        (f"tcp/[{_MAPPED}]", f"[{_MAPPED}]", _row(_SECOND), True),
        (f"tcp/{_FIRST}", _FIRST, _row("*"), True),
        ("tcp/[::1]", "[::1]", _row("*"), True),
        ("tcp/[::1]", "[::1]", _row("0.0.0.0"), False),
        ("tcp/[::1]", "[::1]", _row("[::]"), True),
        ("iface/eth0", "0.0.0.0%eth0", _row("0.0.0.0%eth1"), False),
        ("iface/eth0", "0.0.0.0%eth0", _row("0.0.0.0%eth0"), True),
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
    bind.assert_called_once_with((host.partition("%")[0].strip("[]"), 7447))


def test_doctor_matches_each_busy_address_from_one_lookup(ports: Ports) -> None:
    config, _, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/{_SECOND}"
    lookup.return_value = subprocess.CompletedProcess(
        [], 0, _row(_SECOND, _BETA) + "\n" + _row(_FIRST)
    )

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
        ("tcp/0.0.0.0:7447", f"tcp/[::ffff:{_FIRST}]"),
        ("tcp/0.0.0.0:7447", "tcp/localhost"),
        ("tcp/[::]:7447", "tcp/[::]:7447#iface=lo"),
        ("tcp/[::]:7447", "tcp/[0:0:0:0:0:0:0:0]:7447#iface=lo"),
        ("tcp/[::]:7447", "tcp/[::0]:7447#iface=eth0"),
        ("tcp/[::]:7447", "tcp/[fe80::2%eth0]:7447"),
        ("tcp/0.0.0.0:07447", f"tcp/{_SECOND}#iface=eth0,iface/lo"),
        (_ETH0_WILDCARD, f"tcp/{_SECOND}#iface=eth0"),
    ],
)
def test_doctor_reports_a_busy_second_port(
    mocker: MockerFixture, ports: Ports, interfaces: Mock, owned: str | None, first: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"{first},tcp/{_SECOND}:7448"
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4])
    if owned:
        mocker.patch.object(
            machine, "local_host", return_value=mocker.Mock(listen=(owned,), pid=11)
        )
    else:
        bind.side_effect = [None, OSError(errno.EADDRINUSE, "busy")]
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA, "7448"))

    assert doctor._port() == f"port 7448 on {_SECOND} is held by beta (pid 22)"
    if owned:
        bind.assert_called_once_with((_SECOND, 7448))
    assert interfaces.call_count <= 1


@pytest.mark.parametrize("owner", [_ALPHA, _BETA])
def test_doctor_verifies_a_literal_replacing_a_hostname(
    mocker: MockerFixture, ports: Ports, owner: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/{_SECOND}:7448"
    local = mocker.Mock(listen=("tcp/localhost:7447",), pid=11)
    mocker.patch.object(machine, "local_host", return_value=local)
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4])
    lookup.side_effect = [
        subprocess.CompletedProcess([], 0, _row(_FIRST, owner)),
        subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA, "7448")),
    ]

    expected = f"port 7448 on {_SECOND} is held by beta (pid 22)"
    if owner == _BETA:
        expected = f"port 7447 on {_FIRST} is held by beta (pid 22), {expected}"
    assert doctor._port() == expected
    assert bind.call_args_list == [mocker.call((_FIRST, 7447)), mocker.call((_SECOND, 7448))]


def test_doctor_checks_a_second_udp_listener(ports: Ports, sockets: Mock) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},udp/{_FIRST}:7448"
    bind.side_effect = [None, OSError(errno.EADDRINUSE, "busy")]

    assert doctor._port() == f"port 7448 is in use on {_FIRST}"
    sockets.assert_called_with(socket.AF_INET, socket.SOCK_DGRAM)
    bind.assert_called_with((_FIRST, 7448))
    lookup.assert_not_called()


@pytest.mark.parametrize("code", [errno.EADDRNOTAVAIL, errno.EADDRINUSE])
def test_doctor_needs_one_usable_address_per_name(
    mocker: MockerFixture, ports: Ports, code: int
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/localhost,tcp/{_SECOND}:7448"
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V6, _LOOPBACK_V4])
    bind.side_effect = [OSError(code, "failed"), None, OSError(errno.EADDRINUSE, "busy")]
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_SECOND, _BETA, "7448"))

    assert doctor._port() == f"port 7448 on {_SECOND} is held by beta (pid 22)"


def test_doctor_reports_all_unusable_addresses_of_a_name(
    mocker: MockerFixture, ports: Ports
) -> None:
    config, bind, _ = ports
    config.listen = "tcp/localhost"
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4, _LOOPBACK_V6])
    bind.side_effect = [OSError(errno.EADDRNOTAVAIL, "gone"), OSError(errno.EADDRINUSE, "busy")]

    problem = doctor._port()
    assert isinstance(problem, str) and f"address {_FIRST} unavailable" in problem
    assert "in use on ::1" in problem


@pytest.mark.parametrize(
    ("first", "added", "target"),
    [
        ("tcp/[::1]:7447", f"tcp/{_FIRST}", _FIRST),
        ("tcp/[::1]:7447", "iface/lo", "0.0.0.0%lo"),
        ("tcp/[::]:7447", f"tcp/{_FIRST}", _FIRST),
        (_ETH0_WILDCARD, "iface/lo", "0.0.0.0%lo"),
        ("tcp/0.0.0.0:7447", "tcp/192.0.2.1", "192.0.2.1"),
        ("tcp/0.0.0.0:7447", "tcp/localhost", "::1"),
        ("tcp/localhost:7447", f"tcp/{_FIRST}", _FIRST),
        ("udp/0.0.0.0:7447", f"tcp/{_FIRST}", _FIRST),
    ],
)
def test_doctor_checks_a_new_address_on_the_hosts_port(
    mocker: MockerFixture, ports: Ports, first: str, added: str, target: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"{first},{added}"
    mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=(first,), pid=11))
    resolve = mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4, _LOOPBACK_V6])

    rows = _row(target, _BETA)
    if first == "tcp/localhost:7447":
        rows += "\n" + _row("[::1]")
    lookup.return_value = subprocess.CompletedProcess([], 0, rows)
    expected = f"port 7447 on {target} is held by beta (pid 22)"
    if added == "tcp/localhost":
        expected = f"overlapping listeners on port 7447: {first}, {added}:7447, {expected}"
    assert doctor._port() == expected
    if first == "tcp/localhost:7447":
        assert bind.call_args_list == [mocker.call((_FIRST, 7447)), mocker.call(("::1", 7447))]
    else:
        bind.assert_called_once_with((target.partition("%")[0], 7447))
    if "localhost" in config.listen:
        resolve.assert_called_once()
    lookup.assert_called_once()


@pytest.mark.parametrize(
    ("retained", "added", "binds"),
    [
        (f"tcp/[::ffff:{_FIRST}]:7447", "tcp/localhost", 1),
        ("tcp/localhost:7447", "tcp/localhost.", 2),
    ],
)
@pytest.mark.parametrize("ipv6_first", [False, True])
def test_doctor_checks_the_other_address_when_retaining_a_listener(
    mocker: MockerFixture, ports: Ports, ipv6_first: bool, retained: str, added: str, binds: int
) -> None:
    config, bind, lookup = ports
    config.listen = f"{retained},{added}"
    local = mocker.Mock(listen=(retained,), pid=11)
    mocker.patch.object(machine, "local_host", return_value=local)
    addresses = [_LOOPBACK_V4, _LOOPBACK_V6]
    mocker.patch("socket.getaddrinfo", return_value=addresses[::-1] if ipv6_first else addresses)
    rows = _row(_FIRST) + "\n" + _row("[::1]", _BETA)
    lookup.return_value = subprocess.CompletedProcess([], 0, rows)

    assert doctor._port() == (
        f"overlapping listeners on port 7447: {retained}, {added}:7447, "
        "port 7447 on ::1 is held by beta (pid 22)"
    )
    bind.assert_any_call(("::1", 7447))
    assert bind.call_count == binds


@pytest.mark.parametrize("ipv6_first", [False, True])
def test_doctor_keeps_the_hosts_actual_address_after_dns_changes(
    mocker: MockerFixture, ports: Ports, ipv6_first: bool
) -> None:
    config, bind, lookup = ports
    config.listen = "tcp/lab,tcp/localhost"
    local = mocker.Mock(listen=("tcp/lab:7447",), pid=11)
    mocker.patch.object(machine, "local_host", return_value=local)
    addresses = [_LOOPBACK_V6, _LOOPBACK_V4] if ipv6_first else [_LOOPBACK_V4, _LOOPBACK_V6]
    mocker.patch(
        "socket.getaddrinfo",
        side_effect=lambda host, *_args, **_kwargs: [_LOOPBACK_V4] if host == "lab" else addresses,
    )
    rows = _row("[::1]") + "\n" + _row(_FIRST, _BETA)
    lookup.return_value = subprocess.CompletedProcess([], 0, rows)

    assert doctor._port() == f"port 7447 on {_FIRST} is held by beta (pid 22)"
    bind.assert_any_call(("::1", 7447))
    bind.assert_any_call((_FIRST, 7447))
    lookup.assert_called_once()


@pytest.mark.parametrize("ipv6_first", [False, True])
@pytest.mark.parametrize("replace_wildcard", [False, True])
def test_doctor_cannot_count_the_only_usable_address_twice(
    mocker: MockerFixture, ports: Ports, ipv6_first: bool, replace_wildcard: bool
) -> None:
    config, bind, lookup = ports
    addresses = [_LOOPBACK_V4, _LOOPBACK_V6]
    mocker.patch("socket.getaddrinfo", return_value=addresses[::-1] if ipv6_first else addresses)
    if replace_wildcard:
        config.listen = f"tcp/{_FIRST},tcp/localhost"
        local = mocker.Mock(listen=("tcp/0.0.0.0:7447",), pid=11)
        mocker.patch.object(machine, "local_host", return_value=local)
    else:
        config.listen = f"tcp/localhost,tcp/{_FIRST}"

        def bind_address(address: tuple[str, int]) -> None:
            if address[0] == "::1":
                raise OSError(errno.EADDRINUSE, "busy")

        bind.side_effect = bind_address
    lookup.return_value = subprocess.CompletedProcess([], 0, _row("[::1]", _BETA))

    problem = doctor._port()
    assert isinstance(problem, str) and "overlapping listeners" in problem
    assert "port 7447 on ::1 is held by beta (pid 22)" in problem
    bind.assert_any_call(("::1", 7447))
    lookup.assert_called_once()


@pytest.mark.parametrize(
    ("owned", "listen"),
    [
        (None, f"tcp/localhost,tcp/{_FIRST}"),
        (f"tcp/{_FIRST}:7447", f"tcp/localhost,tcp/{_FIRST}"),
        ("tcp/lab:7447", "tcp/lab,tcp/[::1]"),
    ],
)
def test_doctor_opens_a_changed_port_in_configured_order(
    mocker: MockerFixture, ports: Ports, owned: str | None, listen: str
) -> None:
    config, bind, lookup = ports
    config.listen = listen
    if owned:
        local = mocker.Mock(listen=(owned,), pid=11)
        mocker.patch.object(machine, "local_host", return_value=local)
    # lab moved from IPv4 to IPv6 since the Host started.
    addresses = [_LOOPBACK_V6] if owned == "tcp/lab:7447" else [_LOOPBACK_V4, _LOOPBACK_V6]
    resolve = mocker.patch("socket.getaddrinfo", return_value=addresses)
    bind.side_effect = None

    assert doctor._port() == (
        f"overlapping listeners on port 7447: {', '.join(config.listen_endpoints)}"
    )
    resolve.assert_called_once()
    lookup.assert_not_called()


def test_doctor_uses_the_next_address_after_a_fixed_listener(
    mocker: MockerFixture, ports: Ports
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/localhost,tcp/{_FIRST}:0,tcp/{_FIRST}:0"
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V4, _LOOPBACK_V6])
    bind.side_effect = None

    assert doctor._port() is None
    bind.assert_any_call(("::1", 7447))
    assert bind.call_args_list.count(mocker.call((_FIRST, 0))) == 2
    lookup.assert_not_called()


def test_doctor_rejects_a_duplicate_even_when_already_served(
    mocker: MockerFixture, ports: Ports
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},tcp/{_FIRST}:7447"
    local = mocker.Mock(listen=(f"tcp/{_FIRST}:7447",), pid=11)
    mocker.patch.object(machine, "local_host", return_value=local)

    assert doctor._port() == f"tcp/{_FIRST}:7447: duplicate listen endpoint"
    bind.assert_not_called()
    lookup.assert_not_called()


def test_doctor_rejects_a_device_wildcard_overlapping_an_unscoped_bind(ports: Ports) -> None:
    config, bind, lookup = ports
    config.listen = f"iface/lo,tcp/{_SECOND}"
    bind.side_effect = None

    problem = doctor._port()
    assert isinstance(problem, str) and "overlapping listeners on port 7447" in problem
    assert "iface=lo" in problem and _SECOND in problem
    lookup.assert_not_called()


@pytest.mark.parametrize(
    ("owned", "listen", "target", "rows", "problem"),
    [
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0", _row(_FIRST), None),
        (
            f"tcp/{_FIRST}:7447",
            f"tcp/{_FIRST},tcp/0.0.0.0",
            "0.0.0.0",
            _row(_FIRST),
            "overlapping listeners",
        ),
        (f"tcp/{_SECOND}:7447", "iface/eth0", "0.0.0.0", _row(_SECOND), None),
        ("tcp/0.0.0.0:7447#iface=lo", "tcp/0.0.0.0", "0.0.0.0", _row("0.0.0.0%lo"), None),
        (f"tcp/{_FIRST}:7447", "tcp/[::]", "::", _row(_FIRST), None),
        ("tcp/0.0.0.0:7447", "tcp/[::]", "::", _row("0.0.0.0"), None),
        (_ETH0_WILDCARD, f"tcp/{_FIRST}", _FIRST, _ETH0_ROW, None),
        (_ETH0_WILDCARD, f"tcp/{_SECOND}", _SECOND, _ETH0_ROW, None),
        (_ETH0_WILDCARD, f"tcp/{_SECOND}", _SECOND, f"{_ETH0_ROW}\n{_ETH1_ROW}", "in use"),
        (_ETH0_WILDCARD, f"tcp/{_SECOND}", _SECOND, f"{_ETH1_ROW}\n{_ETH0_ROW}", "in use"),
        (_ETH0_WILDCARD, f"tcp/[{_MAPPED}]", _MAPPED, f"{_ETH1_ROW}\n{_row('*%eth0')}", "in use"),
        (
            f"tcp/{_FIRST}:7447",
            "tcp/0.0.0.0",
            "0.0.0.0",
            _row(_FIRST) + "\n" + _row(f"[{_MAPPED}]", _BETA),
            "in use",
        ),
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0", _row(_SECOND, _BETA), "beta (pid 22)"),
        (
            f"tcp/{_FIRST}:7447",
            "tcp/0.0.0.0",
            "0.0.0.0",
            _row(_FIRST) + "\n" + _row(_SECOND, _BETA),
            "in use",
        ),
        ("tcp/[::1]:7447", "tcp/[::]", "::", _row("[::1]") + "\n" + _row(_FIRST, _BETA), "in use"),
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0", _row(_FIRST, ""), "not checked"),
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0", "", "not checked"),
        ("tcp/lab:7447", f"tcp/{_FIRST}", _FIRST, "", "not checked"),
        (f"udp/{_FIRST}:7447", "udp/0.0.0.0", "0.0.0.0", "", "not checked"),
        (f"tcp/{_FIRST}:7447", "tcp/[::]", "::", "", "not checked"),
        (f"tcp/{_FIRST}:7447", "tcp/0.0.0.0", "0.0.0.0", _row(_FIRST, f"{_BETA},(?)"), "in use"),
        (f"udp/{_FIRST}:7447", f"udp/{_SECOND}", _SECOND, "", "in use"),
        (_ETH0_WILDCARD, "iface/lo", "0.0.0.0", "", "in use"),
        ("tcp/0.0.0.0:7447#iface=lo", "iface/eth0", "0.0.0.0", _row("0.0.0.0%lo"), "in use"),
    ],
)
def test_doctor_accepts_a_wider_bind_only_when_this_host_is_the_sole_owner(
    mocker: MockerFixture,
    ports: Ports,
    owned: str,
    listen: str,
    target: str,
    rows: str,
    problem: str | None,
) -> None:
    config, bind, lookup = ports
    config.listen = listen
    mocker.patch("socket.getaddrinfo", return_value=[_LOOPBACK_V6])
    local = machine.HostRecord("host", "lab", 11, (owned,), f"tcp/{_FIRST}:7447")
    mocker.patch.object(machine, "local_host", return_value=local)
    lookup.return_value = subprocess.CompletedProcess([], 0, rows)

    result = doctor._port()
    bind.assert_called_once_with((target, 7447))
    if listen.startswith("udp/"):
        lookup.assert_not_called()
    if problem is None:
        assert result is None
    elif problem == "not checked":
        assert isinstance(result, Skipped) and "port 7447" in result.reason
        assert problem in result.reason and "this Host" in result.reason
    else:
        assert isinstance(result, str) and problem in result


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


@pytest.mark.parametrize(
    ("secondary", "error"),
    [("iface/v6only", "Interface 'v6only' has no IPv4"), (f"tcp/{_FIRST}:0", "fixed port")],
)
def test_doctor_rechecks_a_running_listener_when_promoted_to_first(
    mocker: MockerFixture, ports: Ports, interfaces: Mock, secondary: str, error: str
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST}:7448,{secondary}"
    served = tuple(config.listen_endpoints)
    mocker.patch.object(machine, "local_host", return_value=mocker.Mock(listen=served))

    assert doctor._port() is None
    interfaces.assert_not_called()
    config.listen = f"{secondary},tcp/{_FIRST}:7448"
    problem = doctor._port()
    assert isinstance(problem, str) and error in problem
    bind.assert_not_called()
    lookup.assert_not_called()


def test_doctor_checks_a_new_device_under_a_running_wildcard(
    mocker: MockerFixture, ports: Ports, sockets: Mock
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST},iface/v6only,iface/absent"
    local = mocker.Mock(listen=("tcp/0.0.0.0:7447",))
    mocker.patch.object(machine, "local_host", return_value=local)
    options = sockets.return_value.__enter__.return_value.setsockopt
    options.side_effect = [None, OSError(errno.ENODEV, "missing device")]

    problem = doctor._port()
    assert isinstance(problem, str) and "missing device" in problem
    options.assert_called_with(socket.SOL_SOCKET, _DEVICE, b"absent\0")
    bind.assert_not_called()
    lookup.assert_not_called()


def test_doctor_checks_the_interface_wildcard_against_an_unscoped_listener(
    ports: Ports, sockets: Mock, interfaces: Mock
) -> None:
    config, bind, lookup = ports
    config.listen = f"tcp/{_FIRST}:7448,iface/eth0"
    bind.side_effect = [None, OSError(errno.EADDRINUSE, "busy")]
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_FIRST))

    assert doctor._port() == "port 7447 on 0.0.0.0%eth0 is held by alpha (pid 11)"
    bind.assert_called_with(("0.0.0.0", 7447))
    sockets.return_value.__enter__.return_value.setsockopt.assert_called_with(
        socket.SOL_SOCKET, _DEVICE, b"eth0\0"
    )
    interfaces.assert_not_called()


@pytest.mark.parametrize("unsupported", [None, errno.ENOPROTOOPT, errno.EOPNOTSUPP])
def test_doctor_skips_an_unsupported_device_probe_without_binding_unscoped(
    ports: Ports, sockets: Mock, monkeypatch: pytest.MonkeyPatch, unsupported: int | None
) -> None:
    config, bind, lookup = ports
    config.listen = "iface/lo:7450"
    if unsupported is None:
        monkeypatch.delattr(socket, "SO_BINDTODEVICE")
    else:
        options = sockets.return_value.__enter__.return_value.setsockopt
        options.side_effect = [None, OSError(unsupported, "unsupported option")]
    check = next(check for check in CHECKS if check.check is doctor._port)

    (result,) = run([check], fix=True)

    assert not result.ok and result.error is None and result.fix_note is None
    assert result.skip_reason and "TCP port 7450 on 0.0.0.0%lo not checked" in result.skip_reason
    assert "SO_BINDTODEVICE" in result.skip_reason
    bind.assert_not_called()
    lookup.assert_not_called()


@pytest.mark.parametrize(
    "listen", [f"iface/eth0,tcp/{_FIRST}:7448", f"tcp/{_FIRST}:7448,iface/eth0"]
)
def test_doctor_reports_a_busy_port_even_when_a_device_probe_is_skipped(
    ports: Ports, monkeypatch: pytest.MonkeyPatch, listen: str
) -> None:
    config, bind, lookup = ports
    config.listen = listen
    monkeypatch.delattr(socket, "SO_BINDTODEVICE")
    lookup.return_value = subprocess.CompletedProcess([], 0, _row(_FIRST, port="7448"))
    check = next(check for check in CHECKS if check.check is doctor._port)

    (result,) = run([check])

    assert not result.ok and not result.warning and result.skip_reason is None
    assert result.error and f"port 7448 on {_FIRST} is held by alpha (pid 11)" in result.error
    assert "TCP port 7447 on 0.0.0.0%eth0 not checked" in result.error
    bind.assert_called_once_with((_FIRST, 7448))
    lookup.assert_called_once()


def test_doctor_does_not_retry_an_unscoped_bind_after_device_denial(
    ports: Ports, sockets: Mock
) -> None:
    config, bind, lookup = ports
    config.listen = "iface/eth0"
    sock = sockets.return_value.__enter__.return_value
    sock.setsockopt.side_effect = [None, PermissionError("device denied")]

    assert doctor._port() == "cannot bind port 7447 on 0.0.0.0%eth0: device denied"
    bind.assert_not_called()
    lookup.assert_not_called()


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
