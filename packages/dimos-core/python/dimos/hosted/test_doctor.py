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
import subprocess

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


@pytest.mark.parametrize("busy_first", [False, True])
def test_busy_listener_is_reported_in_either_order(mocker: MockerFixture, busy_first: bool) -> None:
    free, busy = "tcp/127.0.0.1:7447", "tcp/127.0.0.2:7448"
    endpoints = [busy, free] if busy_first else [free, busy]
    mocker.patch.object(doctor, "HostConfig").return_value.listen_endpoints = endpoints
    mocker.patch.object(machine, "local_host", return_value=None)
    bind = mocker.patch.object(doctor.socket, "socket").return_value.__enter__.return_value.bind

    def try_bind(address: tuple[str, int]) -> None:
        if address == ("127.0.0.2", 7448):
            raise OSError(errno.EADDRINUSE, "Address already in use")

    bind.side_effect = try_bind
    output = 'LISTEN 0 128 127.0.0.2:7448 0.0.0.0:* users:(("router",pid=42,fd=3))\n'
    mocker.patch.object(
        doctor.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, stdout=output)
    )

    error = doctor._port()

    assert error and busy in error and free not in error
    assert "router (pid 42)" in error
    assert bind.call_count == 2


def test_local_listener_and_owner_are_specific_to_the_address(mocker: MockerFixture) -> None:
    local, busy = "tcp/127.0.0.1:7447", "tcp/127.0.0.2:7447"
    mocker.patch.object(doctor, "HostConfig").return_value.listen_endpoints = [local, busy]
    record = machine.HostRecord("host", "lab", 123, (local,), local)
    mocker.patch.object(machine, "local_host", return_value=record)
    bind = mocker.patch.object(doctor.socket, "socket").return_value.__enter__.return_value.bind
    bind.side_effect = OSError(errno.EADDRINUSE, "Address already in use")
    output = (
        'LISTEN 0 128 127.0.0.1:7447 0.0.0.0:* users:(("unrelated",pid=123,fd=3))\n'
        "LISTEN 0 128 127.0.0.2:7447 0.0.0.0:*\n"
    )
    mocker.patch.object(
        doctor.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, stdout=output)
    )

    error = doctor._port()

    bind.assert_called_once_with(("127.0.0.2", 7447))
    assert error and busy in error and local not in error
    assert "unknown" in error and "unrelated" not in error


@pytest.mark.parametrize(
    ("recorded", "configured"),
    [
        ("tcp/127.0.0.1:7447", "tcp/0.0.0.0:7447#iface=wlan0"),
        ("tcp/0.0.0.0:7447", "tcp/127.0.0.1:7447"),
    ],
)
def test_own_listener_before_restart(mocker: MockerFixture, recorded: str, configured: str) -> None:
    mocker.patch.object(doctor, "HostConfig").return_value.listen_endpoints = [configured]
    record = machine.HostRecord("host", "lab", 123, (recorded,), recorded)
    mocker.patch.object(machine, "local_host", return_value=record)
    mocker.patch.object(doctor, "port_free", return_value=False)
    mocker.patch.object(doctor.subprocess, "run", side_effect=FileNotFoundError)

    assert doctor._port() is None


def test_bind_failure_does_not_hide_busy_listeners_when_ss_is_missing(
    mocker: MockerFixture,
) -> None:
    unavailable = "tcp/192.0.2.1:7447"
    busy = ["tcp/127.0.0.1:7448", "tcp/127.0.0.1:7449"]
    mocker.patch.object(doctor, "HostConfig").return_value.listen_endpoints = [unavailable, *busy]
    mocker.patch.object(machine, "local_host", return_value=None)
    bind = mocker.patch.object(doctor.socket, "socket").return_value.__enter__.return_value.bind
    bind.side_effect = [
        OSError(errno.EADDRNOTAVAIL, "Cannot assign requested address"),
        OSError(errno.EADDRINUSE, "Address already in use"),
        OSError(errno.EADDRINUSE, "Address already in use"),
    ]
    lookup = mocker.patch.object(doctor.subprocess, "run", side_effect=FileNotFoundError)

    error = doctor._port()

    assert error and unavailable in error and "Cannot assign requested address" in error
    assert all(endpoint in error for endpoint in busy)
    assert error.count("in use") == error.count("unknown") == lookup.call_count == 2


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
