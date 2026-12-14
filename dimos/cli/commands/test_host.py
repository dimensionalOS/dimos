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

from collections.abc import Iterator
from functools import partial
from pathlib import Path
from unittest.mock import Mock

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli.commands.host import doctor as host_doctor, host_app
from dimos.hosted import doctor, machine
from dimos.hosted.protocol import HostDescriptor


def test_doctor_reports_missing_unit_checks_as_skipped(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    descriptions = (
        "The dimos-host systemd user unit is installed and enabled",
        "The installed systemd unit matches this checkout",
        "Lingering is on, so the unit starts at boot without a login",
    )
    checks = [check for check in doctor.CHECKS if check.description in descriptions]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    mocker.patch.object(machine, "unit_path", return_value=tmp_path / machine.UNIT_NAME)

    result = CliRunner().invoke(host_app, ["doctor"])

    assert result.exit_code == 1
    assert result.output.splitlines() == [
        f"FAIL  {descriptions[0]}  (not installed)",
        f"SKIP  {descriptions[1]}  (unit not installed)",
        f"SKIP  {descriptions[2]}  (unit not installed)",
    ]


@pytest.fixture
def service_unit(mocker: MockerFixture, tmp_path: Path) -> Path:
    unit = tmp_path / machine.UNIT_NAME
    unit.write_text("existing-unit\n")
    mocker.patch.object(machine, "unit_path", return_value=unit)
    mocker.patch.object(machine, "WRITE_ROOT", tmp_path / "state")
    mocker.patch.object(machine, "HOST_FILE", tmp_path / "host.json")
    mocker.patch.object(machine, "_locked", return_value=False)
    mocker.patch.object(machine, "is_pid_alive", return_value=False)
    mocker.patch("os.kill", side_effect=AssertionError("must not signal"))
    mocker.patch("dimos.hosted.discovery.probe", return_value=None)
    return unit


@pytest.mark.parametrize(
    ("args", "refused"),
    [
        (["start"], "start"),
        (["stop"], "stop"),
        (["restart"], "restart"),
        (["install"], "enable"),
        (["install", "--start"], "start"),
        (["uninstall"], "disable"),
    ],
)
def test_service_failure_reaches_the_cli(
    mocker: MockerFixture, service_unit: Path, args: list[str], refused: str
) -> None:
    def reply(cmd: list[str], **kwargs: object) -> object:
        if cmd[2] == refused:
            return mocker.Mock(returncode=1, stdout="", stderr="Access denied")
        if cmd[2] == "is-active" and args != ["stop"]:
            return mocker.Mock(returncode=3, stdout="inactive", stderr="")
        return mocker.Mock(returncode=0, stdout="active", stderr="")

    mocker.patch("subprocess.run", side_effect=reply)
    result = CliRunner().invoke(host_app, args)

    assert result.exit_code == 1 and "Access denied" in result.stderr
    if args == ["install", "--start"]:
        assert result.stdout == f"Installed {service_unit}\n"
    else:
        assert result.stdout == ""
        assert service_unit.read_text() == "existing-unit\n"


@pytest.mark.parametrize("action", ["status", "stop", "uninstall", "install"])
def test_unit_lookup_denial_does_not_mean_missing(
    mocker: MockerFixture, service_unit: Path, action: str
) -> None:
    # Model Path.exists() swallowing a permission error even on older Pythons.
    unit = mocker.MagicMock(spec=Path)
    unit.__str__.return_value = str(service_unit)
    unit.exists.return_value = False
    unit.stat.side_effect = PermissionError("denied unit metadata")
    mocker.patch.object(machine, "unit_path", return_value=unit)
    record = machine.HostRecord("id", "lab", 4242, (), "endpoint")
    machine.write_host_file(record)
    mocker.patch.object(machine, "_locked", return_value=True)
    run = mocker.patch("subprocess.run")
    kill = mocker.patch("os.kill")

    result = CliRunner().invoke(host_app, [action])

    assert result.exit_code == 1 and result.stdout == ""
    assert str(service_unit) in result.stderr and "denied unit metadata" in result.stderr
    run.assert_not_called()
    kill.assert_not_called()
    assert machine.local_host() == record
    unit.write_text.assert_not_called()
    unit.unlink.assert_not_called()


def test_uninstall_distinguishes_absent_from_removed(
    mocker: MockerFixture, service_unit: Path
) -> None:
    run = mocker.patch("subprocess.run", return_value=mocker.Mock(returncode=0))
    removed = CliRunner().invoke(host_app, ["uninstall"])
    missing = CliRunner().invoke(host_app, ["uninstall"])

    assert removed.exit_code == missing.exit_code == 0
    assert removed.stdout == f"Removed {service_unit}\n"
    assert missing.stdout == f"{machine.UNIT_NAME} is not installed\n"
    assert [call.args[0][2] for call in run.call_args_list] == ["disable", "daemon-reload"]


@pytest.mark.parametrize("replace", [False, True])
def test_uninstall_preserves_changes_during_disable(
    mocker: MockerFixture, service_unit: Path, replace: bool
) -> None:
    def reply(cmd: list[str], **kwargs: object) -> object:
        if cmd[2] == "disable":
            if replace:
                service_unit.rename(service_unit.with_suffix(".old"))
            service_unit.write_bytes(b"modified-unit\n")
        return mocker.Mock(returncode=0)

    run = mocker.patch("subprocess.run", side_effect=reply)
    result = CliRunner().invoke(host_app, ["uninstall"])

    assert result.exit_code == 1 and result.stdout == ""
    assert "accepted disable --now" in result.stderr and str(service_unit) in result.stderr
    assert service_unit.read_bytes() == b"modified-unit\n"
    assert [call.args[0][2] for call in run.call_args_list] == ["disable"]


@pytest.mark.parametrize("failures", [(1,), (2,), (1, 2)])
def test_doctor_fix_reports_unavailable_unit_checks_without_installing(
    mocker: MockerFixture, service_unit: Path, failures: tuple[int, ...]
) -> None:
    checks = [check for check in doctor.CHECKS if check.fix is doctor._install]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    unit = mocker.MagicMock(spec=Path)
    unit.__str__.return_value = str(service_unit)
    unit.stat.side_effect = [
        OSError("metadata unavailable") if number in failures else service_unit.stat()
        for number in (1, 2)
    ]
    unit.read_text.return_value = machine.render_unit(
        machine.dimos_executable(), machine.WRITE_ROOT
    )
    mocker.patch.object(machine, "unit_path", return_value=unit)
    mocker.patch.object(machine, "enabled", return_value=True)
    install = mocker.patch.object(machine, "install")
    run = mocker.patch("subprocess.run")

    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert result.exit_code == 1 and "[fixed]" not in result.output
    for number, check in enumerate(checks, 1):
        line = result.output.splitlines()[number - 1]
        assert check.description in line
        if number in failures:
            assert line.startswith("FAIL") and "metadata unavailable" in line
        else:
            assert line.startswith("OK")
    install.assert_not_called()
    unit.write_text.assert_not_called()
    run.assert_not_called()


@pytest.mark.parametrize(
    ("state", "reply", "error"),
    [
        ("current", "enabled", None),
        ("current", "enabled-runtime", None),
        ("stale", "enabled", None),
        ("disabled", "enabled\n", None),
        ("unavailable", "", "bus down"),
        ("current", "unknown", "invalid probe"),
        ("disabled", "enabled\ndisabled", "invalid probe"),
    ],
)
def test_doctor_fix_requires_a_confirmed_unit_problem(
    mocker: MockerFixture, service_unit: Path, state: str, reply: str, error: str | None
) -> None:
    checks = [check for check in doctor.CHECKS if check.fix is doctor._install]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    if state != "stale":
        service_unit.write_text(machine.render_unit(machine.dimos_executable(), machine.WRITE_ROOT))
    enabled = mocker.Mock(returncode=0, stdout=reply, stderr="")
    active = mocker.Mock(returncode=0, stdout="active", stderr="")
    replies = [enabled]
    if state == "unavailable":
        replies = [mocker.Mock(returncode=1, stdout="", stderr="bus down")]
    if state == "disabled":
        replies = [mocker.Mock(returncode=1, stdout="disabled", stderr="")]
    expected = ["is-enabled"]
    if state in {"stale", "disabled"}:
        replies.extend([active] * 4)
        expected.extend(["daemon-reload", "enable", "is-active", "restart"])
    if state == "disabled":
        replies.append(enabled)
        expected.append("is-enabled")
    run = mocker.patch("subprocess.run", side_effect=replies)

    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert result.exit_code == int(error is not None)
    assert len(result.output.splitlines()) == len(checks)
    if error:
        note = "fix attempted" if state == "disabled" else "no automatic fix"
        assert f"FAIL  {checks[0].description}  [{note}]" in result.output
        assert error in result.output
    assert result.output.count("[fixed]") == int(error is None and state in {"stale", "disabled"})
    assert [call.args[0][2] for call in run.call_args_list] == expected
    assert machine.unit_current()


@pytest.mark.parametrize(
    ("during", "change"),
    [
        ("initial", "replace"),
        ("initial", "edit"),
        ("initial", "probe error"),
        ("daemon-reload", "replace"),
        ("enable", "replace"),
        ("enable", "refused"),
        ("rollback", "replace"),
        ("recheck", "replace"),
        ("recheck", "copy"),
        ("recheck", "remove"),
    ],
)
def test_doctor_fix_preserves_a_replacement_across_both_unit_checks(
    mocker: MockerFixture, service_unit: Path, during: str, change: str
) -> None:
    checks = [check for check in doctor.CHECKS if check.fix in (doctor._install, doctor._start)]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    # Intercept both systemd and detached starts, including when the unit disappears.
    start = mocker.patch.object(machine, "start")
    mocker.patch.object(doctor, "_wait")
    current = machine.render_unit(machine.dimos_executable(), machine.WRITE_ROOT).encode()
    service_unit.write_bytes(current)
    replacement = current if change == "copy" else b"replacement\n"
    original = service_unit.with_suffix(".old")
    calls: list[str] = []

    def reply(cmd: list[str], **kwargs: object) -> object:
        action = cmd[2]
        if action == "is-enabled":
            action = "recheck" if calls else "initial"
        if action == "daemon-reload" and "enable" in calls:
            action = "rollback"
        calls.append(action)
        if action == "enable" and during == "rollback":
            return mocker.Mock(returncode=1, stdout="", stderr="enable refused")
        if action == during and not original.exists():
            if change != "edit":
                service_unit.rename(original)
            if change != "remove":
                service_unit.write_bytes(replacement)
            if change == "probe error":
                raise OSError("bus down")
            if change == "refused":
                return mocker.Mock(returncode=1, stdout="", stderr="enable refused")
        if action == "initial":
            return mocker.Mock(returncode=1, stdout="disabled", stderr="")
        if action == "is-active":
            return mocker.Mock(returncode=3, stdout="inactive", stderr="")
        return mocker.Mock(returncode=0, stdout="enabled", stderr="")

    mocker.patch("subprocess.run", side_effect=reply)
    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert result.exit_code == 1 and "[fixed]" not in result.output
    start.assert_not_called()
    first, second, running = result.output.splitlines()
    blocked = "[unit verification failed]"
    assert running == f"FAIL  {checks[2].description}  {blocked}  (no local Host)"
    assert first.startswith(f"FAIL  {checks[0].description}") and str(service_unit) in first
    if change == "remove":
        assert not service_unit.exists()
        assert second == f"SKIP  {checks[1].description}  (unit not installed)"
    else:
        assert service_unit.read_bytes() == replacement
        assert "changed" in first
        if change == "copy":
            assert second == f"OK    {checks[1].description}"
        else:
            assert second == f"FAIL  {checks[1].description}  {blocked}  (stale unit file)"

    if during == "initial":
        assert calls == ["initial"]
        if change == "probe error":
            assert "bus down" in first
        return
    if during != "recheck":
        assert first.startswith(f"FAIL  {checks[0].description}  [fix failed:")
        if change == "refused" or during == "rollback":
            assert "enable refused" in first and "rollback failed" in first
    expected = ["initial", "daemon-reload"]
    if during != "daemon-reload":
        expected.append("enable")
    if during == "rollback":
        expected.append("rollback")
    if during == "recheck":
        expected.append("is-active")
    assert calls == [*expected, "recheck"]


@pytest.mark.parametrize("during", ["unit check", "loginctl", "removal", "revision"])
def test_doctor_fix_rechecks_the_unit_before_service_repairs(
    mocker: MockerFixture, service_unit: Path, during: str
) -> None:
    def checks() -> Iterator[doctor.Check]:
        action = doctor._restart if during == "revision" else doctor._start
        for check in doctor.CHECKS:
            if during == "unit check" and check.check is doctor._unit_current:
                service_unit.write_bytes(b"edited\n")
            if check.fix in (doctor._install, action) or check.check is doctor._linger:
                yield check

    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks()))
    mocker.patch.object(doctor, "_wait")
    start = mocker.patch.object(machine, "start")  # Includes the detached fallback.
    restart = mocker.patch.object(machine, "restart")
    current = machine.render_unit(machine.dimos_executable(), machine.WRITE_ROOT).encode()
    service_unit.write_bytes(current)
    replacement = service_unit.with_suffix(".new")
    replacement.write_bytes(current if during == "loginctl" else b"edited\n")

    if during == "revision":
        local = machine.HostRecord("id", "lab", 4242, (), "endpoint")
        stale = HostDescriptor(local.host_id, local.name, {}, "outdated", ())
        mocker.patch.object(machine, "local_host", return_value=local)
        mocker.patch.object(machine, "code_revision", return_value="checkout")

        def probe(endpoint: str) -> object:
            if replacement.exists():
                replacement.replace(service_unit)
            return mocker.Mock(hosts=[stale])

        mocker.patch.object(doctor, "probe", side_effect=probe)

    def reply(cmd: list[str], **kwargs: object) -> object:
        if cmd[0] == "loginctl":
            if during == "loginctl":
                replacement.replace(service_unit)
            elif during == "removal":
                service_unit.unlink()
            return mocker.Mock(stdout="Linger=yes")
        if cmd[2] == "is-active":
            return mocker.Mock(returncode=3, stdout="inactive", stderr="")
        return mocker.Mock(returncode=0, stdout="enabled", stderr="")

    run = mocker.patch("subprocess.run", side_effect=reply)
    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert [call.args[0] for call in run.call_args_list if call.args[0][0] == "systemctl"] == [
        ["systemctl", "--user", "is-enabled", machine.UNIT_NAME]
    ]
    start.assert_not_called()
    restart.assert_not_called()
    assert result.exit_code == 1 and str(service_unit) in result.output
    assert "[fixed]" not in result.output
    if during == "removal":
        assert not service_unit.exists()
    else:
        assert service_unit.read_bytes() == (current if during == "loginctl" else b"edited\n")


@pytest.mark.parametrize(
    ("during", "change"),
    [
        ("is-active", "copy"),
        ("is-active", "refused"),
        ("restart", "edit"),
        ("restart", "remove"),
        ("restart", "refused"),
    ],
)
def test_doctor_fix_fails_when_the_unit_changes_before_install_returns(
    mocker: MockerFixture, service_unit: Path, during: str, change: str
) -> None:
    checks = [check for check in doctor.CHECKS if check.fix in (doctor._install, doctor._restart)]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    local = machine.HostRecord("id", "lab", 4242, (), "endpoint")
    stale = HostDescriptor(local.host_id, local.name, {}, "outdated", ())
    mocker.patch.object(machine, "local_host", return_value=local)
    mocker.patch.object(machine, "code_revision", return_value="checkout")
    mocker.patch.object(doctor, "probe", return_value=mocker.Mock(hosts=[stale]))
    restart = mocker.patch.object(machine, "restart")
    mocker.patch.object(doctor, "_wait")

    def reply(cmd: list[str], **kwargs: object) -> object:
        if cmd[2] == during:
            if change in {"copy", "refused"}:
                original = service_unit.rename(service_unit.with_suffix(".old"))
                service_unit.write_bytes(original.read_bytes())
                if change == "refused":
                    return mocker.Mock(returncode=1, stdout="", stderr="manager refused")
            elif change == "edit":
                service_unit.write_bytes(b"edited\n")
            else:
                service_unit.unlink()
        state = {"is-enabled": "enabled", "is-active": "active"}.get(cmd[2], "")
        return mocker.Mock(returncode=0, stdout=state, stderr="")

    run = mocker.patch("subprocess.run", side_effect=reply)
    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert result.exit_code == 1
    assert isinstance(result.exception, SystemExit)
    restart.assert_not_called()
    first, second, revision = result.output.splitlines()
    assert revision.startswith(f"FAIL  {checks[2].description}  [unit verification failed]")
    assert first == f"OK    {checks[0].description}"
    assert second.startswith(f"FAIL  {checks[1].description}  [fix failed:")
    assert str(service_unit) in second
    if change == "remove":
        assert second.endswith("(unit not installed)")
    elif change == "edit":
        assert second.endswith("(stale unit file)") and service_unit.read_bytes() == b"edited\n"
    else:
        assert machine.unit_current()
        assert "changed" in second
        if change == "refused":
            assert "manager refused" in second
    expected = ["is-enabled", "daemon-reload", "enable", "is-active"]
    if during == "restart":
        expected.append("restart")
    assert [call.args[0][2] for call in run.call_args_list] == expected


def test_doctor_does_not_launch_a_stale_unit_after_enable_rollback(
    mocker: MockerFixture, service_unit: Path
) -> None:
    old = service_unit.read_bytes()
    disabled = mocker.Mock(returncode=1, stdout="disabled", stderr="")
    ok = mocker.Mock(returncode=0, stdout="", stderr="")
    refused = mocker.Mock(returncode=1, stdout="", stderr="enable refused")
    mocker.patch("subprocess.run", side_effect=[disabled, ok, refused, ok, disabled])
    mocker.patch.object(doctor, "_wait")
    start = mocker.patch.object(machine, "start")
    restart = mocker.patch.object(machine, "restart")
    checks = [check for check in doctor.CHECKS if check.fix in (doctor._install, doctor._start)]
    checks.append(doctor.Check("revision", lambda: "outdated", doctor._restart))

    failed, stale, running, revision = doctor.run(checks, fix=True)

    assert failed.fix_note and "enable refused" in failed.fix_note
    assert not stale.ok and not running.ok and not revision.ok
    assert service_unit.read_bytes() == old
    start.assert_not_called()
    restart.assert_not_called()


def test_doctor_does_not_start_a_unit_installed_during_detached_stop(
    mocker: MockerFixture, service_unit: Path
) -> None:
    service_unit.unlink()
    ok = mocker.Mock(returncode=0, stdout="", stderr="")
    denied = mocker.Mock(returncode=1, stdout="", stderr="enable refused")
    mocker.patch("subprocess.run", side_effect=[ok, denied, ok])
    mocker.patch.object(doctor, "_wait")

    def stop(run: machine.Run) -> str:
        assert not service_unit.exists()
        service_unit.write_bytes(b"other checkout")
        return "stopped"

    mocker.patch.object(machine, "stop", side_effect=stop)
    start = mocker.patch.object(machine, "start")
    install = next(check for check in doctor.CHECKS if check.check is doctor._unit_installed)
    revision = doctor.Check("revision", lambda: "outdated", doctor._restart)
    failed, restarted = doctor.run([install, revision], fix=True)

    assert failed.fix_note and "enable refused" in failed.fix_note
    assert service_unit.read_bytes() == b"other checkout"
    start.assert_not_called()
    assert restarted.fix_note and "UnitChangedError" in restarted.fix_note


def test_doctor_fix_fails_when_a_refused_restart_leaves_the_unit_file_current(
    mocker: MockerFixture, service_unit: Path
) -> None:
    checks = [check for check in doctor.CHECKS if check.check is doctor._unit_current]
    mocker.patch.object(doctor, "run", side_effect=partial(doctor.run, checks))
    ok = mocker.Mock(returncode=0, stdout="active", stderr="")
    denied = mocker.Mock(returncode=1, stdout="", stderr="Access denied")
    run = mocker.patch("subprocess.run", side_effect=[ok, ok, ok, denied])

    result = CliRunner().invoke(host_app, ["doctor", "--fix"])

    assert result.exit_code == 1 and machine.unit_current()
    assert result.output.startswith(f"FAIL  {checks[0].description}  [fix failed:")
    assert "installed and enabled, but restart failed" in result.output
    assert "Access denied" in result.output and str(service_unit) in result.output
    assert [call.args[0][2] for call in run.call_args_list] == [
        "daemon-reload",
        "enable",
        "is-active",
        "restart",
    ]


@pytest.mark.parametrize("tty", [False, True])
def test_doctor_skipped_checks_are_nonfatal(
    mocker: MockerFixture, capsys: pytest.CaptureFixture[str], tty: bool
) -> None:
    results = doctor.run(
        [doctor.Check("dependent", lambda: doctor.Skipped("prerequisite missing"))]
    )
    mocker.patch.object(doctor, "run", return_value=results)
    mocker.patch("sys.stdout.isatty", return_value=tty)

    host_doctor(fix=False)

    assert capsys.readouterr().out == "SKIP  dependent  (prerequisite missing)\n"


@pytest.fixture
def sync_clock(mocker: MockerFixture) -> Mock:
    fake = mocker.Mock()
    fake.monotonic.return_value = 0.0

    def advance(seconds: float) -> None:
        fake.monotonic.return_value += seconds

    fake.sleep.side_effect = advance
    mocker.patch("dimos.cli.commands.host.time", fake)
    return fake


@pytest.fixture
def sync_peers(mocker: MockerFixture) -> Mock:
    mocker.patch("dimos.cli.commands.host.IS_CHECKOUT", True)
    mocker.patch.object(machine, "_git", side_effect=["", "target", "main", "origin/main"])
    mocker.patch.object(machine, "local_host", return_value=None)
    mocker.patch("dimos.cli.commands.host._host_rpc")
    discover = mocker.patch("dimos.hosted.client.discover")
    clients: dict[str, Mock] = {}

    def live_ids(rpc: object, timeout: float) -> tuple[str, ...]:
        clients.clear()
        clients.update((peer.host_id, peer) for peer in discover(rpc, timeout))
        return tuple(clients)

    def connect(rpc: object, host_id: str, *, timeout: float) -> Mock:
        client = clients[host_id]
        client.budget = timeout
        return client

    mocker.patch("dimos.hosted.client.discover_host_ids", side_effect=live_ids)
    mocker.patch("dimos.hosted.client.HostClient", side_effect=connect)
    return discover


@pytest.mark.parametrize(
    ("order", "reply", "delay", "failure"),
    [
        (("peer",), "target", 0.4, ""),
        (("busy",), "", 0, "busy: refused"),
        (("busy", "peer"), "target", 0, "busy: refused"),
        (("peer", "busy"), "target", 0, "busy: refused"),
        (("broken", "peer"), "target", 0, "broken: timed out"),
        (("peer",), "old", 0, "Not back"),
        (("busy", "peer"), "old", 0, "Not back"),
        (("peer",), "target", 0.5, "Not back"),
        (("peer",), "target", 0.6, "Not back"),
    ],
)
def test_sync_reports_refusals_across_host_orders(
    mocker: MockerFixture,
    sync_clock: Mock,
    sync_peers: Mock,
    order: tuple[str, ...],
    reply: str,
    delay: float,
    failure: str,
) -> None:
    def describe() -> HostDescriptor:
        sync_clock.monotonic.return_value += delay
        return HostDescriptor("peer", "peer", {}, reply, ())

    hosts = {name: mocker.Mock(host_id=name) for name in ("current", "busy", "broken", "peer")}
    for name, host in hosts.items():
        revision = "target" if name == "current" else "old"
        host.describe.return_value = HostDescriptor(name, name, {}, revision, ())
    hosts["busy"].sync.side_effect = RuntimeError("refused")
    hosts["broken"].describe.side_effect = RuntimeError("timed out")
    clients = [hosts["current"], *(hosts[name] for name in order)]
    poll = mocker.Mock(host_id="peer")
    poll.describe.side_effect = describe
    sync_peers.side_effect = lambda *args, **kwargs: clients if kwargs else [poll]

    result = CliRunner().invoke(host_app, ["sync", "--timeout", "1"])

    assert result.exit_code == (1 if failure else 0)
    assert failure in result.stderr if failure else result.stderr == ""
    hosts["current"].sync.assert_not_called()
    assert "current: already on target" in result.stdout
    assert ("busy: refused" in result.stderr) == ("busy" in order)
    if "peer" in order:
        hosts["peer"].sync.assert_called_once_with("main", "target")
        assert "peer: syncing to main" in result.stdout
        assert ("peer: on target" in result.stdout) == (failure != "Not back")
        assert ("Not back on target after 1s: peer" in result.stderr) == (failure == "Not back")
        assert poll.describe.called
        assert sync_peers.call_args_list[1].args[1] == 0.5
    else:
        sync_clock.sleep.assert_not_called()
        assert sync_peers.call_count == 1


@pytest.mark.parametrize(
    ("timeout", "ready", "discovery", "reply"),
    [(2.2, 1.8, 0.05, 0.0), (3.0, 1.8, 0.15, 0.6), (4.0, 2.3, 0.15, 0.6), (4.2, 2.3, 0.15, 0.6)],
)
def test_sync_confirms_a_host_recovering_between_polls(
    mocker: MockerFixture,
    sync_clock: Mock,
    sync_peers: Mock,
    timeout: float,
    ready: float,
    discovery: float,
    reply: float,
) -> None:
    peer = mocker.Mock(host_id="peer")
    peer.describe.return_value = HostDescriptor("peer", "lab", {}, "old", ())

    def recovered() -> HostDescriptor:
        sync_clock.sleep(min(peer.budget, reply))
        if reply > peer.budget:
            raise TimeoutError
        return HostDescriptor("peer", "lab", {}, "target", ())

    def discover(rpc: object, timeout: float, rpc_timeout: float | None = None) -> list[Mock]:
        if rpc_timeout is None:
            sync_clock.sleep(min(discovery, timeout))
            if discovery > timeout or sync_clock.monotonic() < ready:
                return []
            peer.describe.side_effect = recovered
        return [peer]

    sync_peers.side_effect = discover
    result = CliRunner().invoke(host_app, ["sync", "--timeout", str(timeout)])
    peer.sync.assert_called_once_with("main", "target")
    assert result.exit_code == 0 and "lab: on target" in result.stdout
    assert not result.stderr and sync_clock.monotonic() < timeout


@pytest.mark.parametrize(
    ("delay", "reply_id", "slow_pending", "missing"),
    [
        (0.6, "peer", False, ""),
        (1.5, "peer", False, "lab"),
        (0.6, "other", False, "lab"),
        (0.6, "peer", True, "slow"),
    ],
)
def test_sync_times_each_pending_reply_before_a_slow_peer(
    mocker: MockerFixture,
    sync_clock: Mock,
    sync_peers: Mock,
    delay: float,
    reply_id: str,
    slow_pending: bool,
    missing: str,
) -> None:
    peer = mocker.Mock(host_id="peer")
    slow = mocker.Mock(host_id="slow")
    peer.describe.return_value = HostDescriptor("peer", "lab", {}, "old", ())
    revision = "old" if slow_pending else "target"
    slow.describe.return_value = HostDescriptor("slow", "slow", {}, revision, ())

    def describe_peer() -> HostDescriptor:
        sync_clock.sleep(delay)
        return HostDescriptor(reply_id, "lab", {}, "target", ())

    def describe_slow() -> HostDescriptor:
        sync_clock.sleep(min(slow.budget, 1.0))
        raise TimeoutError

    def discover(rpc: object, timeout: float, rpc_timeout: float | None = None) -> list[Mock]:
        if rpc_timeout is None:
            sync_clock.sleep(0.6)
            peer.describe.side_effect = describe_peer
            slow.describe.side_effect = describe_slow
        return [peer, slow]

    sync_peers.side_effect = discover
    result = CliRunner().invoke(host_app, ["sync", "--timeout", "4"])

    assert result.exit_code == (1 if missing else 0)
    assert ("lab: on target" in result.stdout) == (missing != "lab")
    expected = f"Error: Not back on target after 4s: {missing}\n" if missing else ""
    assert result.stderr == expected
    peer.sync.assert_called_once_with("main", "target")
    assert slow.describe.call_count == (2 if slow_pending else 1)
    assert slow.sync.called == slow_pending
    if slow_pending:
        assert sync_clock.monotonic() <= 4.0


@pytest.mark.parametrize("revision", ["target", "old"])
def test_sync_rejects_an_initial_reply_from_another_host(
    mocker: MockerFixture, sync_peers: Mock, sync_clock: Mock, revision: str
) -> None:
    wrong = mocker.Mock(host_id="a")
    wrong.describe.return_value = HostDescriptor("b", "wrong-name", {}, revision, ())
    peer = mocker.Mock(host_id="b")
    peer.describe.return_value = HostDescriptor("b", "lab", {}, "target", ())
    sync_peers.return_value = [wrong, peer]

    result = CliRunner().invoke(host_app, ["sync", "--timeout", "1"])

    assert result.exit_code == 1
    assert "a: Description returned a different Host ID (b)" in result.stderr
    assert result.stdout == "lab: already on target\n"
    wrong.sync.assert_not_called()
    peer.sync.assert_not_called()
    sync_clock.sleep.assert_not_called()
