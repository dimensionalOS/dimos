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

from functools import partial
from pathlib import Path
import subprocess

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


@pytest.mark.parametrize(
    ("order", "exit_code", "expected_err"),
    [
        (("peer",), 0, ""),
        (("busy",), 1, "busy: Busy with runs demo"),
        (("busy", "peer"), 1, "busy: Busy with runs demo"),
        (("peer", "busy"), 1, "busy: Busy with runs demo"),
        (("broken", "peer"), 1, "broken: timed out"),
    ],
)
def test_sync_reports_refusals_across_host_orders(
    mocker: MockerFixture, order: tuple[str, ...], exit_code: int, expected_err: str
) -> None:
    mocker.patch.object(machine, "_git", side_effect=["", "target", "main", "origin/main"])
    mocker.patch.object(machine, "local_host", return_value=None)
    mocker.patch("dimos.cli.commands.host._host_rpc")
    sleep = mocker.patch("dimos.cli.commands.host.time.sleep")
    hosts = {
        "busy": mocker.Mock(
            host_id="busy",
            describe=mocker.Mock(return_value=HostDescriptor("busy", "busy", {}, "old", ())),
            sync=mocker.Mock(side_effect=RuntimeError("Busy with runs demo")),
        ),
        "broken": mocker.Mock(
            host_id="broken", describe=mocker.Mock(side_effect=RuntimeError("timed out"))
        ),
        "peer": mocker.Mock(
            host_id="peer",
            describe=mocker.Mock(return_value=HostDescriptor("peer", "peer", {}, "old", ())),
        ),
    }
    mocker.patch("dimos.hosted.client.discover", return_value=[hosts[name] for name in order])
    mocker.patch(
        "dimos.hosted.client.describe_all",
        return_value=(HostDescriptor("peer", "peer", {}, "target", ()),),
    )

    result = CliRunner().invoke(host_app, ["sync"])

    assert result.exit_code == exit_code
    assert result.exception is None or isinstance(result.exception, SystemExit)
    assert expected_err in result.stderr if expected_err else result.stderr == ""
    if "busy" in order:
        hosts["busy"].sync.assert_called_once_with("main", "target")
    if "peer" in order:
        hosts["peer"].sync.assert_called_once_with("main", "target")
        assert "peer: syncing to main" in result.stdout and "peer: on target" in result.stdout
    else:
        assert result.stdout == ""
        sleep.assert_not_called()


@pytest.mark.parametrize(
    ("args", "fail_cmd", "code", "stderr", "preinstall", "active"),
    [
        (["start"], "start", 1, "unit unavailable", True, True),
        (["stop"], "stop", 1, "unit unavailable", True, True),
        (["restart"], "restart", 1, "unit unavailable", True, True),
        (["install"], "enable", 1, "unit unavailable", True, False),
        (["install"], "restart", 1, "unit unavailable", False, True),
        (["install", "--start"], "start", 1, "unit unavailable", False, False),
        (["uninstall"], "disable", 1, "unit unavailable", True, True),
        (["install"], "is-active", -9, "", False, False),
        (["stop"], "is-active", -9, "", True, False),
        (["status"], "is-active", -9, "", True, False),
    ],
)
def test_service_failure_reaches_the_cli(
    mocker: MockerFixture,
    tmp_path: Path,
    args: list[str],
    fail_cmd: str,
    code: int,
    stderr: str,
    preinstall: bool,
    active: bool,
) -> None:
    unit = tmp_path / machine.UNIT_NAME
    if preinstall:
        unit.write_text("existing-unit\n")
    mocker.patch.object(machine, "unit_path", return_value=unit)
    mocker.patch.object(machine, "WRITE_ROOT", tmp_path / "state")
    mocker.patch.object(machine, "local_host", return_value=None)
    mocker.patch("os.kill", side_effect=AssertionError("must not signal"))

    def systemctl(cmd: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        if fail_cmd in cmd:
            return subprocess.CompletedProcess(cmd, code, "", stderr)
        if "is-active" in cmd:
            return subprocess.CompletedProcess(
                cmd, 0 if active else 3, "active\n" if active else "inactive\n", ""
            )
        return subprocess.CompletedProcess(cmd, 0, "", "")

    mocker.patch("subprocess.run", side_effect=systemctl)

    result = CliRunner().invoke(host_app, args)

    assert result.exit_code == 1
    assert isinstance(result.exception, SystemExit)
    assert (stderr or str(code)) in result.stderr
    if args == ["install", "--start"]:
        assert f"Installed {unit}" in result.stdout
        assert "enable-linger" not in result.stdout
    else:
        assert result.stdout == ""
    if preinstall and fail_cmd in {"enable", "disable"}:
        assert unit.read_text() == "existing-unit\n"
