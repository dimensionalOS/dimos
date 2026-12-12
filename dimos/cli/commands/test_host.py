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

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.cli.commands.host import doctor as host_doctor, host_app
from dimos.hosted import doctor, machine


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


def test_sync_waits_for_accepted_hosts_but_fails_on_a_refusal(mocker: MockerFixture) -> None:
    mocker.patch.object(machine, "_git", side_effect=["", "target", "main", "origin/main"])
    mocker.patch.object(machine, "local_host", return_value=None)
    mocker.patch("dimos.cli.commands.host._host_rpc")
    mocker.patch("dimos.cli.commands.host.time.sleep")
    busy = mocker.Mock(host_id="busy")
    busy.describe.return_value.name = "busy"
    busy.sync.side_effect = RuntimeError("Busy with runs demo")
    peer = mocker.Mock(host_id="peer")
    peer.describe.return_value.name = "peer"
    mocker.patch("dimos.hosted.client.discover", return_value=[busy, peer])
    mocker.patch(
        "dimos.hosted.client.describe_all",
        return_value=[mocker.Mock(host_id="peer", revision="target")],
    )

    result = CliRunner().invoke(host_app, ["sync"])

    assert result.exit_code == 1
    assert "busy: Busy with runs demo" in result.stderr
    assert "peer: on target" in result.stdout
