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


import os
from pathlib import Path

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main
from dimos.cli.run_test_support import CLI_MUST_NOT_IMPORT, leaked_modules
from dimos.core.testing import run_daemon_over_zenoh
from dimos.robot import get_all_blueprints
from dimos.robot.unitree.g1.effectors.high_level.webrtc import G1HighLevelWebRtc
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.robot.unitree.go2.fleet_connection import Go2FleetConnection


@pytest.mark.parametrize(
    ("module", "options", "message"),
    [
        (GO2Connection, [], "No robot IP specified"),
        (GO2Connection, ["--robot-ip", ""], "No robot IP specified"),
        (GO2Connection, ["--go2connection.ip", " "], "No robot IP specified"),
        (Go2FleetConnection, [], "No robot IPs specified"),
        (Go2FleetConnection, ["--go2fleetconnection.ips", "[]"], "No robot IPs specified"),
        (G1HighLevelWebRtc, [], "No robot IP specified"),
    ],
)
def test_run_rejects_missing_robot_addresses_before_build(
    stubbed_run, monkeypatch, tmp_path, module, options, message
) -> None:
    monkeypatch.setattr(get_all_blueprints, "get_by_name_or_exit", lambda _: module.blueprint())
    monkeypatch.setenv("ROBOT_IP", "null")
    monkeypatch.setenv("ROBOT_IPS", "null")
    monkeypatch.setenv("REPLAY", "false")
    monkeypatch.setenv("SIMULATION", "")

    config = tmp_path / "robot.json"
    config.write_text("{}")
    result = CliRunner().invoke(main, ["run", "robot", "--config", str(config), *options])

    assert result.exit_code == 2, result.output
    assert "Invalid blueprint configuration" in result.output
    assert message in result.output
    assert "blueprint" not in stubbed_run
    assert "entry" not in stubbed_run


# aiortc and sounddevice are pulled in by unitree_webrtc_connect through
# dimos/robot/unitree/connection.py; deferring that import is a separate decision.
BLUEPRINT_MUST_NOT_IMPORT = (
    *CLI_MUST_NOT_IMPORT,
    "uvicorn",
)


def test_go2_blueprint_import_does_not_pull_heavy_deps() -> None:
    # Importing the blueprint builds LCM handles. memq keeps them off the network.
    env = {**os.environ, "LCM_DEFAULT_URL": "memq://"}
    leaked = leaked_modules(
        "import dimos.robot.unitree.go2.blueprints.smart.unitree_go2",
        BLUEPRINT_MUST_NOT_IMPORT,
        env=env,
    )
    assert leaked == []


# Go2 replay needs go2_short.db, exceeding the CI download limit.
@pytest.mark.self_hosted
def test_go2_daemon_serves_coordinator_ping_over_zenoh(tmp_path: Path) -> None:
    run_daemon_over_zenoh(tmp_path, "unitree-go2-basic")
