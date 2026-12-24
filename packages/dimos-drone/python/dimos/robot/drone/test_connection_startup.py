# Copyright 2025-2026 Dimensional Inc.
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


from __future__ import annotations

from itertools import count
from unittest.mock import Mock, patch

import pytest

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.robot.drone import connection_module, mavlink_connection


def test_blank_mavlink_endpoint_is_rejected() -> None:
    parser = BlueprintConfigParser(connection_module.DroneConnectionModule.blueprint())
    with pytest.raises(BlueprintConfigError, match="MAVLink connection string cannot be blank"):
        parser.parse(["--droneconnectionmodule.connection-string", " "], environ={})


@patch.object(connection_module, "DJIDroneVideoStream")
@patch.object(mavlink_connection, "mavutil")
def test_start_reports_connection_failure(mavutil: Mock, video: Mock) -> None:
    mavutil.mavlink_connection.side_effect = ConnectionRefusedError("connection refused")
    module = connection_module.DroneConnectionModule(connection_string="test-link")
    try:
        with pytest.raises(ConnectionError, match="MAVLink") as exc:
            module.start()
        assert isinstance(exc.value.__cause__, ConnectionRefusedError)
        video.assert_not_called()
    finally:
        module.stop()


@pytest.mark.parametrize("input_kind", ["ground-station", "empty"])
@patch.object(mavlink_connection, "mavutil")
@patch.object(mavlink_connection, "time")
def test_heartbeat_timeout_closes_connection_and_allows_retry(
    clock: Mock, mavutil: Mock, input_kind: str
) -> None:
    clock.monotonic.side_effect = count(0, 5)
    first, second = Mock(target_system=1), Mock(target_system=1)
    station, other, vehicle = Mock(), Mock(), Mock()
    for msg in (station, other, vehicle):
        msg.get_type.return_value = "HEARTBEAT"
    station.get_srcSystem.return_value = 1
    other.get_srcSystem.return_value = 2
    vehicle.get_srcSystem.return_value = 1
    first.recv_match.return_value = station if input_kind == "ground-station" else None
    first.probably_vehicle_heartbeat.return_value = False
    second.recv_match.side_effect = [station, other, vehicle]
    second.probably_vehicle_heartbeat.side_effect = [False, True, True]
    mavutil.mavlink_connection.side_effect = [first, second]
    conn = mavlink_connection.MavlinkConnection("test-link")

    with patch.object(conn, "update_telemetry"):
        assert not conn.connect()
        assert not conn.connected
        first.close.assert_called_once_with()
        assert 1 <= first.recv_match.call_count <= 6

        assert conn.connect()
    assert conn.connected
    assert second.recv_match.call_count == 3
    conn.disconnect()
    second.close.assert_called_once_with()


@patch.object(mavlink_connection, "logger")
@patch.object(mavlink_connection, "mavutil")
def test_failed_close_preserves_connection_error(mavutil: Mock, logger: Mock) -> None:
    link = mavutil.mavlink_connection.return_value
    link.recv_match.side_effect = OSError("link read failed")
    link.close.side_effect = OSError("close failed")
    conn = mavlink_connection.MavlinkConnection("test-link")

    assert not conn.connect()

    link.close.assert_called_once_with()
    assert "link read failed" in logger.error.call_args.args[0]
    assert not conn.connected
    assert conn.mavlink is None
