# Copyright 2026-2027 Dimensional Inc.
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

"""Smoke test of an installed dimos-drone.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from importlib.util import find_spec
from pathlib import Path
import socket
import subprocess
import sys
import threading

from pymavlink import mavutil

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.drone.mavlink_connection import MavlinkConnection
from dimos.robot.get_all_blueprints import get_blueprint_by_name

DIMOS = Path(sys.executable).with_name("dimos")
PORT = 14577
ALTITUDE_M = 12.5
LATITUDE = 37.78


def send_telemetry(stop: threading.Event) -> None:
    """What a drone sends: a heartbeat and its position, until told to stop."""
    encoder = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    heartbeat = encoder.heartbeat_encode(
        mavutil.mavlink.MAV_TYPE_QUADROTOR,
        mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
        mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE,
    )
    # Degrees times 1e7, millimeters, centimeters per second and centidegrees.
    position = encoder.global_position_int_encode(
        1000, int(LATITUDE * 1e7), int(-122.4 * 1e7), 20000, int(ALTITUDE_M * 1000), 0, 0, 0, 9000
    )
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        while not stop.wait(0.05):
            for message in (heartbeat, position):
                sender.sendto(message.pack(encoder), ("127.0.0.1", PORT))


if __name__ == "__main__":
    assert find_spec("torch") is None
    get_blueprint_by_name("drone-basic")

    poses: list[PoseStamped] = []
    connection = MavlinkConnection(f"udpin:127.0.0.1:{PORT}")
    connection.odom_stream().subscribe(poses.append)
    stop = threading.Event()
    drone = threading.Thread(target=send_telemetry, args=(stop,))
    drone.start()
    try:
        assert connection.connect()
        connection.update_telemetry(timeout=0.5)
    finally:
        stop.set()
        drone.join()
        connection.disconnect()
    telemetry = connection.get_telemetry()
    print(f"{len(poses)} poses from {sorted(telemetry)}")
    assert telemetry["HEARTBEAT"]["armed"] is True
    assert abs(telemetry["GLOBAL_POSITION_INT"]["lat"] - LATITUDE) < 1e-6
    assert abs(poses[-1].position.z - ALTITUDE_M) < 1e-6

    # The agentic blueprint needs more packages. The error names the first one.
    agentic = subprocess.run(
        [DIMOS, "--viewer", "none", "run", "drone-agentic"], capture_output=True, text=True
    )
    assert agentic.returncode != 0
    message = "blueprint drone-agentic needs dimos-agents: pip install dimos-agents"
    assert message in agentic.stdout + agentic.stderr, agentic.stdout + agentic.stderr
