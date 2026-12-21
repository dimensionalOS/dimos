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


"""Raw Go2 DDS recordings open through `Go2McapStore`, which adds the Go2 codecs."""

from dataclasses import asdict
import json

from mcap.writer import Writer

from dimos.robot.unitree.go2.dds.msgs.ControlEvent import ControlEvent
from dimos.robot.unitree.go2.dds.msgs.Telemetry import Telemetry
from dimos.robot.unitree.go2.dds.store import Go2McapStore

TELEMETRY = Telemetry(
    type="telemetry",
    battery=0.785,
    body_h=0.3,
    current_a=1.0,
    imu_hz=100.0,
    lidar=True,
    lidar_hz=10.0,
    lowstate_hz=50.0,
    mode=0,
    obstacle=False,
    odom_hz=50.0,
    points_per_s=1000.0,
    rage=False,
    recording={"active": False},
    rss_mb=128.0,
    sportmode_hz=50.0,
    vel=[0.0, 0.0],
    yaw=0.0,
)


def test_go2_streams_decode_with_log_time(tmp_path):
    path = tmp_path / "go2.mcap"
    with path.open("wb") as output:
        writer = Writer(output)
        writer.start(profile="ros2")
        # An empty DDS stream keeps its Go2 name; the JSON channels prove decoding and timing.
        writer.register_channel(topic="rt/utlidar/imu", message_encoding="cdr", schema_id=0)
        for topic, payload in [
            ("telemetry", json.dumps(asdict(TELEMETRY)).encode()),
            ("control_log", b'{"type":"velocity_input","lx":0.5,"extra":"dropped"}'),
        ]:
            channel = writer.register_channel(topic=topic, message_encoding="json", schema_id=0)
            writer.add_message(
                channel_id=channel,
                log_time=20_000_000_000,
                publish_time=12_500_000_000,
                data=payload,
            )
        writer.finish()

    with Go2McapStore(path=str(path)) as store:
        assert sorted(store.list_streams()) == ["control_log", "imu", "telemetry"]
        telemetry = store.streams.telemetry.first()
        assert telemetry.data == TELEMETRY
        assert telemetry.ts == 20.0
        assert store.streams.control_log.first().data == ControlEvent(type="velocity_input", lx=0.5)
