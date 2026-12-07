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

"""Python NativeModule wrapper for the Rust Livox Mid-360 driver.

Usage::
    from dimos.hardware.sensors.lidar.livox.module import Mid360
    from dimos.core.coordination.blueprints import autoconnect

    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    ModuleCoordinator.build(autoconnect(
        Mid360.blueprint(lidar_ip="192.168.1.155"),  # host_ip auto-detected
        SomeConsumer.blueprint(),
    )).loop()
"""

from __future__ import annotations

from pathlib import Path
import sys
from typing import TYPE_CHECKING, Any, Literal

from pydantic import Field, field_validator

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, native_hardware
from dimos.hardware.sensors.lidar.livox.net import resolve_host_ip
from dimos.hardware.sensors.lidar.livox.ports import (
    SDK_CMD_DATA_PORT,
    SDK_HOST_CMD_DATA_PORT,
    SDK_HOST_IMU_DATA_PORT,
    SDK_HOST_POINT_DATA_PORT,
    SDK_HOST_PUSH_MSG_PORT,
    SDK_IMU_DATA_PORT,
    SDK_MULTICAST_GROUP,
    SDK_POINT_DATA_PORT,
    SDK_PUSH_MSG_PORT,
)
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.spec import perception


class Mid360Config(NativeModuleConfig, HardwareModuleConfig):
    source_dir: str | None = "dimos/hardware/sensors/lidar/livox/rust"
    executable: str = "result/bin/mid360_native"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True
    usd: UsdModel = UsdModel.from_file(Path(__file__).parent / "assets" / "mid360.usda")
    # The frames its clouds and imu samples are stamped with, by role.
    tf_frames_local: dict[str, str] = Field(
        default_factory=lambda: {
            "lidar_link": "mid360/lidar_link",
            "imu_link": "mid360/lidar_link/imu_link",
        }
    )
    # None derives host_ip from a NIC on the lidar's subnet; a box with two links
    # into that subnet sets it explicitly.
    host_ip: str | None = None
    # Required for a live sensor.
    lidar_ip: str | None = None
    frequency: float = 10.0
    enable_imu: bool = True
    # Replay this capture instead of a live sensor. host_ip/lidar_ip are unused.
    pcap: str | None = None
    # Replay speed relative to capture time. None runs flat-out.
    replay_rate: float | None = Field(default=1.0, gt=0)
    # Seconds a replay holds its first packet, so consumers can subscribe first.
    replay_delay: float = Field(default=0.0, ge=0)
    # Multicast group the device streams to. None receives unicast only, which
    # loopback replay needs and macOS requires (see virtual_mid360).
    multicast_ip: str | None = Field(
        default_factory=lambda: None if sys.platform == "darwin" else SDK_MULTICAST_GROUP
    )
    # Wire layout per point:
    #   "minimal" x,y,z,offset_time                    - 16 B (default)
    #   "full"    x,y,z,intensity,offset_time,tag,line - 22 B
    #   "legacy"  x,y,z,intensity                      - 16 B
    point_format: Literal["full", "minimal", "legacy"] = "minimal"

    # SDK port configuration (see livox/ports.py for defaults)
    cmd_data_port: int = SDK_CMD_DATA_PORT
    push_msg_port: int = SDK_PUSH_MSG_PORT
    point_data_port: int = SDK_POINT_DATA_PORT
    imu_data_port: int = SDK_IMU_DATA_PORT
    host_cmd_data_port: int = SDK_HOST_CMD_DATA_PORT
    host_push_msg_port: int = SDK_HOST_PUSH_MSG_PORT
    host_point_data_port: int = SDK_HOST_POINT_DATA_PORT
    host_imu_data_port: int = SDK_HOST_IMU_DATA_PORT

    @field_validator("frame_id")
    @classmethod
    def _refuse_frame_id(cls, value: str | None) -> str | None:
        if value:
            raise ValueError(
                "the Mid360 stamps its clouds and imu samples with its USD's frames "
                "(tf_frames_local), so frame_id (which nothing reads) is refused; namespace "
                "the blueprint or name its USD frames in tf_frames_local instead"
            )
        return value

    @field_validator("pcap")
    @classmethod
    def _pcap_path_present(cls, value: str | None) -> str | None:
        if value == "":
            raise ValueError("pcap is empty; set DIMOS_MID360_PCAP or pass a path")
        return value

    def to_config_dict(self) -> dict[str, Any]:
        config = super().to_config_dict()
        # The rust struct has every key. None crosses as an explicit null.
        for key in ("host_ip", "lidar_ip", "pcap", "replay_rate", "multicast_ip"):
            config[key] = getattr(self, key)
        return config


def _resolved_host_ip(config: Mid360Config) -> str | None:
    """Live mode derives host_ip from a NIC on the lidar's subnet. Replay skips it."""
    if config.pcap is not None:
        return config.host_ip
    if not config.lidar_ip:
        raise RuntimeError(
            "Mid360: lidar_ip is not set. Pass --mid360.lidar-ip, set it in the blueprint, "
            "or set MID360__LIDAR_IP in the environment."
        )
    return resolve_host_ip(config.lidar_ip, config.host_ip, label="Mid360")


@native_hardware
class Mid360(NativeModule, HardwareModule, perception.Lidar, perception.IMU):
    config: Mid360Config

    lidar: Out[PointCloud2]
    imu: Out[Imu]

    @rpc
    def start(self) -> None:
        self.config.host_ip = _resolved_host_ip(self.config)
        super().start()

    @rpc
    def stop(self) -> None:
        super().stop()


# Verify protocol port compliance (mypy will flag missing ports)
if TYPE_CHECKING:
    Mid360()
