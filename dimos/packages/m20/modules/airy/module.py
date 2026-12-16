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

"""The M20's RoboSense Airy lidars as a HardwareModule: the native ``m20_airy`` driver (the robosense-airy crate), its sweeps and IMU samples stamped with its USD's frame, placed by the mount it is attached to.

Usage::
    from dimos.packages.m20.modules.airy.module import M20Airy

    M20Airy.attach(M20_MOUNTS.front_lidar, group="224.10.10.201", lidar_ip="10.21.33.201", msop_port=6691, difop_port=7781, imu_port=6681)

The vendor driver can keep running: the sockets share the ports and multicast delivers to both.
"""

from __future__ import annotations

import ipaddress
import socket
from typing import TYPE_CHECKING, Any

import psutil
from pydantic import Field, field_validator
import requests

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.packages.m20.modules.airy.frames import AIRY_FRAMES, AIRY_USD_PATH
from dimos.robot.assets.model import UsdModel
from dimos.spec import perception
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class M20AiryConfig(NativeModuleConfig, HardwareModuleConfig):
    source_dir: str | None = "dimos/packages/m20/modules/airy/rust"
    executable: str = "result/bin/m20_airy"
    build_command: str | None = "nix build -L -f ../../../../../../native/rust dimos-m20-airy"
    stdin_config: bool = True
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(AIRY_USD_PATH))
    # The frames its sweeps and imu samples are stamped with, by role, as its sim twin names them; the IMU samples come in the lidar's axes and frame.
    tf_frames_local: dict[str, str] = Field(
        default_factory=lambda: {**AIRY_FRAMES, "imu_link": AIRY_FRAMES["lidar_link"]}
    )
    # Multicast group the lidar sends to. None listens for unicast.
    group: str | None = None
    # Address of the local NIC on the lidar's network. None derives it from lidar_ip.
    host_ip: str | None = None
    # The lidar's address: finds host_ip, and is where reboot() and the no-scan watchdog send the lidar's reset.
    lidar_ip: str | None = None
    # rs_driver's defaults; the Airy's DIFOP lists what a unit is set to.
    msop_port: int = 6699
    difop_port: int = 7788
    imu_port: int = 6688
    enable_imu: bool = True
    # Seconds reboot() waits on the lidar's web server; raise it on a slow link.
    reboot_request_timeout_s: float = Field(default=3.0, gt=0)
    # Range filter in metres; both 0 keeps the Airy's own 0.1..60 m.
    min_distance: float = Field(default=0.0, ge=0)
    max_distance: float = Field(default=0.0, ge=0)
    # True stamps with the lidar's clock (PTP-synced), False with the host clock at receipt.
    use_lidar_clock: bool = False
    # CPUs the driver runs on (every thread); empty leaves it where its host started it
    cpus: list[int] = Field(default_factory=list)
    # True rounds x / y / z as the vendor's rs_driver build (GCC, aarch64) does: its multiply-adds fused.
    fused_multiply_add: bool = False
    # Azimuth window in degrees (start == end keeps all) and the azimuth where a scan ends.
    start_angle: float = 0.0
    end_angle: float = 360.0
    split_angle: float = 0.0
    # Keep every Nth point of a scan / every Nth scan.
    decimate_points: int = Field(default=1, ge=1)
    decimate_scans: int = Field(default=1, ge=1)
    # Scans / IMU samples waiting to publish (full = dropped); the 200 Hz IMU's deeper queue absorbs publish jitter.
    scan_queue: int = Field(default=1, ge=1)
    imu_queue: int = Field(default=8, ge=1)
    # SO_RCVBUF for the point socket in bytes. None keeps the OS default.
    recv_buffer_bytes: int | None = None
    # Seconds without a sweep before the lidar at lidar_ip is rebooted (0 = off); 10 s = 100 missed sweeps, past any hiccup.
    no_scan_reboot_s: float = Field(default=10.0, ge=0)
    # Watchdog checks per no_scan_reboot_s (20: a reboot at most 5% late); one check is also the reboot request's timeout.
    no_scan_checks: int = Field(default=20, ge=1)
    # Before the first sweep: room for a lidar still booting with the robot (Airy boot time unmeasured; ~30 s guessed).
    startup_grace_s: float = Field(default=60.0, ge=0)
    # Wait after a reboot before the next, doubling each attempt (60, 120 s): longer than the lidar's reboot.
    reboot_backoff_s: float = Field(default=60.0, ge=0)
    # Reboots per outage; sweeps coming back reset the count.
    reboot_max_attempts: int = Field(default=3, ge=0)
    # Power cycles per outage once the reboots are spent ("<lidar frame id> cycle" on lidar_command), backoff doubling; 0 = none
    power_cycle_max_attempts: int = Field(default=0, ge=0)
    power_cycle_backoff_s: float = Field(default=60.0, ge=0)

    def to_config_dict(self) -> dict[str, Any]:
        config = super().to_config_dict()
        for key in PYTHON_ONLY_FIELDS:
            config.pop(key)
        # The rust struct has every key. None crosses as an explicit null.
        for key in (
            "group",
            "host_ip",
            "lidar_ip",
            "recv_buffer_bytes",
        ):
            config[key] = getattr(self, key)
        return config

    @field_validator("frame_id")
    @classmethod
    def _refuse_frame_id(cls, value: str | None) -> str | None:
        if value:
            raise ValueError(
                "the Airy stamps its sweeps and imu samples with its USD's frames "
                "(tf_frames_local), so frame_id (which nothing reads) is refused; mount it "
                "(M20Airy.attach) or name its USD frames in tf_frames_local instead"
            )
        return value


# the reboot() RPC's own settings, which the rust struct does not take
PYTHON_ONLY_FIELDS = frozenset({"reboot_request_timeout_s"})


def soft_reset(lidar_ip: str, timeout_s: float | None) -> None:
    """Reboot one Airy through its web server: the POST its Firmware_Update page sends (no power rail is touched); None waits as long as it takes."""
    try:
        response = requests.post(
            f"http://{lidar_ip}/soft_reset",
            data=b"",
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            timeout=timeout_s,
        )
        response.raise_for_status()
    except requests.Timeout:
        # the lidar can reset right after taking the POST and go quiet; a refused connection is still an error
        pass
    except requests.ConnectionError as error:
        # reset mid-answer: the request was taken. Refused (nothing listening) never reached the lidar.
        if "refused" in str(error).lower():
            raise


def resolve_host_ip(lidar_ip: str, configured: str | None, *, label: str) -> str:
    """``configured`` if local, else the local address whose netmask holds the lidar (no bind test: the vendor driver shares the ports)."""
    networks = [
        ipaddress.IPv4Interface(f"{addr.address}/{addr.netmask}")
        for addrs in psutil.net_if_addrs().values()
        for addr in addrs
        if addr.family == socket.AF_INET and addr.netmask and not addr.address.startswith("127.")
    ]
    local_ips = [str(network.ip) for network in networks]
    if configured and configured in local_ips:
        return configured
    try:
        lidar = ipaddress.IPv4Address(lidar_ip)
        on_subnet = [str(network.ip) for network in networks if lidar in network.network]
    except ValueError:
        on_subnet = []
    if not on_subnet:
        raise RuntimeError(
            f"{label}: no local address on {lidar_ip}'s subnet (local: {', '.join(local_ips) or 'none'}); "
            "bring up the lidar NIC or set host_ip"
        )
    return on_subnet[0]


def _resolved_host_ip(config: M20AiryConfig) -> str | None:
    """host_ip as given, else the local NIC on lidar_ip's subnet, else None (any interface)."""
    if config.host_ip is not None or not config.lidar_ip:
        return config.host_ip
    return resolve_host_ip(config.lidar_ip, None, label="Airy")


class M20Airy(NativeModule, HardwareModule, perception.Lidar, perception.IMU):
    config: M20AiryConfig

    lidar: Out[PointCloud2]
    imu: Out[Imu]
    # "<lidar frame id> cycle": the no-scan watchdog asking for a power cycle once its reboots are spent
    lidar_command: Out[String]

    @rpc
    def start(self) -> None:
        self.config.host_ip = _resolved_host_ip(self.config)
        super().start()

    @rpc
    def stop(self) -> None:
        super().stop()

    @rpc
    def reboot(self) -> str:
        """Reboot this Airy (POST /soft_reset to lidar_ip); its sweeps come back once it has booted."""
        if not self.config.lidar_ip:
            raise ValueError("M20Airy.reboot needs lidar_ip")
        logger.warning(
            "rebooting Airy %s (%s) on request", self.tf_frames["lidar_link"], self.config.lidar_ip
        )
        soft_reset(self.config.lidar_ip, self.config.reboot_request_timeout_s)
        return f"reboot sent to {self.config.lidar_ip}"


# Verify protocol port compliance (mypy will flag missing ports)
if TYPE_CHECKING:
    M20Airy()
