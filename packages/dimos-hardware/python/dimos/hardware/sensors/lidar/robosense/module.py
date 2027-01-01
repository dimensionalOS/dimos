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

"""Python NativeModule wrapper for the Rust RoboSense Airy driver (the robosense-airy crate).

Usage::
    from dimos.hardware.sensors.lidar.robosense.module import Airy
    from dimos.core.coordination.blueprints import autoconnect

    autoconnect(
        Airy.blueprint(group="224.10.10.201", lidar_ip="10.21.33.201", msop_port=6691, difop_port=7781, imu_port=6681),
        SomeConsumer.blueprint(),
    )

The vendor driver can keep running: the sockets share the ports and multicast delivers to both.
"""

from __future__ import annotations

import ipaddress
from typing import TYPE_CHECKING, Any

from pydantic import Field
import requests

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.spec import perception
from dimos.utils.generic import get_local_ips
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class AiryConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-hardware/crates/dimos-robosense"
    executable: str = "result/bin/airy_native"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-robosense"
    stdin_config: bool = True
    base_fields: frozenset[str] = frozenset({"frame_id"})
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
    # Each sweep goes out as one cloud: x, y, z, intensity (f32), offset_time (u32 ns after the stamp), ring (u16).
    frame_id: str = "lidar_link"
    # IMU messages' frame; imu_in_lidar_frame rotates samples into the lidar's axes, so normally the lidar frame.
    imu_frame_id: str = "lidar_link"
    imu_in_lidar_frame: bool = True
    # Seconds reboot() waits on the lidar's web server; raise it on a slow link.
    reboot_request_timeout_s: float = Field(default=3.0, gt=0)
    # The frame the lidar is mounted on; with one set, mount_parent_frame_id -> frame_id goes out on tf with each scan.
    mount_parent_frame_id: str | None = None
    # The lidar's position (m) and roll, pitch, yaw (rad) in mount_parent_frame_id.
    mount_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mount_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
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
    # Power cycles per outage once the reboots are spent ("<frame_id> cycle" on lidar_command), backoff doubling; 0 = none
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
            "mount_parent_frame_id",
        ):
            config[key] = getattr(self, key)
        # JSON arrays, as the rust [f64; 3] reads them
        for key in ("mount_xyz", "mount_rpy"):
            config[key] = list(getattr(self, key))
        return config


# the reboot() RPC's own settings, which the rust struct does not take
PYTHON_ONLY_FIELDS = frozenset({"reboot_request_timeout_s"})


def soft_reset(lidar_ip: str, timeout_s: float) -> None:
    """Reboot one Airy through its web server: the POST its Firmware_Update page sends (no power rail is touched)."""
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
    """``configured`` when it is a local address, else the local NIC on the lidar's /24; RuntimeError when there is none.

    No bind test: the Airy's sockets share their ports with the vendor driver.
    """
    local_ips = [ip for ip, _iface in get_local_ips()]
    if configured and configured in local_ips:
        return configured
    try:
        lidar_net = ipaddress.IPv4Network(f"{lidar_ip}/24", strict=False)
        on_subnet = [ip for ip in local_ips if ipaddress.IPv4Address(ip) in lidar_net]
    except ValueError:
        on_subnet = []
    if not on_subnet:
        raise RuntimeError(
            f"{label}: no local address on {lidar_ip}'s subnet (local: {', '.join(local_ips) or 'none'}); "
            "bring up the lidar NIC or set host_ip"
        )
    return on_subnet[0]


def _resolved_host_ip(config: AiryConfig) -> str | None:
    """host_ip as given, else the local NIC on lidar_ip's subnet, else None (any interface)."""
    if config.host_ip is not None or not config.lidar_ip:
        return config.host_ip
    return resolve_host_ip(config.lidar_ip, None, label="Airy")


class Airy(NativeModule, perception.Lidar, perception.IMU):
    config: AiryConfig

    lidar: Out[PointCloud2]
    imu: Out[Imu]
    tf: Out[TFMessage]
    # "<frame_id> cycle": the no-scan watchdog asking for a power cycle once its reboots are spent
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
            raise ValueError("Airy.reboot needs lidar_ip")
        logger.warning(
            "rebooting Airy %s (%s) on request", self.config.frame_id, self.config.lidar_ip
        )
        soft_reset(self.config.lidar_ip, self.config.reboot_request_timeout_s)
        return f"reboot sent to {self.config.lidar_ip}"


# Verify protocol port compliance (mypy will flag missing ports)
if TYPE_CHECKING:
    Airy()
