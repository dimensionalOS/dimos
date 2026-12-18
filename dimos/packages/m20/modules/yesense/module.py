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

"""The M20's Yesense body IMU read straight off its serial port by the native ``m20_yesense_imu`` module (the yesense-imu crate), every frame.

The device owns its serial port, so nothing else may read it at once (on the M20, stop the vendor ``yesense_node``
first). Samples are stamped with their host receive time, in its USD's ``imu_link``. With ``body_axes`` (the default) the
vectors and orientation are rotated by ``mount_rpy_rad`` into the axes of the frame it mounts on, so its mount must hold
it unturned; without it they stay in the sensor's axes and the mount must carry the sensor's turn.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import Field, field_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.packages.m20.modules.yesense.frames import YESENSE_FRAMES, YESENSE_USD_PATH
from dimos.robot.assets.model import UsdModel


class M20YesenseImuConfig(NativeModuleConfig, HardwareModuleConfig):
    source_dir: str | None = "dimos/packages/m20/modules/yesense/rust"
    executable: str = "result/bin/m20_yesense_imu"
    build_command: str | None = (
        "nix build -L -f ../../../../../../native/rust dimos-m20-yesense-imu"
    )
    stdin_config: bool = True
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(YESENSE_USD_PATH))
    # The frame its samples are stamped with, by role, as its sim twin names it.
    tf_frames_local: dict[str, str] = Field(default_factory=lambda: dict(YESENSE_FRAMES))

    # The serial port the Yesense streams its frames of accel, gyro and Euler angles on, and its rate.
    device: str = "/dev/ttyUSB0"
    baud: int = Field(default=115200, ge=1, le=4294967295)
    # The sensor's roll, pitch, yaw (rad) in the frame it mounts on, which body_axes rotates the samples by.
    mount_rpy_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)
    body_axes: bool = True
    read_chunk_bytes: int = Field(default=256, ge=1)
    # Read with this syscall number instead of read(2), for a kernel that only delivers the UART that way (0 = read(2)).
    read_syscall: int = Field(default=0, ge=0)
    # Read one frame of this many bytes at a time (sync 'Y' 'S', then the rest) as the M20's yesense_node (0 = chunks).
    frame_sync_bytes: int = Field(default=0, ge=0)
    # Bytes the decoder holds waiting for a frame before dropping the oldest.
    max_buffered_bytes: int = Field(default=4096, ge=7)
    retry_s: float = Field(default=2.0, ge=0.1, le=60.0)

    @field_validator("frame_id")
    @classmethod
    def _refuse_frame_id(cls, value: str | None) -> str | None:
        if value:
            raise ValueError(
                "the Yesense stamps its samples with its USD's imu_link (tf_frames_local), so "
                "frame_id (which nothing reads) is refused; mount it (M20YesenseImu.attach) instead"
            )
        return value


class M20YesenseImu(NativeModule, HardwareModule):
    """A Yesense IMU as ``sensor_msgs/Imu``, every frame."""

    config: M20YesenseImuConfig

    imu: Out[Imu]
    # rt/IMU_DATA's roll, pitch, yaw (deg) as the vendor yesense_node writes them (what rl_deploy's gravity uses)
    imu_rpy: Out[Vector3]


if TYPE_CHECKING:
    M20YesenseImu()
