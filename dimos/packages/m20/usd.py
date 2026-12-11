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
"""The M20 as a USD, and the frames of it its other hardware mounts on: the real modules and their simulated twins share these."""

from pathlib import Path

from dimos.hardware.hardware_module import Mount, Mounts, hardware_frame_ids
from dimos.hardware.sensors.lidar.robosense.module import AiryConfig
from dimos.robot.assets.model import UsdModel

M20_USD_PATH = Path(__file__).parent / "assets" / "m20.usda"
# Its root link; named here so building a blueprint needs no USD read.
M20_BODY = "M20/base_link"
# Where its two Airys, two cameras and Yesense IMU sit (each x forward), as prims of its USD; the real camera pair sits on cameras.
M20_MOUNTS = Mounts(
    f"{M20_BODY}/front_lidar",
    f"{M20_BODY}/rear_lidar",
    f"{M20_BODY}/front_camera",
    f"{M20_BODY}/rear_camera",
    f"{M20_BODY}/cameras",
    imu=f"{M20_BODY}/imu_site",
)


def m20_usd() -> UsdModel:
    return UsdModel.from_file(M20_USD_PATH)


def airy_frame(mount: Mount, role: str = "lidar_link") -> str:
    """The tf frame id of an Airy's USD frame ``role`` when it sits on ``mount``: what its sweeps (lidar_link) are stamped with."""
    config = AiryConfig()
    return hardware_frame_ids(config.usd, config.tf_frames_local, mount.name)[role]
