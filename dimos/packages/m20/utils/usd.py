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

from functools import cache
from pathlib import Path
import warnings

import numpy as np

from dimos.hardware.hardware_module import Mount, Mounts, hardware_frame_ids
from dimos.hardware.sensors.lidar.robosense.module import AiryConfig
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_frame_pose

M20_USD_PATH = Path(__file__).parents[1] / "assets" / "m20.usda"
# Its root link; named here so building a blueprint needs no USD read.
M20_BODY = "M20/base_link"
# Where its two Airys (placed and turned as the vendor URDF and driver config put them), two cameras and Yesense IMU sit (each x forward), as prims of its USD; the real camera pair sits on cameras.
M20_MOUNTS = Mounts(
    f"{M20_BODY}/front_lidar",
    f"{M20_BODY}/rear_lidar",
    f"{M20_BODY}/front_camera",
    f"{M20_BODY}/rear_camera",
    f"{M20_BODY}/cameras",
    imu=f"{M20_BODY}/imu",
)


def m20_usd() -> UsdModel:
    return UsdModel.from_file(M20_USD_PATH)


def airy_frame(mount: Mount, role: str = "lidar_link") -> str:
    """The tf frame id of an Airy's USD frame ``role`` when it sits on ``mount``: what its sweeps (lidar_link) are stamped with."""
    config = AiryConfig()
    return hardware_frame_ids(config.usd, config.tf_frames_local, mount.name)[role]


@cache
def mount_pose(
    mount: Mount,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Where ``mount`` sits in base_link as m20.usda puts it: x, y, z (m) and roll, pitch, yaw (rad, applied z then y then x)."""
    usd = m20_usd()
    base, at = (usd_frame_pose(usd.usd, path, usd.asset_root) for path in (M20_BODY, mount.frame))
    pose = np.linalg.inv(base) @ at
    x, y, z = (float(v) for v in pose[:3, 3])
    from scipy.spatial.transform import Rotation

    # The Airys pitch exactly 90 deg, where the angles aren't unique (scipy warns); any of them is the same turn.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        roll, pitch, yaw = Rotation.from_matrix(pose[:3, :3]).as_euler("xyz")
    return (x, y, z), (float(roll), float(pitch), float(yaw))
