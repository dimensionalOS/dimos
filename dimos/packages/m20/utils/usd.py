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
import math
from pathlib import Path
import warnings

import numpy as np
from numpy.typing import NDArray

from dimos.hardware.hardware_module import Mount, Mounts, hardware_frame_ids
from dimos.packages.m20.modules.airy.frames import AIRY_FRAMES, AIRY_USD_PATH
from dimos.packages.m20.modules.rockchip_h264.frames import CAMERAS_FRAMES, CAMERAS_USD_PATH
from dimos.packages.m20.modules.yesense.frames import YESENSE_FRAMES, YESENSE_USD_PATH
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_frame_pose

M20_USD_PATH = Path(__file__).parents[1] / "assets" / "m20.usda"
# Its root link; named here so building a blueprint needs no USD read.
M20_BODY = "M20/base_link"
# Its top frame, which the body link hangs under.
M20_TOP = M20_BODY.partition("/")[0]
# Where its two Airys (placed and turned as the vendor URDF and driver config put them), its camera pair and Yesense IMU sit (each x forward), as prims of its USD.
M20_MOUNTS = Mounts(
    f"{M20_BODY}/front_lidar",
    f"{M20_BODY}/rear_lidar",
    f"{M20_BODY}/cameras",
    imu=f"{M20_BODY}/imu",
)


def m20_usd() -> UsdModel:
    return UsdModel.from_file(M20_USD_PATH)


def _device_frame(usd_path: Path, frames: dict[str, str], mount: Mount) -> str:
    """The tf frame id of a device USD's root link, named by ``frames``, when it sits on ``mount``: what its sim twin and its real driver stamp."""
    usd = UsdModel.from_file(usd_path)
    return hardware_frame_ids(usd, frames, mount.name)[usd.root_link]


@cache
def airy_frame(mount: Mount) -> str:
    """The frame of the Airy on ``mount``: its sweeps and its IMU samples (rotated into the lidar's axes) are both stamped with it."""
    return _device_frame(AIRY_USD_PATH, AIRY_FRAMES, mount)


@cache
def imu_frame() -> str:
    """The frame the Yesense body IMU's samples are stamped with."""
    return _device_frame(YESENSE_USD_PATH, YESENSE_FRAMES, M20_MOUNTS.imu)


@cache
def _mount_matrix(mount: Mount) -> NDArray[np.float64]:
    usd = m20_usd()
    base, at = (usd_frame_pose(usd.usd, path, usd.asset_root) for path in (M20_BODY, mount.frame))
    return np.asarray(np.linalg.inv(base) @ at, dtype=np.float64)


def _device_matrix(mount: Mount, usd_path: Path, frame: str | None = None) -> NDArray[np.float64]:
    """Where ``frame`` (default: its root link) of the device USD at ``usd_path`` sits in base_link when its top frame is on ``mount``."""
    usd = UsdModel.from_file(usd_path)
    frame = frame or usd.root_link
    top, at = (usd_frame_pose(usd.usd, path, usd.asset_root) for path in (usd.top_frame, frame))
    return np.asarray(_mount_matrix(mount) @ np.linalg.inv(top) @ at, dtype=np.float64)


def _xyz_rpy(
    pose: NDArray[np.float64],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    from scipy.spatial.transform import Rotation

    x, y, z = (float(v) for v in pose[:3, 3])
    # The Airys pitch exactly 90 deg, where the angles aren't unique (scipy warns); any of them is the same turn.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        roll, pitch, yaw = Rotation.from_matrix(pose[:3, :3]).as_euler("xyz")
    return (x, y, z), (float(roll), float(pitch), float(yaw))


@cache
def mount_pose(
    mount: Mount,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Where ``mount`` sits in base_link as m20.usda puts it: x, y, z (m) and roll, pitch, yaw (rad, applied z then y then x)."""
    return _xyz_rpy(_mount_matrix(mount))


@cache
def airy_pose(
    mount: Mount,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Where the frame of the Airy on ``mount`` sits in that mount's frame: x, y, z (m) and roll, pitch, yaw (rad, applied z then y then x)."""
    return _xyz_rpy(np.linalg.inv(_mount_matrix(mount)) @ _device_matrix(mount, AIRY_USD_PATH))


@cache
def imu_position() -> tuple[float, float, float]:
    """Where the Yesense's frame sits in its mount's frame (m); its mount holds it unturned."""
    mount = M20_MOUNTS.imu
    return _xyz_rpy(np.linalg.inv(_mount_matrix(mount)) @ _device_matrix(mount, YESENSE_USD_PATH))[
        0
    ]


@cache
def camera_pose(side: str) -> tuple[tuple[float, float, float], float]:
    """Where the ``side`` ("front" or "rear") camera sits in base_link: x, y, z (m) and its turn about z (rad), from its optical frame (z forward, x right, y down)."""
    optical = _device_matrix(
        M20_MOUNTS.cameras, CAMERAS_USD_PATH, CAMERAS_FRAMES[f"{side}_camera_optical"]
    )
    forward, right = optical[:3, 2], optical[:3, 0]
    if not np.allclose((forward[2], right[2]), 0.0):
        raise ValueError(f"the {side} camera is tilted, but its driver turns it only about z")
    return _xyz_rpy(optical)[0], math.atan2(float(forward[1]), float(forward[0]))
