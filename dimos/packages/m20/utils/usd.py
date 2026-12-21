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
from numpy.typing import NDArray

from dimos.hardware.hardware_module import Mount, Mounts, hardware_frame_ids
from dimos.packages.m20.modules.airy.frames import AIRY_FRAMES, AIRY_USD_PATH
from dimos.robot.assets.model import UsdModel
from dimos.utils.data import get_data
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.pxr import load_pxr

M20_USD_PATH = Path(__file__).parents[1] / "assets" / "m20.usda"
# Its root link; named here so building a blueprint needs no USD read.
M20_BODY = "M20/base_link"
# Where its two Airys (placed and turned as the vendor URDF and driver config put them), its two cameras (at the Deep Robotics docs' centers, x the way each looks) and its Yesense IMU (x forward) sit, as prims of its USD.
M20_MOUNTS = Mounts(
    f"{M20_BODY}/front_lidar",
    f"{M20_BODY}/rear_lidar",
    f"{M20_BODY}/front_camera",
    f"{M20_BODY}/rear_camera",
    imu=f"{M20_BODY}/imu",
)


def m20_usd() -> UsdModel:
    return UsdModel.from_file(M20_USD_PATH)


def m20_sim_usd() -> UsdModel:
    """m20.usda with its meshes and their look (one textured UsdPreviewSurface; visual only, in the data bucket so the robot, which reads only m20.usda, fetches nothing), for a sim to draw."""
    pxr = load_pxr()
    visuals = get_data("b60a9335f8c749d15648c0c6c8df4c9a/m20_visuals")
    layer = pxr.Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(M20_USD_PATH.read_text())
    pxr.UsdUtils.StitchLayers(layer, pxr.Sdf.Layer.FindOrOpen(str(visuals / "visuals.usda")))
    # the meshes' paths resolve from the archive, where they are
    return UsdModel.from_layer(layer.ExportToString(), visuals / M20_USD_PATH.name)


def _device_frame(usd_path: Path, frames: dict[str, str], mount: Mount) -> str:
    """The tf frame id of a device USD's root link, named by ``frames``, when it sits on ``mount``: what its sim twin and its real driver stamp."""
    usd = UsdModel.from_file(usd_path)
    return hardware_frame_ids(usd, frames, mount.name)[usd.root_link]


@cache
def airy_frame(mount: Mount) -> str:
    """The frame of the Airy on ``mount``: its sweeps and its IMU samples (rotated into the lidar's axes) are both stamped with it."""
    return _device_frame(AIRY_USD_PATH, AIRY_FRAMES, mount)


@cache
def _mount_matrix(mount: Mount) -> NDArray[np.float64]:
    usd = m20_usd()
    base, at = (usd_frame_pose(usd.usd, path, usd.asset_root) for path in (M20_BODY, mount.frame))
    return np.asarray(np.linalg.inv(base) @ at, dtype=np.float64)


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
