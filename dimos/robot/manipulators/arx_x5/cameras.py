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

"""The RoboDojo X5 rig's three cameras as standard data: ``CameraInfo`` and tf mounts.

RoboDojo's observations carry no calibration (``env_cfg/arx_x5.yml`` sets
``intrinsic_matrix: false``), so these are its published camera model: 640x480 pinholes
with the principal point at the image centre and no distortion. The head camera
(fx = fy = 288.1325) is fixed in the world, 30 deg down; each wrist camera
(fx = fy = 397.0413) is bolted to its arm's ``link6``. HexaShell's ``camera_model.json``
holds the same numbers, and the frames match the simulator's camera poses
(``test_config.py``).

Each camera's optical frame is its ``frame_id``: the connection stamps its images and
``CameraInfo`` with it, and :func:`x5_camera_mounts` puts it in tf. The mounts are for
``ManipulationModule.static_transforms``, which stamps them with each joint state it
publishes; the wrist mounts hang off ``<side>_link6``, which it publishes only when the
model's ``tf_extra_links`` holds :data:`X5_CAMERA_TF_LINKS` (as ``X5_SELF_MASK_LINKS`` does).
"""

from __future__ import annotations

from dataclasses import dataclass

from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_WRIST_CAMERA_RPY,
    X5_WRIST_CAMERA_XYZ,
    x5_frame,
)
from dimos.simulation.robodojo.rig import ROBODOJO_RIG, RoboDojoRig, Vector3 as Xyz


@dataclass(frozen=True)
class X5Camera:
    """One camera of the rig.

    Attributes:
        name: RoboDojo's name for it, which the connection's ports are named after
            (``<name>_image``, ``<name>_camera_info``).
        frame: Its optical frame (OpenCV: x right, y down, z forward).
        parent: The frame it is mounted on.
        xyz: Its position in ``parent`` (m).
        rpy: Its orientation in ``parent``: fixed-axis roll, pitch, yaw (rad), as in URDF.
        focal_px: fx = fy, in pixels.
    """

    name: str
    frame: str
    parent: str
    xyz: Xyz
    rpy: Xyz
    focal_px: float

    def info(self, rig: RoboDojoRig = ROBODOJO_RIG, ts: float = 0.0) -> CameraInfo:
        """Its calibration, stamped in its optical frame."""
        width, height = rig.image_size
        info = CameraInfo.from_intrinsics(
            fx=self.focal_px,
            fy=self.focal_px,
            cx=width / 2.0,
            cy=height / 2.0,
            width=width,
            height=height,
            frame_id=self.frame,
        )
        info.ts = ts
        return info

    def mount(self) -> Transform:
        """Its optical frame in ``parent``, as tf holds it."""
        x, y, z, w = Rotation.from_euler("xyz", self.rpy).as_quat()
        return Transform(
            translation=Vector3(*self.xyz),
            rotation=Quaternion(float(x), float(y), float(z), float(w)),
            frame_id=self.parent,
            child_frame_id=self.frame,
            ts=0.0,
        )


def x5_cameras(rig: RoboDojoRig = ROBODOJO_RIG) -> dict[str, X5Camera]:
    """The head and both wrist cameras, by RoboDojo's names."""
    return {
        "cam_head": X5Camera(
            "cam_head",
            "head_camera_optical",
            "world",
            rig.head_camera_xyz,
            rig.head_camera_rpy,
            rig.head_camera_focal_px,
        ),
        **{
            f"cam_{side}_wrist": X5Camera(
                f"cam_{side}_wrist",
                x5_frame(side, "wrist_camera_optical"),
                x5_frame(side, "link6"),
                X5_WRIST_CAMERA_XYZ,
                X5_WRIST_CAMERA_RPY,
                rig.wrist_camera_focal_px,
            )
            for side in SIDES
        },
    }


#: The rig's cameras, by RoboDojo's names: the head camera and one on each wrist.
X5_CAMERA_NAMES = ("cam_head", "cam_left_wrist", "cam_right_wrist")

#: The links ManipulationModule must publish (``tf_extra_links``) to carry the wrist mounts.
X5_CAMERA_TF_LINKS = tuple(x5_frame(side, "link6") for side in SIDES)


def x5_camera_infos(rig: RoboDojoRig = ROBODOJO_RIG, ts: float = 0.0) -> dict[str, CameraInfo]:
    """Each camera's ``CameraInfo`` by RoboDojo's name."""
    return {name: camera.info(rig, ts) for name, camera in x5_cameras(rig).items()}


def x5_camera_mounts(rig: RoboDojoRig = ROBODOJO_RIG) -> list[Transform]:
    """Every camera's mount, for ``ManipulationModule.static_transforms``."""
    return [camera.mount() for camera in x5_cameras(rig).values()]
