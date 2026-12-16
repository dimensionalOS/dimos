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

"""One Hiking optical input for Sim2 and a native, unaligned D435 depth stream.

The controller computes frame age at inference from Image.ts. Never retime an
old frame here. The native Z16 camera verifies the factory 1 mm depth unit.
"""

import math

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.core.coordination.blueprints import Blueprint
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1_TORSO
from dimos.sim2.camera import SimCameraConfig
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.module import SimDepthCameraModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster

# 64x36 at 58 degrees vertical, cropped to rows [18,36), columns [16,48).
_FOCAL = 18 / math.tan(math.radians(29))
_FAR = 2.5


def hiking_depth(image: Image) -> NDArray[np.float32]:
    """Convert metric optical Z or D435 millimetres to the actor's 18 by 32 input."""
    values = image.data
    if image.format == ImageFormat.DEPTH16 and values.dtype == np.uint16:
        scale = 0.001
    elif image.format == ImageFormat.DEPTH and values.dtype in (np.float32, np.float64):
        scale = 1.0
    else:
        raise ValueError("Hiking requires float depth in metres or unsigned Z16 millimetres")
    if values.shape == (18, 32):
        crop = values
    elif values.shape in ((270, 480), (36, 64)):
        # Match the released policy's nearest-neighbour sampling before cropping.
        crop = cv2.resize(values, (64, 36), interpolation=cv2.INTER_NEAREST)[18:, 16:48]
    else:
        raise ValueError(f"Unexpected Hiking depth image shape {values.shape}")
    z = crop.astype(np.float32) * np.float32(scale)
    holes = (z < 0.2) | ~np.isfinite(z)
    if holes.all():
        raise ValueError("Hiking depth crop contains no usable pixels")
    if holes.any():
        z[holes] = 0
        z = np.asarray(cv2.inpaint(z, holes.astype(np.uint8), 3, cv2.INPAINT_NS), dtype=np.float32)
    filtered = cv2.GaussianBlur(z, (3, 3), 1)
    return np.asarray(np.clip(filtered, 0.0, _FAR) / _FAR, dtype=np.float32)


def hiking_real_camera() -> Blueprint:
    """Use depth imager intrinsics. Color alignment would change the field of view."""
    return RealSenseCamera.blueprint(
        frame_id="camera",
        width=480,
        height=270,
        fps=60,
        enable_depth=True,
        require_metric_depth=True,
        enable_color=False,
        align_depth_to_color=False,
    ).remappings([(RealSenseCamera, "imu", "head_camera_imu")])


def hiking_sim_camera(mount: str, renderer_name: str = "main/camerarendermodule") -> Blueprint:
    """Mount the Hiking lens in the standard Sim2 G1 camera housing."""
    config = SimCameraConfig.model_construct()
    # Keep this a plain layer so importing the hardware blueprint never opens USD.
    # G1 torso->mount is (57.6235,17.53,429.87) mm at +47.6° pitch.
    # mount^-1 * reference D435 (-Z forward, +Y up converted to +Z forward, +Y down).
    model = UsdModel.from_layer(f"""#usda 1.0
(
    defaultPrim = "sim_camera"
    upAxis = "Z"
    metersPerUnit = 1
)
def Xform "sim_camera" {{
    def Xform "camera_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
        float physics:mass = {config.mass_kg}
        def Cube "housing" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {{
            double size = 1
            float3 xformOp:scale = {config.size_m}
            uniform token[] xformOpOrder = ["xformOp:scale"]
        }}
        def Xform "camera_optical" (prepend apiSchemas = ["IsaacSiteAPI"]) {{
            custom uniform token isaac:forwardAxis = "Z"
            double3 xformOp:translate = (-0.01180863, -0.00253, -0.00116736)
            quatf xformOp:orient = (0.50072506, -0.50102328, 0.50285274, -0.49536774)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
            def Camera "optics" {{
                float focalLength = {_FOCAL}
                float horizontalAperture = 32
                float verticalAperture = 18
                # USD's +Y is up. Keep only the half below the optical axis.
                float verticalApertureOffset = -9
                float3 xformOp:rotateXYZ = (180, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
            }}
        }}
    }}
}}
""")
    return SimDepthCameraModule.blueprint(
        attached_to=mount,
        usd=model,
        tf_frames_local=config.tf_frames_local,
        sensor=CameraConfig(
            frame_id="camera_optical",
            hz=25,
            color=False,
            depth=True,
            width=32,
            height=18,
            fx=_FOCAL,
            fy=_FOCAL,
            cx=16,
            cy=0,
        ),
        renderer_name=renderer_name,
    )


class HikingDepthRenderer:
    """Sim2 renderer for the single, cropped G1 depth camera. No graphics context."""

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        if len(cameras) != 1 or cameras[0].color or not cameras[0].depth:
            raise ValueError("Hiking requires one depth-only camera")
        self.camera = c = cameras[0]
        self.raycaster = MujocoRaycaster()
        # The depth imager is inside its own housing. The original Hiking
        # sensor also omits its host torso (including the head) from rays.
        robot = c.frame_id.rpartition("/camera/")[0]
        self.raycaster.load(scene, excluded_bodies=(f"{robot}/{G1_TORSO}".lstrip("/"),))
        geometry = self.raycaster.geometry
        self.site = geometry.model.site(c.frame_id).id
        self.housing = geometry.model.body(geometry.model.site_bodyid[self.site]).name
        y, x = np.indices((c.height, c.width), dtype=np.float64)
        rays = np.column_stack(
            ((x.ravel() + 0.5 - c.cx) / c.fx, (y.ravel() + 0.5 - c.cy) / c.fy, np.ones(x.size))
        )
        self.rays = rays / np.linalg.norm(rays, axis=1, keepdims=True)

    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
        c = self.camera
        if camera_ids != (c.frame_id,):
            raise ValueError("Expected the configured Hiking camera")
        self.raycaster.set_poses(sample)
        data = self.raycaster.geometry.data
        origin = data.site_xpos[self.site]
        world_rays = self.rays @ data.site_xmat[self.site].reshape(3, 3).T
        distances, _ = self.raycaster.cast(
            np.broadcast_to(origin, world_rays.shape), world_rays, exclude_body=self.housing
        )
        # Range along the ray -> optical Z. Misses see far, like the training camera.
        depth = np.where((distances < 0) | (distances > 8), _FAR, distances * self.rays[:, 2])
        return {
            c.frame_id: (
                np.empty((0, 0, 3), np.uint8),
                depth.reshape(c.height, c.width).astype(np.float32),
            )
        }

    def close(self) -> None:
        if hasattr(self, "raycaster"):
            self.raycaster.close()
