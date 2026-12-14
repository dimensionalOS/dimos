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

"""A mounted camera device, rendered locally or by a shared Filament worker."""

import asyncio
from collections.abc import AsyncIterator, Coroutine
import math
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimSensorConfig
from dimos.sim2.mujoco.renders import RenderQuality
from dimos.sim2.mujoco.sensor_mount import SensorMount
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.view_sensor import ViewSensor
from dimos.spec import perception


def _camera_usd(mass_kg: float, size_m: tuple[float, float, float]) -> UsdModel:
    """Its body (x forward) with its mass and a box its size, the optical frame on it (z forward, x right, y down) as a plain prim, and a USD camera looking down its +x."""
    depth, width, height = size_m
    return UsdModel.from_layer(f"""#usda 1.0
(
    defaultPrim = "sim_camera"
    upAxis = "Z"
    metersPerUnit = 1
)
def Xform "sim_camera" {{
    def Xform "camera_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
        float physics:mass = {mass_kg}
        def Cube "housing" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {{
            double size = 1
            float3 xformOp:scale = ({depth}, {width}, {height})
            uniform token[] xformOpOrder = ["xformOp:scale"]
        }}
        def Xform "camera_optical" (prepend apiSchemas = ["IsaacSiteAPI"]) {{
            custom string isaac:description = "optical frame"
            custom uniform token isaac:forwardAxis = "Z"
            quatf xformOp:orient = (0.5, -0.5, 0.5, -0.5)
            uniform token[] xformOpOrder = ["xformOp:orient"]
            def Camera "optics" {{
                float focalLength = 20.784609
                float horizontalAperture = 32
                float verticalAperture = 24
                float3 xformOp:rotateXYZ = (180, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
            }}
        }}
    }}
}}
""")


class SimCameraConfig(SimSensorConfig):
    # Its body's mass and size (x, y, z: depth, width, height), a RealSense D435's; its housing collides, as a real one would.
    mass_kg: float = 0.072
    size_m: tuple[float, float, float] = (0.025, 0.09, 0.025)
    # Its USD, built from its mass and size unless given; its images are drawn from fovy, width and height, never from its lens.
    usd: UsdModel = Field(default=None, validate_default=False)  # type: ignore[assignment]

    @model_validator(mode="before")
    @classmethod
    def _camera_body(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            fields = cls.model_fields
            mass = data.get("mass_kg", fields["mass_kg"].default)
            size = data.get("size_m", fields["size_m"].default)
            data = {**data, "usd": _camera_usd(mass, tuple(size))}
        return data

    # Its optical frame, which its images and camera_info are in.
    tf_frames_local: dict[str, str] = {"camera_optical": "sim_camera/camera_link/camera_optical"}
    width: int = 640
    height: int = 480
    # Its vertical field of view, in degrees.
    fovy: float = 60.0
    rate_hz: float = 10.0
    # Local rendering only: views in flight, each its own render process on macOS.
    views: int = 4
    # Local renderer quality. Shared rendering uses Filament's native postprocessing.
    render: RenderQuality = RenderQuality()
    # A CameraRenderModule owns rendering and publishes on this device's streams.
    shared_renderer: bool = False


class SimCamera(ViewSensor, perception.Camera):
    """A camera on its mount, sending what a real camera module sends: color images and their camera_info, in its optical frame."""

    config: SimCameraConfig
    color_image: Out[Image]
    camera_info: Out[CameraInfo]

    async def main(self) -> AsyncIterator[None]:
        if self.config.shared_renderer:
            # Hardware lifecycle still publishes the USD, files and fixed TF.
            # Only articulated sensor housings need a local world subscription.
            running = None
            if self.moving_transforms(ts=0.0):
                self._world = self.mirror_world()
                running = asyncio.create_task(self._track_tf())
            yield
            if running is not None:
                running.cancel()
                await asyncio.gather(running, return_exceptions=True)
        else:
            async for _ in super().main():
                yield

    async def _track_tf(self) -> None:
        async for _ in self._world.ticks(self.config.rate_hz):
            self.publish_moving_tf(self._world.time)

    @rpc
    def jpeg_quality(self) -> int | None:
        return None

    @rpc
    def camera_config(self, owner: str) -> CameraConfig:
        """Claim this shared device once and return its actual optical calibration."""
        if not self.config.shared_renderer:
            raise ValueError("camera is configured to render locally")
        if getattr(self, "_renderer_owner", owner) != owner:
            raise ValueError("camera already belongs to another renderer")
        self._renderer_owner = owner
        lens = self.lens()
        return CameraConfig(
            frame_id=lens.frame_id,
            hz=self.config.rate_hz,
            width=lens.width,
            height=lens.height,
            fx=lens.K[0],
            fy=lens.K[4],
            cx=lens.K[2],
            cy=lens.K[5],
            color=True,
            depth=False,
            stamp_tolerance=self.config.stamp_tolerance,
        )

    @property
    def optical_frame_id(self) -> str:
        """Its optical frame (z forward, x right, y down), which its images and camera_info are in."""
        return self.tf_frames["camera_optical"]

    def loops(self) -> list[Coroutine[Any, Any, None]]:
        return [self._capture()]

    def lens(self) -> CameraInfo:
        """Its pinhole lens: square pixels, ``fovy`` tall, centred, no distortion."""
        config = self.config
        focal = config.height / 2 / math.tan(math.radians(config.fovy) / 2)
        cx, cy = config.width / 2, config.height / 2
        return CameraInfo(
            height=config.height,
            width=config.width,
            distortion_model="plumb_bob",
            D=[0.0] * 5,
            K=[focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
            R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            P=[focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame_id=self.optical_frame_id,
        )

    async def _capture(self) -> None:
        config, optical = self.config, self.optical_frame_id
        lens = self.lens()
        # The world it views is composed once the sim runs, which its first tick says.
        async for _ in self._world.ticks(config.rate_hz):
            break
        mount = SensorMount("camera", optical, optical, config.fovy)
        view = await asyncio.to_thread(self.open_view, mount, config.render)
        drawers = [view.twin() for _ in range(config.views)]
        try:
            await self.film(
                drawers,
                optical,
                config.width,
                config.height,
                config.rate_hz,
                config.stamp_tolerance,
                lambda rgb, stamp: self._publish_frame(lens, rgb, stamp),
            )
        finally:
            for drawer in drawers:
                drawer.close()
            view.close()

    def _publish_frame(self, lens: CameraInfo, rgb: NDArray[np.uint8], stamp: float) -> None:
        self.color_image.publish(
            Image(data=rgb, format=ImageFormat.RGB, frame_id=lens.frame_id, ts=stamp)
        )
        self.camera_info.publish(lens.with_ts(stamp))
        self.publish_moving_tf(stamp)
