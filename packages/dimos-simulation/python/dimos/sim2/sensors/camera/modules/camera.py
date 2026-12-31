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

"""Camera device description and public outputs, served by a shared rendering worker."""

from dataclasses import replace
from typing import Any, cast

from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import Out, Transport
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.sensors.camera.config import (
    USD_CAMERA,
    CameraConfig,
    camera_frames,
    camera_usd,
    check_device_frame,
)
from dimos.sim2.sensors.poses import renderer_names, watch_renderer


class CameraModuleConfig(SimHardwareConfig):
    sensor: CameraConfig
    # None: this device mounts its own USD and tf for something else to draw from (a native module, its usd_frame_id this mount's), publishing neither color nor depth itself.
    renderer_name: str | None = "CameraRenderModule"

    @model_validator(mode="before")
    @classmethod
    def describe_camera(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None and "sensor" in data:
            sensor = data["sensor"]
            try:
                if isinstance(sensor, dict):
                    sensor = CameraConfig(**sensor)
                check_device_frame(sensor.frame_id)
            except TypeError as error:
                raise ValueError(f"sensor: {error}") from error
            # Its optical frame and USD Camera prim are tf roles, so their edges are its USD's.
            roles = {**data.get("tf_frames_local", {}), **camera_frames(sensor)}
            model = UsdModel.from_layer(camera_usd(sensor))
            return {**data, "usd": model, "sensor": sensor, "tf_frames_local": roles}
        return data


class CompressedCameraModuleConfig(CameraModuleConfig):
    # CompressedImage.from_image's default quality, so a simulated camera and a hardware driver that encodes with the default send comparable bytes.
    jpeg_quality: int = Field(default=75, ge=1, le=100)


class _SimCameraDevice(SimHardwareModule):
    """What the rendering worker needs of a camera device, whatever it publishes."""

    config: CameraModuleConfig
    camera_info: Out[CameraInfo]

    @rpc
    def jpeg_quality(self) -> int | None:
        """JPEG quality of the color output; None when color leaves as raw pixels."""
        return None

    @rpc
    def camera_config(self, renderer_name: str) -> CameraConfig:
        """Return the configuration, with its optical and USD Camera frames' tf ids, to this device's selected renderer."""
        configured = self.config.renderer_name
        if configured is None or renderer_name not in renderer_names(self.namespace, configured):
            raise ValueError(f"camera belongs to renderer {configured!r}")
        return replace(
            self.config.sensor,
            frame_id=self.tf_frames[self.config.sensor.frame_id],
            usd_frame_id=self.tf_frames[USD_CAMERA],
        )

    _renderer: RPCClient | None = None

    @rpc
    def start(self) -> None:
        super().start()
        for port, enabled in (
            ("color_image", self.config.sensor.color),
            ("depth_image", self.config.sensor.depth),
        ):
            if enabled != (port in self.outputs):
                raise ValueError(
                    f"camera {self.config.instance_name}: a device publishes {port} exactly when its sensor has that image"
                )
        if self.config.renderer_name is not None:
            watch_renderer(self, self.config.renderer_name, "camera", self._bind_renderer)

    def _bind_renderer(self, renderer: RPCClient | None) -> None:
        self._renderer = renderer

    @rpc
    def set_transport(self, stream_name: str, transport: Transport[Any]) -> bool:
        """Its renderer publishes on this device's transports, so a running renderer is told to use the new one."""
        changed = super().set_transport(stream_name, transport)
        if (renderer := self._renderer) is not None:
            # The name this device was deployed under, which the renderer keys its devices by.
            renderer.rebind_camera(self.config.instance_name or type(self).__name__)
        return changed

    @rpc
    def statistics(self) -> dict[str, Any]:
        renderer = self._renderer
        if renderer is None:
            return {"acquisitions": 0, "error": "camera renderer unavailable"}
        return cast(
            "dict[str, Any]",
            renderer.camera_statistics(self.camera_config(renderer.instance_name).frame_id),
        )


class SimCameraModule(_SimCameraDevice):
    """RGB-D camera whose color leaves as raw pixels."""

    color_image: Out[Image]
    depth_image: Out[Image]


class _JpegColorDevice(_SimCameraDevice):
    """A device whose color leaves as JPEG, as from a driver that publishes encoder bytes.

    Recorders keep the bytes as they are and browsers decode them directly, with
    no transcoding in between.
    """

    config: CompressedCameraModuleConfig
    color_image: Out[CompressedImage]

    @rpc
    def jpeg_quality(self) -> int | None:
        return self.config.jpeg_quality


class SimCompressedCameraModule(_JpegColorDevice):
    """RGB-D camera with JPEG color. Depth stays raw: JPEG cannot carry metric depth."""

    depth_image: Out[Image]


class SimColorCameraModule(_JpegColorDevice):
    """Video camera: JPEG color and no depth. Its sensor is a ``CameraConfig(depth=False)``."""


class SimDepthCameraModule(_SimCameraDevice):
    """Depth camera: metric depth and no color. Its sensor is a ``CameraConfig(color=False)``."""

    depth_image: Out[Image]
