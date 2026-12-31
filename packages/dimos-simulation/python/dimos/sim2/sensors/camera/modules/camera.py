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

"""A simulated camera's hardware: its USD (camera_link, its USD Camera prim, its optical frame) and tf on a mount, for its NativeCamera (modules/native_camera.py) to draw from."""

from typing import Any

from pydantic import model_validator

from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.sensors.camera.config import (
    CameraConfig,
    camera_frames,
    camera_usd,
    check_device_frame,
)


class CameraModuleConfig(SimHardwareConfig):
    sensor: CameraConfig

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


class SimCameraDevice(SimHardwareModule):
    """A camera's description on its mount (its USD, its tf); the NativeCamera beside it draws from its USD Camera prim and publishes the images."""

    config: CameraModuleConfig
