# Copyright 2026-2027 Dimensional Inc.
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

"""A simulated lidar's hardware: its USD and tf on a mount, for its Sim2LidarNative (modules/native.py) to cast sweeps from."""

from dataclasses import replace
from typing import Any

from pydantic import TypeAdapter, model_validator

from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.model import sensor_model


class LidarDeviceConfig(SimHardwareConfig):
    """A lidar's sensor and, when it has none, its USD: one rigid frame, the sensor's."""

    sensor: LidarConfig
    # The top frame of the lidar's own USD when it has none: rename it to match a robot's frame names.
    root_frame: str = "lidar"

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            sensor = TypeAdapter(LidarConfig).validate_python(data.get("sensor"))
            root = data.get("root_frame", cls.model_fields["root_frame"].default)
            model = sensor_model(root, sensor.frame_id)
            return {**data, "usd": model, "sensor": replace(sensor, frame_id=model.root_link)}
        return data


class SimLidarDevice(SimHardwareModule):
    """A lidar's description on its mount (its USD, its tf); the Sim2LidarNative beside it casts its sweeps from the sensor's frame and publishes them."""

    config: LidarDeviceConfig
