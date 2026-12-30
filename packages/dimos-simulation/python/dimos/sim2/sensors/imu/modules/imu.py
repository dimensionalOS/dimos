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

"""Mounted IMU measurement from physical motion, independent of the physics engine."""

from dataclasses import replace
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import ConfigDict, TypeAdapter, model_validator
from pydantic.dataclasses import dataclass
from scipy.spatial.transform import Rotation

from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import sensor_gravity
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.measurement import public_measurement, same_acquisition
from dimos.sim2.sensors.model import sensor_model
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    ORIENTATION,
    body_names,
    body_rows,
)


@dataclass(frozen=True, config=ConfigDict(extra="forbid"))
class ImuConfig:
    frame_id: str
    hz: float = 200
    orientation: Literal["none", "ideal"] = "none"
    gyro_bias: tuple[float, float, float] = (0, 0, 0)
    accel_bias: tuple[float, float, float] = (0, 0, 0)
    gyro_std: float = 0
    accel_std: float = 0
    seed: int = 0


class ImuModuleConfig(SimHardwareConfig):
    sensor: ImuConfig
    publish_sim_time: bool = False

    @model_validator(mode="before")
    @classmethod
    def describe_imu(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            sensor = TypeAdapter(ImuConfig).validate_python(data.get("sensor"))
            model = sensor_model("imu", sensor.frame_id)
            return {**data, "usd": model, "sensor": replace(sensor, frame_id=model.root_link)}
        return data


class SimImuModule(SimHardwareModule):
    _simulation: SimModule
    config: ImuModuleConfig
    observations: In[WorldState]
    imu: Out[Imu]
    sim_imu: Out[Imu]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sampling = Acquisition(self.config.sensor.hz)
        self._publication_rate = PublicationRate(self, "imu", self.config.sensor.hz)
        self._last: Imu | None = None
        self._last_header: SampleHeader | None = None
        self._gravity_world: NDArray[np.float64] | None = None
        c = self.config.sensor
        if (
            min(c.gyro_std, c.accel_std, c.seed) < 0
            or not np.isfinite((*c.gyro_bias, *c.accel_bias, c.gyro_std, c.accel_std)).all()
        ):
            raise ValueError("invalid IMU noise/calibration")

    def gravity_world(self) -> NDArray[np.float64]:
        """The gravity this IMU believes in (its prim's, default the scene's), read once the simulated world is up."""
        if self._gravity_world is None:
            gravity = sensor_gravity(
                self.config.usd,
                self.config.sensor.frame_id,
                lambda: UsdModel.from_layer(self._simulation.get_world_usd()),
            )
            self._gravity_world = np.asarray(gravity, dtype=float)
        return self._gravity_world

    def measure(self, truth: WorldState) -> Imu | None:
        c = replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])
        if c.frame_id not in body_names(truth):
            raise ValueError(f"WorldState lacks configured IMU body: {c.frame_id}")
        if self._last is not None and same_acquisition(truth.header, self._last_header):
            return self._last
        if not self._sampling.due(truth.header):
            return None
        row = body_rows(truth)[body_names(truth).index(c.frame_id)]
        q = row[ORIENTATION]
        rotation = Rotation.from_quat(q).as_matrix()
        gyro = rotation.T @ row[ANGULAR_VELOCITY]
        accel = rotation.T @ (row[LINEAR_ACCELERATION] - self.gravity_world())
        rng = np.random.default_rng([c.seed, truth.header.time_ns])
        gyro += np.asarray(c.gyro_bias) + rng.normal(0, c.gyro_std, 3)
        accel += np.asarray(c.accel_bias) + rng.normal(0, c.accel_std, 3)
        sample = Imu(
            angular_velocity=Vector3(*gyro),
            linear_acceleration=Vector3(*accel),
            orientation=Quaternion(*q),
            frame_id=c.frame_id,
            orientation_covariance=([-1.0] + [0.0] * 8) if c.orientation == "none" else [0.0] * 9,
            angular_velocity_covariance=(np.eye(3) * c.gyro_std**2).ravel().tolist(),
            linear_acceleration_covariance=(np.eye(3) * c.accel_std**2).ravel().tolist(),
            ts=truth.header.time_ns / 1e9,
        )
        self._last = sample
        self._last_header = truth.header
        return self._last

    async def handle_observations(self, truth: WorldState) -> None:
        await super().handle_observations(truth)
        self._publication_rate.begin()
        sample = self.measure(truth)
        if sample is not None:
            if self.config.publish_sim_time:
                self.sim_imu.publish(sample)
            self.imu.publish(public_measurement(truth, sample))
            self._publication_rate.published()
