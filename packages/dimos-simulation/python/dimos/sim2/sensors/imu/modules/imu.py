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

"""Mounted IMU measurement from physical motion, independent of the physics engine."""

from dataclasses import replace
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import ConfigDict, Field, TypeAdapter, model_validator
from pydantic.dataclasses import dataclass
from scipy.spatial.transform import Rotation

from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import NS_PER_SECOND, ORIENTATION_NOT_PROVIDED
from dimos.sim2.description import sensor_gravity
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.measurement import public_measurement
from dimos.sim2.sensors.model import sensor_model
from dimos.sim2.sensors.sampling import Acquisition, simulator_step
from dimos.sim2.state import (
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    ORIENTATION,
    body_names,
    body_rows,
    measured_ns,
    unix_time,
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
    # The top frame of the IMU's own USD when it has none: rename it to match a robot's frame names.
    root_frame: str = "imu"
    # The simulator's physics step (ns), which a sample's sequence counts: readings are scheduled on it. None reads it from the simulator; set it only where no simulator is deployed (replaying recorded samples).
    sim_step_ns: int | None = Field(default=None, gt=0)

    @model_validator(mode="before")
    @classmethod
    def describe_imu(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            sensor = TypeAdapter(ImuConfig).validate_python(data.get("sensor"))
            root = data.get("root_frame", cls.model_fields["root_frame"].default)
            model = sensor_model(root, sensor.frame_id)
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
        sensor = self.config.sensor
        # Readings are due on simulation time: wall stamps of consecutive steps jitter, so pairs fall in one period and drop a reading.
        self._sampling = Acquisition(sensor.hz)
        # The simulator's step: configured, or read from the simulator at the first reading.
        self._step_ns: int | None = None
        self._publication_rate = PublicationRate(self, self.imu.name, sensor.hz)
        # The last reading, and its acquisition (source and time): a repeat of it is that reading again.
        self._last: Imu | None = None
        self._last_acquisition: tuple[int, int] | None = None
        # The gravity this IMU believes in, for the scene revision it was read from.
        self._gravity: tuple[int, NDArray[np.float64]] | None = None
        if (
            min(sensor.gyro_std, sensor.accel_std, sensor.seed) < 0
            or not np.isfinite(
                (*sensor.gyro_bias, *sensor.accel_bias, sensor.gyro_std, sensor.accel_std)
            ).all()
        ):
            raise ValueError("invalid IMU noise/calibration")

    def gravity_world(self, truth: WorldState) -> NDArray[np.float64]:
        """The gravity this IMU believes in (its prim's, default the scene's), read again whenever the simulated scene changes."""
        if self._gravity is None or self._gravity[0] != truth.model_revision:
            frame = self.config.sensor.frame_id
            gravity = sensor_gravity(
                self.config.usd,
                self.config.tf_frames_local.get(frame, frame),
                lambda: UsdModel.from_layer(self._simulation.get_world_usd()),
            )
            self._gravity = (truth.model_revision, np.asarray(gravity, dtype=float))
        return self._gravity[1]

    def measure(self, truth: WorldState) -> Imu | None:
        sensor = self.config.sensor
        frame = self.tf_frames[sensor.frame_id]
        names = body_names(truth)
        if frame not in names:
            raise ValueError(f"WorldState lacks configured IMU body: {frame}")
        acquisition = (truth.sequence, measured_ns(truth))
        if self._last is not None and acquisition == self._last_acquisition:
            return self._last
        if self._step_ns is None:
            self._step_ns = simulator_step(self.config.sim_step_ns, [self._simulation])
        sim_clock = WorldState(timestamp=unix_time(truth.sequence * self._step_ns))
        if not self._sampling.due(sim_clock):
            return None
        row = body_rows(truth)[names.index(frame)]
        orientation = row[ORIENTATION]
        rotation = Rotation.from_quat(orientation).as_matrix()
        gyro = rotation.T @ row[ANGULAR_VELOCITY]
        accel = rotation.T @ (row[LINEAR_ACCELERATION] - self.gravity_world(truth))
        rng = np.random.default_rng([sensor.seed, measured_ns(truth)])
        gyro += np.asarray(sensor.gyro_bias) + rng.normal(0, sensor.gyro_std, gyro.shape)
        accel += np.asarray(sensor.accel_bias) + rng.normal(0, sensor.accel_std, accel.shape)
        orientation_covariance = np.zeros((len(gyro), len(gyro)))
        if sensor.orientation == "none":
            orientation_covariance[0, 0] = ORIENTATION_NOT_PROVIDED
        sample = Imu(
            angular_velocity=Vector3(*gyro),
            linear_acceleration=Vector3(*accel),
            orientation=Quaternion(*orientation),
            frame_id=frame,
            orientation_covariance=orientation_covariance.ravel().tolist(),
            angular_velocity_covariance=(np.eye(len(gyro)) * sensor.gyro_std**2).ravel().tolist(),
            linear_acceleration_covariance=(np.eye(len(accel)) * sensor.accel_std**2)
            .ravel()
            .tolist(),
            ts=measured_ns(truth) / NS_PER_SECOND,
        )
        self._last = sample
        self._last_acquisition = acquisition
        return self._last

    async def handle_observations(self, truth: WorldState) -> None:
        await super().handle_observations(truth)
        self._publication_rate.received()
        sample = self.measure(truth)
        if sample is not None:
            if self.config.publish_sim_time:
                self.sim_imu.publish(sample)
            self.imu.publish(public_measurement(truth, sample))
            self._publication_rate.published()
