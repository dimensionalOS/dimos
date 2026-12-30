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

"""The RoboSense Airy's sim twin: sim2's lidar on an M20 lidar mount, with the Airy's beam table and returns. The real ``Airy`` publishes each sweep on ``lidar`` (points in the lidar's frame, each with its offset time and ring) and its built-in IMU on ``imu`` in the same frame (``imu_in_lidar_frame``); the twin does both, its IMU at the Airy's 200 Hz. The pattern is ``dimos.simulation.sensors.airy``'s (96 beams, 900 azimuth steps a 10 Hz sweep, two M20 units' fitted beam table), keeping every ``keep_every``-th azimuth step: the navigation stack thins the real sweeps by about as much before it traces them."""

from __future__ import annotations

from dataclasses import replace
from functools import partial
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator
from reactivex.disposable import Disposable
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.m20_sim2.constants import AIRY_IMU_HZ
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import sensor_gravity
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import LidarDeviceConfig, SimLidarDevice
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    ORIENTATION,
    body_names,
    body_rows,
    measured_ns,
)
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.airy.lidar import RETURNS


class M20AirySimConfig(LidarDeviceConfig):
    """Its sensor is the Airy, from these fields when none is given."""

    # The M20LidarRenderModule that casts its sweeps (with the other Airy's, on one scene).
    renderer_name: str = "M20LidarRenderModule"
    # Every keep_every-th azimuth step is cast, decimated at the source (2 keeps CudaLaptop's sim at real time: each Airy's Embree cast takes ~25 ms of its 100 ms sweep); the kept steps move each sweep, so every azimuth is cast within keep_every sweeps.
    keep_every: int = Field(default=2, ge=1)
    # Links that cast no return (the robot's own body, which dimSLAM cuts from a real sweep).
    excluded_links: tuple[str, ...] = ()
    # The rate the body's pose is taken at within a sweep (s^-1).
    motion_hz: float = Field(default=200.0, gt=0)
    # The sensor's frame under the twin's hardware root.
    lidar_frame: str = "lidar_link"
    # Its built-in IMU's rate; lower it to spare a slow machine the extra world samples.
    imu_hz: float = Field(default=AIRY_IMU_HZ, gt=0)
    # The reflectivity of surfaces the scene gives none, which sets the detection range (30 m at 0.1, 60 m from 0.4); concrete, asphalt and painted walls are 0.1 to 0.4 at 905 nm, so raise it for a brighter scene.
    surface_reflectivity: float = Field(default=0.2, gt=0, le=1)

    @model_validator(mode="before")
    @classmethod
    def describe_airy(cls, data: Any) -> Any:
        if isinstance(data, dict) and "sensor" not in data:
            fields = cls.model_fields
            sensor = LidarConfig(
                data.get("lidar_frame", fields["lidar_frame"].default),
                pattern=partial(AiryScan, data.get("keep_every", fields["keep_every"].default)),
                scan_hz=airy.FRAME_RATE,
                motion_hz=data.get("motion_hz", fields["motion_hz"].default),
                min_range=RETURNS.blind_range,
                max_range=RETURNS.max_range,
                response=partial(
                    AiryReturns,
                    replace(
                        RETURNS,
                        default_reflectivity=data.get(
                            "surface_reflectivity", fields["surface_reflectivity"].default
                        ),
                    ),
                ),
                # its points only: a truth cloud is no stream the real Airy has
                publish_truth=False,
                excluded_bodies=tuple(data.get("excluded_links", ())),
            )
            return {**data, "sensor": sensor}
        return data


class M20AirySim(SimLidarDevice):
    """An Airy twin: ``lidar`` (its sweeps, which the M20LidarRenderModule casts) and ``imu`` (its IMU, in the lidar's frame), as ``Airy`` publishes them."""

    _simulation: SimModule
    config: M20AirySimConfig
    imu: Out[Imu]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._imu_sampling = Acquisition(self.config.imu_hz)
        self._gravity_world: NDArray[np.float64] | None = None

    def gravity_world(self) -> NDArray[np.float64]:
        """The gravity the Airy's IMU believes in (its prim's, default the scene's), read once the simulated world is up."""
        if self._gravity_world is None:
            gravity = sensor_gravity(
                self.config.usd,
                self.config.sensor.frame_id,
                lambda: UsdModel.from_layer(self._simulation.get_world_usd()),
            )
            self._gravity_world = np.asarray(gravity, dtype=float)
        return self._gravity_world

    @rpc
    def start(self) -> None:
        super().start()
        # Every observation: the async handler's LATEST mailbox drops the ones that come while it is busy, and the real Airy's IMU never skips a sample.
        self.register_disposable(Disposable(self.observations.subscribe(self._sample_imu)))

    def _sample_imu(self, truth: WorldState) -> None:
        if self._imu_sampling.due(truth.header):
            self.imu.publish(self._imu_sample(truth))

    def _imu_sample(self, truth: WorldState) -> Imu:
        frame = self.tf_frames[self.config.sensor.frame_id]
        row = body_rows(truth)[body_names(truth).index(frame)]
        rotation = Rotation.from_quat(row[ORIENTATION]).as_matrix()
        gyro = rotation.T @ row[ANGULAR_VELOCITY]
        accel = rotation.T @ (row[LINEAR_ACCELERATION] - self.gravity_world())
        return Imu(
            angular_velocity=Vector3(*gyro),
            linear_acceleration=Vector3(*accel),
            orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
            frame_id=frame,
            # The Airy's IMU has no attitude estimate.
            orientation_covariance=[-1.0] + [0.0] * 8,
            ts=measured_ns(truth) / NS_PER_SECOND,
        )
