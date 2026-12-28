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

from dataclasses import dataclass, field, replace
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
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import LidarDeviceConfig, SimLidarDevice
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import ANGULAR_VELOCITY, BODY_WIDTH, LINEAR_ACCELERATION, ORIENTATION
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.airy.lidar import RETURNS
from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class AiryScan:
    """The Airy's beams over a span of a sweep: every beam at every ``keep_every``-th azimuth step, the kept steps shifted by one each sweep, so any keep_every covers every azimuth within keep_every sweeps."""

    keep_every: int
    # A whole turn's beams: what a GPU lidar holds of the pattern (its rows: step * beams + beam).
    beams: int = airy.BEAMS

    def steps(self, start_ns: int, duration_ns: int) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        """The kept azimuth steps (global indices) over a span, and each one's offset from its start (ns)."""
        if self.keep_every < 1 or start_ns < 0 or duration_ns <= 0:
            raise ValueError("positive keep_every and duration and a nonnegative start required")
        step_ns = 1e9 / (airy.AZIMUTH_STEPS * airy.FRAME_RATE)
        first = int(np.ceil(start_ns / step_ns))
        steps = np.arange(first, int((start_ns + duration_ns) / step_ns))
        sweep, step = np.divmod(steps, airy.AZIMUTH_STEPS)
        steps = steps[(step + sweep) % self.keep_every == 0]
        return steps, (steps * step_ns - start_ns).astype(np.int64)

    def turn(self) -> NDArray[np.float64]:
        """Every direction of one turn, step-major: the rows ``steps`` index (step mod a turn's steps)."""
        return _directions(np.arange(airy.AZIMUTH_STEPS * airy.BEAMS))

    def rays(
        self, start_ns: int, duration_ns: int
    ) -> tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.uint8]]:
        steps, step_offsets = self.steps(start_ns, duration_ns)
        k = (steps[:, None] * airy.BEAMS + np.arange(airy.BEAMS)).ravel()
        directions = _directions(k)
        offsets = np.repeat(step_offsets, airy.BEAMS)
        return directions, offsets, (k % airy.BEAMS).astype(np.uint8)


def _directions(k: NDArray[np.int64]) -> NDArray[np.float64]:
    """The unit directions of global point indices ``k`` (AiryPattern.directions, for any indices)."""
    azimuth = (
        2.0 * np.pi * (k // airy.BEAMS) / airy.AZIMUTH_STEPS + airy._AZIMUTH_OFFSET[k % airy.BEAMS]
    )
    elevation = airy._ELEVATION[k % airy.BEAMS]
    return np.column_stack(
        [
            np.cos(elevation) * np.cos(azimuth),
            -np.cos(elevation) * np.sin(azimuth),
            np.sin(elevation),
        ]
    )


@dataclass(frozen=True)
class AiryReturns:
    """The Airy's returns (``dimos.simulation.sensors.airy``'s ReturnModel): blind range, a detection range by target reflectivity, grazing dropout, range noise."""

    # On surfaces of the twin's default reflectivity, as the twin configures it.
    model: ReturnModel = field(
        default_factory=lambda: replace(
            RETURNS,
            default_reflectivity=M20AirySimConfig.model_fields["surface_reflectivity"].default,
        )
    )

    def measure(
        self,
        ranges: NDArray[np.float64],
        cos_incidence: NDArray[np.float64],
        rng: np.random.Generator,
        reflectivity: float | NDArray[np.float64] | None = None,
    ) -> NDArray[np.float64]:
        """Measured ranges (negative: no return) of hits on targets of ``reflectivity`` (the model's default_reflectivity when None)."""
        m = self.model
        cosine = np.clip(np.abs(cos_incidence), 0.0, 1.0)
        reach = m.detection_range(m.default_reflectivity if reflectivity is None else reflectivity)
        keep = np.isfinite(ranges) & (ranges > m.blind_range) & (ranges <= reach)
        incidence = np.degrees(np.arccos(cosine))
        keep &= rng.random(len(ranges)) < np.interp(
            incidence, m.incidence_deg, m.incidence_p_return
        )
        noise = (
            np.hypot(m.noise_floor_m, m.noise_per_m * ranges)
            / np.maximum(cosine, m.min_cos_incidence) ** m.incidence_exponent
        )
        return np.where(keep, ranges + rng.normal(0.0, 1.0, len(ranges)) * noise, -1.0)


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
        self._gravity_world = np.zeros(3)

    @rpc
    def build(self) -> None:
        super().build()
        self._gravity_world = np.asarray(
            self._simulation.simulation_config()["sim_gravity_world"], dtype=float
        )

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
        start = truth.body_ids.index(frame) * BODY_WIDTH
        row = np.asarray(truth.body_values[start : start + BODY_WIDTH])
        rotation = Rotation.from_quat(row[ORIENTATION]).as_matrix()
        gyro = rotation.T @ row[ANGULAR_VELOCITY]
        accel = rotation.T @ (row[LINEAR_ACCELERATION] - self._gravity_world)
        return Imu(
            angular_velocity=Vector3(*gyro),
            linear_acceleration=Vector3(*accel),
            orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
            frame_id=frame,
            # The Airy's IMU has no attitude estimate.
            orientation_covariance=[-1.0] + [0.0] * 8,
            ts=truth.header.time_ns / 1e9,
        )
