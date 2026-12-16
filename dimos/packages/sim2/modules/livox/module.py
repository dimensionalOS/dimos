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

"""A simulated Livox Mid-360: the real Mid360 module's lidar and imu streams, cast and read from the simulated world."""

import asyncio
from collections.abc import Coroutine
from pathlib import Path
from typing import Any, ClassVar

import numpy as np

from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.modules.view_sensor.lidar_sweep import LidarSweep
from dimos.packages.sim2.modules.view_sensor.module import ViewSensor, imu_message
from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount
from dimos.packages.sim2.modules.view_sensor.sensor_world import WorldView, rotation_matrix
from dimos.packages.sim2.protocols.sim import SimSensorConfig
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.lidar import Raycaster, SimLidar
from dimos.simulation.sensors.mid360.lidar import sim_mid360
from dimos.simulation.sensors.mid360.pattern import POINT_RATE
from dimos.spec import perception


class LivoxSimConfig(SimSensorConfig):
    usd: UsdModel = UsdModel.from_file(Path(__file__).parent / "assets" / "mid360.usda")
    rate_hz: float = 10.0
    # Seconds a cloud may reach its stream after the world time it was cast at (its cast included); a later one is dropped with a warning. None is one scan period.
    stamp_tolerance: float | None = None
    imu_rate_hz: float = 200.0
    # stamp_tolerance for its IMU; None is one IMU sample period.
    imu_stamp_tolerance: float | None = None
    geom_groups: tuple[int, ...] = (0, 3)
    # Every keep_every-th point of the pattern is cast, for a consumer that would thin the cloud as much anyway.
    keep_every: int = 1
    # False: no returns off the robot it rides, as a SLAM module's body mask leaves its clouds.
    sees_own_robot: bool = True
    seed: int = 0


class LivoxSim(ViewSensor, perception.Lidar, perception.IMU):
    """A Mid-360 on its mount, sending what the real Mid360 module sends: a cloud each scan and its IMU, each stamped with the world time it read."""

    config: LivoxSimConfig
    casts_rays: ClassVar[bool] = True
    lidar: Out[PointCloud2]
    imu: Out[Imu]
    # The one view the lidar and IMU loops read, opened by whichever ticks first.
    _opening: "asyncio.Future[WorldView] | None" = None

    # Points a second, and the lidar casting them from a raycaster: the Mid-360's, which a lidar like it swaps.
    point_rate: ClassVar[float] = POINT_RATE

    def make_lidar(self, raycaster: Raycaster) -> SimLidar:
        return sim_mid360(raycaster, self.config.seed)

    @property
    def imu_frame_id(self) -> str:
        return self.tf_frames[f"{self.config.usd.root_link}/imu_link"]

    def loops(self) -> list[Coroutine[Any, Any, None]]:
        return [self._scan(), self._read_imu()]

    async def _view(self) -> tuple[WorldView, bool]:
        """The shared view, and whether this tick was spent waiting for it to open."""
        if self._opening is None:
            mount = SensorMount("lidar", self.frame_id, self.frame_id)
            self._opening = asyncio.ensure_future(asyncio.to_thread(self.open_view, mount))
        waited = not self._opening.done()
        # Shielded, so one loop stopping mid-open leaves the other its view.
        return await asyncio.shield(self._opening), waited

    async def _scan(self) -> None:
        site = self.frame_id
        view: WorldView | None = None
        sensor: LidarSweep | None = None
        points_per_scan = int(self.point_rate / self.config.rate_hz)
        async for _ in self._world.ticks(self.config.rate_hz):
            if view is None:
                view, waited = await self._view()
                blind = (
                    () if self.config.sees_own_robot else tuple(filter(None, [view.owner(site)]))
                )
                sensor = LidarSweep(
                    self.make_lidar(
                        view.raycaster(
                            self.config.geom_groups, mounted_at=site, blind_to_robots=blind
                        )
                    )
                )
                if waited:
                    # Opening took this tick, so the next tick is the first read on time.
                    continue
            assert sensor is not None
            view.update(self._world)
            stamp = view.time
            position, orientation = view.pose(site)
            points = await asyncio.to_thread(
                sensor.cast,
                position,
                rotation_matrix(orientation),
                points_per_scan,
                self.config.keep_every,
            )
            period, tolerance = 1 / self.config.rate_hz, self.config.stamp_tolerance
            if not self.on_time("lidar", stamp, period, tolerance):
                continue
            self.lidar.publish(
                PointCloud2.from_numpy(
                    points,
                    self.frame_id,
                    stamp,
                    offset_times=np.zeros(len(points), np.uint32),
                )
            )
            self.publish_moving_tf(stamp)

    async def _read_imu(self) -> None:
        site, view = self.imu_frame_id, None
        async for _ in self._world.ticks(self.config.imu_rate_hz):
            if view is None:
                shared, waited = await self._view()
                # Its own poses, as the lidar casts against the shared view's in a thread while this updates.
                view = shared.twin()
                if waited:
                    # Opening took this tick, so the next tick is the first read on time.
                    continue
            view.update(self._world)
            period, tolerance = 1 / self.config.imu_rate_hz, self.config.imu_stamp_tolerance
            if not self.on_time("imu", view.time, period, tolerance):
                continue
            self.imu.publish(imu_message(view, site))
