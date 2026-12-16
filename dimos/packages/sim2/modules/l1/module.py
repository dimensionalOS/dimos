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


import asyncio
from collections.abc import Coroutine
import math
from typing import Any, ClassVar

import numpy as np
from numpy.typing import NDArray

from dimos.core.stream import Out
from dimos.mapping.voxels.keys import KEY_OFFSET, pack_indices, unpack_keys
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.modules.view_sensor.module import ViewSensor
from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount
from dimos.packages.sim2.modules.view_sensor.sensor_world import WorldView, rotation_matrix
from dimos.packages.sim2.protocols.sim import ODOM_FRAME, SimSensorConfig
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.lidar import Raycaster
from dimos.utils.usd_utils.frames import usd_frame_pose, world_frame_prims
from dimos.utils.usd_utils.pxr import open_stage


class SimL1Config(SimSensorConfig):
    usd: UsdModel = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "sim_l1")
def Xform "sim_l1" {
    def Xform "l1_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
""")
    # Seconds between voxel maps sent; another firmware's rate would change it.
    period: float = 0.13
    # The L1 datasheet's point rate and range; a different lidar would change them.
    points_per_second: float = 21_600.0
    max_range: float = 30.0
    # The map's voxel size and half width (cells each side of the robot), and the band of heights it keeps, relative to the robot; a consumer wanting a finer or larger map would change them.
    cell: float = 0.05
    half_width_cells: int = 64
    z_range: tuple[float, float] = (-0.6, 1.3)
    # The MuJoCo geom groups its rays hit: 0 (the default) and 3 (collision shapes, by MuJoCo's convention).
    geom_groups: tuple[int, ...] = (0, 3)
    # Seeds the random ray directions, so a run can be repeated.
    seed: int = 0


class L1Voxels:
    """The L1's voxel map as it grows, in the odometry frame of the robot it rides: what the real one sends."""

    def __init__(self, config: SimL1Config) -> None:
        self.config = config
        self.rays = int(config.points_per_second * config.period)
        self._rng = np.random.default_rng(config.seed)
        self._cells = np.zeros(0, dtype=np.int64)

    def scan(
        self,
        raycaster: Raycaster,
        origin: NDArray[np.float64],
        orientation: NDArray[np.float64],
        from_world: NDArray[np.float64],
        center: NDArray[np.float64],
    ) -> NDArray[np.float64]:
        """Cast one period's rays from ``origin``, add their hits, and return the map's points around ``center`` (both in world)."""
        config = self.config
        directions = _hemisphere(self._rng, self.rays) @ rotation_matrix(orientation).T
        distance, _ = raycaster.cast(origin, directions, config.max_range)
        hit = distance > 0
        hits = _moved(from_world, origin + directions[hit] * distance[hit, None])
        keys = np.unique(pack_indices(np.floor(hits / config.cell).astype(np.int64) + KEY_OFFSET))
        self._cells = np.union1d(self._cells, keys)
        self._cells = self._crop(self._cells, _moved(from_world, center))
        return np.asarray((unpack_keys(self._cells) + 0.5) * config.cell, dtype=np.float64)

    def _crop(self, keys: NDArray[np.int64], center: NDArray[np.float64]) -> NDArray[np.int64]:
        config = self.config
        index = unpack_keys(keys)
        low = np.floor(center[:2] / config.cell).astype(np.int64) - config.half_width_cells
        inside = np.all(
            (index[:, :2] >= low) & (index[:, :2] < low + 2 * config.half_width_cells), axis=1
        )
        z = (index[:, 2] + 0.5) * config.cell
        inside &= (z >= config.z_range[0]) & (z <= config.z_range[1])
        return keys[inside]


class SimL1(ViewSensor):
    config: SimL1Config
    casts_rays: ClassVar[bool] = True
    lidar: Out[PointCloud2]

    def loops(self) -> list[Coroutine[Any, Any, None]]:
        return [self._map()]

    async def _map(self) -> None:
        config, site = self.config, self.frame_id
        view: WorldView | None = None
        raycaster: Raycaster | None = None
        rider: str | None = None
        odom_frame, from_world = "", np.eye(4)
        voxels = L1Voxels(config)
        async for _ in self._world.ticks(1 / config.period):
            if view is None:
                mount = SensorMount("lidar", site, site)
                view = await asyncio.to_thread(self.open_view, mount)
                rider = view.owner(site)
                # The real L1's voxel map has no returns off the robot it rides (none within 0.3 m of a Go2's base, two recordings).
                raycaster = view.raycaster(
                    config.geom_groups,
                    mounted_at=site,
                    blind_to_robots=() if rider is None else (rider,),
                )
                odom_frame, from_world = await asyncio.to_thread(self._rider_odometry, rider)
                # Opening took this tick, so the next tick is the first read on time.
                continue
            assert raycaster is not None
            view.update(self._world)
            stamp = view.time
            origin, orientation = view.pose(site)
            points = voxels.scan(
                raycaster, origin, orientation, from_world, self._center(rider, origin)
            )
            if not self.on_time("lidar", stamp, config.period, config.stamp_tolerance):
                continue
            self.lidar.publish(PointCloud2.from_numpy(points, odom_frame, stamp))
            self.publish_moving_tf(stamp)

    def _rider_odometry(self, rider: str | None) -> tuple[str, NDArray[np.float64]]:
        """The rider's odometry frame, and world -> odom: odometry starts at the rider's scene mount."""
        announced = self._world.entity(rider) if rider is not None else None
        if rider is None or announced is None or ODOM_FRAME not in announced.cbor:
            raise ValueError(
                f"an L1 maps in the odometry of the robot it rides, and {self.frame_id} rides "
                f"{rider!r}, which the world announces with no {ODOM_FRAME}"
            )
        # A robot's id is its namespace, the tf frame of the mount it started on.
        world = self.world_layer(self._world).read_text()
        mount = usd_frame_pose(world, world_frame_prims(open_stage(world))[rider])
        return str(announced.cbor[ODOM_FRAME]), np.asarray(np.linalg.inv(mount), dtype=np.float64)

    def _center(self, rider: str | None, origin: NDArray[np.float64]) -> NDArray[np.float64]:
        entity = self._world.entity(rider) if rider is not None else None
        return origin if entity is None or entity.pose is None else entity.pose[:3]


def _moved(transform: NDArray[np.float64], points: NDArray[np.float64]) -> NDArray[np.float64]:
    return points @ transform[:3, :3].T + transform[:3, 3]


def _hemisphere(rng: np.random.Generator, count: int) -> NDArray[np.float64]:
    z = rng.uniform(0.0, 1.0, count)
    azimuth = rng.uniform(0.0, 2 * math.pi, count)
    ring = np.sqrt(1 - z**2)
    return np.stack([ring * np.cos(azimuth), ring * np.sin(azimuth), z], axis=1)
