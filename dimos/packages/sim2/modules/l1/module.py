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

"""A simulated Unitree L1: the real one's voxel map in the odometry of the robot it rides, read from the simulated world by the native sim2_l1 (./rust), which poses the world's shapes from its observations and casts its rays itself."""

import math
from threading import Thread
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.core.stream import Out
from dimos.mapping.voxels.keys import KEY_OFFSET, pack_indices, unpack_keys
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.protocols.sim import (
    ODOM_FRAME,
    PATH,
    ROBOT,
    SimSensor,
    SimSensorConfig,
)
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.lidar import Raycaster
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose, world_frame_prims
from dimos.utils.usd_utils.pxr import open_stage

logger = setup_logger()


class SimL1Config(NativeModuleConfig, SimSensorConfig):
    source_dir: str | None = "dimos/packages/sim2/modules/l1/rust"
    executable: str = "result/bin/sim2_l1"
    build_command: str | None = "nix build -L -f ../../../../../../native/rust dimos-sim2-l1"
    stdin_config: bool = True
    usd: UsdModel = Field(
        default_factory=lambda: UsdModel.from_layer("""#usda 1.0
(defaultPrim = "sim_l1")
def Xform "sim_l1" {
    def Xform "l1_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
""")
    )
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
    # Seeds the random ray directions (as numpy's default_rng), so a run can be repeated.
    seed: int = 0

    def to_config_dict(self) -> dict[str, Any]:
        return {
            "lidar_role": self.usd.root_link,
            "period": self.period,
            "stamp_tolerance": self.period
            if self.stamp_tolerance is None
            else self.stamp_tolerance,
            "rays": int(self.points_per_second * self.period),
            "max_range": self.max_range,
            "cell": self.cell,
            "half_width_cells": self.half_width_cells,
            "z_range": list(self.z_range),
            "geom_groups": list(self.geom_groups),
            "seed": self.seed,
        }


class L1Voxels:
    """The L1's voxel map as it grows, in the odometry frame of the robot it rides: what the real one sends; the Go2 WebRTC twin maps with it in Python, as SimL1 does in Rust."""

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
        directions = (
            _hemisphere(self._rng, self.rays)
            @ Rotation.from_quat(orientation, scalar_first=True).as_matrix().T
        )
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


class SimL1(NativeModule, SimSensor):
    config: SimL1Config
    lidar: Out[PointCloud2]

    @native_rpc
    def load_world(
        self, snapshot: dict[str, Any], odom_frame: str, odom_from_world: list[float]
    ) -> None: ...

    @rpc
    def build(self) -> None:
        super().build()
        # The world answers once it is built, after every module started: asked off the caller's thread.
        Thread(target=self._join_world, name=f"{self.frame_id} world", daemon=True).start()

    def _join_world(self) -> None:
        """Hand the process what the world said before it listened, and its rider's odometry frame and where it starts."""
        if not self.wait_for_world():
            return
        try:
            snapshot = self.world.snapshot()
            odom = rider_odometry(self.world.get_world_usd(), snapshot, self.frame_id)
            self.load_world(snapshot, *odom)
        except Exception:
            logger.exception(f"{self.frame_id}: the world never answered, so it maps nothing")


def rider_odometry(
    world_usd: str, snapshot: dict[str, Any], frame_id: str
) -> tuple[str, list[float]]:
    """The odometry frame of the robot ``frame_id`` rides, and world -> odom (row-major 4x4): odometry starts at the scene mount the robot's id names."""
    robots = [said for said in snapshot["entities"].values() if ROBOT in said]
    riders = [said for said in robots if frame_id.startswith(f"{said[PATH]}/")]
    rider = max(riders, key=lambda said: len(said[PATH]), default=None)
    if rider is None or ODOM_FRAME not in rider:
        raise ValueError(
            f"an L1 maps in the odometry of the robot it rides, and {frame_id} rides "
            f"{None if rider is None else rider[PATH]!r}, which the world announces with no {ODOM_FRAME}"
        )
    mount = usd_frame_pose(world_usd, world_frame_prims(open_stage(world_usd))[rider[PATH]])
    return str(rider[ODOM_FRAME]), [float(x) for x in np.linalg.inv(mount).ravel()]


def _moved(transform: NDArray[np.float64], points: NDArray[np.float64]) -> NDArray[np.float64]:
    return points @ transform[:3, :3].T + transform[:3, 3]


def _hemisphere(rng: np.random.Generator, count: int) -> NDArray[np.float64]:
    z = rng.uniform(0.0, 1.0, count)
    azimuth = rng.uniform(0.0, 2 * math.pi, count)
    ring = np.sqrt(1 - z**2)
    return np.stack([ring * np.cos(azimuth), ring * np.sin(azimuth), z], axis=1)
