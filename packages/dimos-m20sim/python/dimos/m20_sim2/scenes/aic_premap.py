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

"""The AIC loop's premap for the sim, built once (``python -m dimos.m20_sim2.scenes.aic_premap``, into dimos's generated data folder, never git): the sim scene mapped by rays cast from the recording's own walk, as a lidar map of it is made, with the patrol's named locations on that walk at the ground's height."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.m20_sim2.scenes.modules.aic_loop import AIC_LOOP_DIR, AIC_WALK
from dimos.m20_sim2.scenes.simplify import SCENE
from dimos.m20_sim2.sensors.ray_scene import RaySceneRaycaster
from dimos.mapping.relocalization.utils import map_cloud_stream, named_map_frame, stream_key
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.visualization_msgs.InteractiveMarkerUpdate import (
    InteractiveMarkerUpdate,
    named_pose,
)
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20 import constants
from dimos.simulation.m20_sim.world import STAND_HEIGHT as M20_STAND_HEIGHT
from dimos.simulation.sensors.airy.lidar import DIM_TARGET_RANGE_M as AIRY_DIM_RANGE_M
from dimos.utils.data import get_generated_data_dir
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

AIC_MAP_NAME = "aic_loop1"
AIC_PREMAP = "m20_sim2/aic_loop1_premap.db"


@dataclass(frozen=True)
class Location:
    """A named location in the premap's (the scene's) frame: on the ground, facing ``yaw_deg``."""

    x: float
    y: float
    z: float
    yaw_deg: float

    def pose(self, frame_id: str) -> PoseStamped:
        half = math.radians(self.yaw_deg) / 2
        return PoseStamped(
            ts=0.0,
            frame_id=frame_id,
            position=[self.x, self.y, self.z],
            orientation=[0.0, 0.0, math.sin(half), math.cos(half)],
        )


# The patrol's stops around the whole block loop, the charger, and its approach and predock spots, on the walk's sidewalk (x, y, z m in the scene's frame, yaw deg).
AIC_LOCATIONS = {
    # around the block in the walk's direction from robot_open, a sixth of the 714 m lap apart, each facing along the walk; z the scene's floor there (raycast)
    # loop_1 is short of the sixth, on the open sidewalk at the foot of the ramp at (48.7, 12.5): live patrols stopped there with an empty global path toward the sixth at (9.38, 15.14)
    "loop_1": Location(52.3, 9.7, -3.264, 149.9),
    "loop_2": Location(-54.08, -84.58, -0.818, -120.8),
    "loop_3": Location(-117.62, -184.72, 4.153, -124.7),
    "loop_4": Location(-46.63, -194.10, 1.540, 54.7),
    "loop_5": Location(-14.78, -119.76, -2.270, -17.1),
    "dock_approach": Location(50.8, -31.6, -4.012, -103.0),
    "predock": Location(50.13, -34.51, -3.968, -103.0),
    "charger": Location(50.13, -34.51, -3.968, -103.0),
}


@dataclass(frozen=True)
class MappingConfig:
    """How the scene is mapped: from every ``spacing_m`` of the walk at ``height_m`` over it, rays every ``step_deg`` out to ``range_m``, kept one point per ``voxel_m``; the defaults are the M20's Airys."""

    spacing_m: float = 1.0
    # The Airys' height over the ground, the M20 standing.
    height_m: float = M20_STAND_HEIGHT + constants.FRONT_LIDAR_XYZ_M[2]
    # About the Airy's beam spacing (deg).
    step_deg: float = 1.0
    elevation_deg: tuple[float, float] = (-60.0, 60.0)
    range_m: float = AIRY_DIM_RANGE_M
    # One point kept per voxel of the nav stack's map, on its grid: 0.1 m points binned into its 0.08 m cells left empty columns and doubled cells on slopes, which the MLS planner read as edges.
    voxel_m: float = constants.VOXEL_SIZE_M


def walk_viewpoints(
    trajectory: Path, mapping: MappingConfig, caster: RaySceneRaycaster
) -> NDArray[np.float64]:
    """The recording's walk (the sim scene is kept along it), every ``spacing_m``, at the lidar's height over the floor under it in the scene."""
    poses = np.load(trajectory)["T_map_cam"][:, :3, 3]
    kept: list[NDArray[np.float64]] = []
    for point in poses:
        if not kept or np.linalg.norm(point[:2] - kept[-1][:2]) >= mapping.spacing_m:
            kept.append(point.copy())
    viewpoints = np.asarray(kept)
    # How far each pose is over the floor: a ray straight down (the scene casts from one origin at a time).
    down = np.array([[0.0, 0.0, -1.0]])
    drop = np.array([caster.cast(at[None], down)[0][0] for at in viewpoints])
    if (drop < 0).any():
        raise ValueError(
            f"{int((drop < 0).sum())} walk poses have no floor under them in the scene"
        )
    viewpoints[:, 2] += mapping.height_m - drop
    return viewpoints


def map_scene(
    caster: RaySceneRaycaster, viewpoints: NDArray[np.float64], mapping: MappingConfig
) -> NDArray[np.float32]:
    """The points rays from ``viewpoints`` hit in the scene ``caster`` holds, one per voxel."""
    azimuth = np.radians(np.arange(0.0, 360.0, mapping.step_deg))
    elevation = np.radians(np.arange(*mapping.elevation_deg, mapping.step_deg))
    az, el = (grid.ravel() for grid in np.meshgrid(azimuth, elevation))
    directions = np.column_stack((np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)))
    voxels: set[tuple[int, int, int]] = set()
    for origin in viewpoints:
        distance, _ = caster.cast(np.broadcast_to(origin, directions.shape).copy(), directions)
        hit = (distance >= 0) & (distance <= mapping.range_m)
        points = origin + directions[hit] * distance[hit, None]
        voxels.update(map(tuple, np.floor(points / mapping.voxel_m).astype(np.int64)))
    return ((np.array(sorted(voxels), dtype=np.float64) + 0.5) * mapping.voxel_m).astype(np.float32)


def build_aic_premap(
    scene: Path, trajectory: Path, out: Path, mapping: MappingConfig | None = None
) -> dict[str, int]:
    """Map ``scene`` from the walk in ``trajectory`` into a new premap at ``out``, with AIC_LOCATIONS as its named locations."""
    mapping = mapping or MappingConfig()
    caster = RaySceneRaycaster()
    caster.load(UsdModel.from_file(scene))
    viewpoints = walk_viewpoints(trajectory, mapping, caster)
    points = map_scene(caster, viewpoints, mapping)
    frame = named_map_frame(AIC_MAP_NAME)
    out.parent.mkdir(parents=True, exist_ok=True)
    for stale in out.parent.glob(f"{out.name}*"):
        stale.unlink()
    with SqliteStore(path=str(out)) as store:
        cloud = PointCloud2.from_numpy(points, frame_id=frame, timestamp=0.0)
        store.stream(stream_key(map_cloud_stream(AIC_MAP_NAME)), PointCloud2).append(cloud, ts=0.0)
        locations = InteractiveMarkerUpdate(
            [named_pose(name, where.pose(frame)) for name, where in AIC_LOCATIONS.items()],
            server_id="aic_premap",
            seq_num=1,
        )
        store.stream(stream_key(f"{frame}/named_locations"), InteractiveMarkerUpdate).append(
            locations, ts=0.0
        )
    return {"viewpoints": len(viewpoints), "points": len(points), "locations": len(AIC_LOCATIONS)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=AIC_WALK)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    out = args.out or get_generated_data_dir(AIC_PREMAP)
    scene = get_generated_data_dir(AIC_LOOP_DIR) / SCENE
    logger.info(
        "AIC premap built",
        out=str(out),
        **build_aic_premap(scene, args.trajectory.expanduser(), out),
    )


if __name__ == "__main__":
    main()
