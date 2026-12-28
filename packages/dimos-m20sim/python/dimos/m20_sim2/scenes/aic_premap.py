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

from dimos.m20_sim2.scenes.aic_loop import AIC_LOOP, aic_loop_scene_path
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
from dimos.simulation.sensors.airy.lidar import RETURNS as AIRY_RETURNS
from dimos.utils.data import get_generated_data_dir

# The recording's walk (its camera's poses, in the scene's frame), which the scene is mapped from.
AIC_WALK = Path("~/datasets/lite_recorder/aic_loop1/sim_live/traj.npz")
# The camera rode this high over the ground on that walk.
_CAMERA_HEIGHT_M = 1.26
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


# The patrol's stops (in this order), the charger, and its approach and predock spots, on the walk's sidewalk.
PATROL_GOALS = ("patrol_south", "patrol_north", "patrol_corner")
AIC_LOCATIONS = {
    "patrol_south": Location(49.08, -42.44, -3.928, -97.5),
    "patrol_north": Location(56.8, -20.19, -4.1, 60.0),
    "patrol_corner": Location(61.31, -13.56, -4.1, 55.8),
    "dock_approach": Location(50.8, -31.6, -4.012, -103.0),
    "predock": Location(50.13, -34.51, -3.968, -103.0),
    "charger": Location(50.13, -34.51, -3.968, -103.0),
}


def aic_premap_path() -> Path:
    return get_generated_data_dir(AIC_PREMAP)


@dataclass(frozen=True)
class Mapping:
    """How the scene is mapped: from every ``spacing_m`` of the walk at ``height_m`` over it, rays every ``step_deg`` out to ``range_m``, kept one point per ``voxel_m``."""

    spacing_m: float
    height_m: float
    step_deg: float
    elevation_deg: tuple[float, float]
    range_m: float
    voxel_m: float


# The M20's Airys' height, range and beam spacing (about 1 degree), its map's voxel.
AIC_MAPPING = Mapping(
    spacing_m=1.0,
    height_m=0.56,
    step_deg=1.0,
    elevation_deg=(-60.0, 60.0),
    range_m=AIRY_RETURNS.max_range,
    voxel_m=0.1,
)


def walk_viewpoints(trajectory: Path, mapping: Mapping) -> NDArray[np.float64]:
    """The recording's walk inside the sim scene's square, every ``spacing_m``, at the lidar's height over the ground (the camera rode 1.26 m up)."""
    poses = np.load(trajectory)["T_map_cam"][:, :3, 3].copy()
    poses[:, 2] += mapping.height_m - _CAMERA_HEIGHT_M
    low = np.asarray(AIC_LOOP.center) - AIC_LOOP.half_size_m
    high = np.asarray(AIC_LOOP.center) + AIC_LOOP.half_size_m
    inside = poses[((poses[:, :2] >= low) & (poses[:, :2] <= high)).all(1)]
    kept, last = [], None
    for point in inside:
        if last is None or np.linalg.norm(point[:2] - last[:2]) >= mapping.spacing_m:
            kept.append(point)
            last = point
    return np.asarray(kept)


def map_scene(
    scene: Path, viewpoints: NDArray[np.float64], mapping: Mapping
) -> NDArray[np.float32]:
    """The points rays from ``viewpoints`` hit in the scene, one per voxel."""
    caster = RaySceneRaycaster()
    caster.load(UsdModel.from_file(scene))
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
    scene: Path, trajectory: Path, out: Path, mapping: Mapping = AIC_MAPPING
) -> dict[str, int]:
    """Map ``scene`` from the walk in ``trajectory`` into a new premap at ``out``, with AIC_LOCATIONS as its named locations."""
    viewpoints = walk_viewpoints(trajectory, mapping)
    points = map_scene(scene, viewpoints, mapping)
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
    print(
        build_aic_premap(
            aic_loop_scene_path(), args.trajectory.expanduser(), args.out or aic_premap_path()
        )
    )


if __name__ == "__main__":
    main()
