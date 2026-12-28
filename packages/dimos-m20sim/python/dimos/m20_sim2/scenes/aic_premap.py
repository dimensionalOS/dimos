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

"""The AIC loop's premap for the sim: the sim premap's cloud cut to the sim scene's square, with the patrol's named locations. Built once with ``python -m dimos.m20_sim2.scenes.aic_premap`` into dimos's generated data folder (never git), from ``aic_loop1_sim_premap.db`` (a map made in this sim scene, in the scene's coordinates). The named locations are points of the recording's own walk along the sidewalk past robot_open, each at the ground's height there."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import shutil

import numpy as np

from dimos.m20_sim2.scenes.aic_loop import AIC_LOOP
from dimos.mapping.relocalization.utils import map_cloud_stream, named_map_frame, stream_key
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.visualization_msgs.InteractiveMarkerUpdate import (
    InteractiveMarkerUpdate,
    named_pose,
)
from dimos.utils.data import get_generated_data_dir

# The sim premap (made in this scene), and its map's name.
AIC_PREMAP_SOURCE = Path("~/datasets/lite_recorder/aic_loop1/aic_loop1_sim_premap.db")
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


def build_aic_premap(source: Path, out: Path) -> dict[str, int]:
    """Copy ``source`` to ``out``, its cloud cut to the sim scene's square, with AIC_LOCATIONS as its named locations."""
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, out)
    cloud_key = stream_key(map_cloud_stream(AIC_MAP_NAME))
    frame = named_map_frame(AIC_MAP_NAME)
    low = np.asarray(AIC_LOOP.center) - AIC_LOOP.half_size_m
    high = np.asarray(AIC_LOOP.center) + AIC_LOOP.half_size_m
    with SqliteStore(path=str(out)) as store:
        clouds = store.stream(cloud_key, PointCloud2)
        last = clouds.last()
        cloud, stamp = last.data, last.ts + 1
        points = cloud.as_numpy()
        points = np.asarray(points[0] if isinstance(points, tuple) else points)[:, :3]
        inside = ((points[:, :2] >= low) & (points[:, :2] <= high)).all(1)
        cropped = PointCloud2.from_numpy(
            points[inside].astype(np.float32), frame_id=cloud.frame_id, timestamp=cloud.ts
        )
        clouds.append(cropped, ts=stamp)
        locations = InteractiveMarkerUpdate(
            [named_pose(name, where.pose(frame)) for name, where in AIC_LOCATIONS.items()],
            server_id="aic_premap",
            seq_num=1,
        )
        store.stream(f"{frame}/named_locations".replace("/", "_"), InteractiveMarkerUpdate).append(
            locations, ts=stamp
        )
    return {"points": len(points), "kept": int(inside.sum()), "locations": len(AIC_LOCATIONS)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=AIC_PREMAP_SOURCE)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    print(build_aic_premap(args.source.expanduser(), args.out or aic_premap_path()))


if __name__ == "__main__":
    main()
