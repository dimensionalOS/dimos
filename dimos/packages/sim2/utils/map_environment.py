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

"""Turn a Point-LIO run in a memory2 .db (lio_odometry, lio_lidar) into a sim2 environment USD: the map as boxes, spawn points on the walked path; see main() for how dimpi5_walk was made."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from dimos.memory.store.sqlite import SqliteStore


def load(db: Path, odometry: str, lidar: str):
    store = SqliteStore(path=str(db))
    store.start()
    try:
        poses = []
        for observation in store.stream(odometry).order_by("ts"):
            pose = observation.data.pose
            poses.append(
                (
                    observation.ts,
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                )
            )
        poses = np.array(poses)
        frames = set()
        points = []
        for observation in store.stream(lidar).order_by("ts"):
            cloud = observation.data
            frames.add(cloud.frame_id)
            points.append((observation.ts, cloud.points_f32()[:, :3].astype(np.float64)))
    finally:
        store.stop()
    return poses, points, frames


def quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def to_world(poses: np.ndarray, points, body_frame: bool) -> np.ndarray:
    if not body_frame:
        return np.concatenate([xyz for _, xyz in points])
    stamps = poses[:, 0]
    out = []
    for ts, xyz in points:
        i = int(np.clip(np.searchsorted(stamps, ts), 0, len(stamps) - 1))
        _, px, py, pz, qx, qy, qz, qw = poses[i]
        out.append(xyz @ quat_matrix(qx, qy, qz, qw).T + np.array([px, py, pz]))
    return np.concatenate(out)


def occupancy(world: np.ndarray, voxel: np.ndarray, min_hits: int):
    keys = np.floor(world / voxel).astype(np.int64)
    origin = keys.min(axis=0)
    keys -= origin
    unique, counts = np.unique(keys, axis=0, return_counts=True)
    unique = unique[counts >= min_hits]
    shape = unique.max(axis=0) + 1
    grid = np.zeros(shape, dtype=bool)
    grid[unique[:, 0], unique[:, 1], unique[:, 2]] = True
    return grid, origin


def greedy_boxes(grid: np.ndarray) -> list[tuple[int, int, int, int, int, int]]:
    """Occupied voxels merged into boxes: along z first, then x, then y (i0, j0, k0, i1, j1, k1 exclusive)."""
    grid = grid.copy()
    boxes = []
    nx, ny, nz = grid.shape
    for i in range(nx):
        for j in range(ny):
            k = 0
            column = grid[i, j]
            while k < nz:
                if not column[k]:
                    k += 1
                    continue
                k1 = k
                while k1 < nz and column[k1]:
                    k1 += 1
                # grow along x while the same z-run is fully occupied
                i1 = i + 1
                while i1 < nx and grid[i1, j, k:k1].all():
                    i1 += 1
                j1 = j + 1
                while j1 < ny and grid[i:i1, j1, k:k1].all():
                    j1 += 1
                grid[i:i1, j:j1, k:k1] = False
                boxes.append((i, j, k, i1, j1, k1))
                k = k1
    return boxes


def ground_under(
    grid: np.ndarray, origin: np.ndarray, voxel: np.ndarray, x: float, y: float, below: float
) -> float:
    """The top of the highest occupied voxel at (x, y) under height ``below`` (the floor a person stands on)."""
    i, j = math.floor(x / voxel[0]) - origin[0], math.floor(y / voxel[1]) - origin[1]
    top = math.floor(below / voxel[2]) - origin[2]
    for k in range(min(top, grid.shape[2] - 1), -1, -1):
        if 0 <= i < grid.shape[0] and 0 <= j < grid.shape[1] and grid[i, j, k]:
            return float((k + 1 + origin[2]) * voxel[2])
    return float(origin[2] * voxel[2])


def height_color(z: float, low: float, high: float) -> tuple[float, float, float]:
    t = min(max((z - low) / max(high - low, 1e-6), 0.0), 1.0)
    # floor grey-blue to wall sand
    return (0.45 + 0.35 * t, 0.5 + 0.25 * t, 0.6 - 0.15 * t)


CUBE = """        def Cube "b{n}" (
            apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]
        )
        {{
            double size = 1
{contact}            color3f[] primvars:displayColor = [({r:.3f}, {g:.3f}, {b:.3f})]
            double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z:.3f})
            float3 xformOp:scale = ({sx:.3f}, {sy:.3f}, {sz:.3f})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        }}
"""

SPAWN = """        def Xform "{name}" (
            prepend apiSchemas = ["DimosSpawnAPI"]
        )
        {{
            double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z:.3f})
            uniform token[] xformOpOrder = ["xformOp:translate"]

            def Cube "volume"
            {{
                uniform token purpose = "guide"
                double size = 1
                double3 xformOp:translate = (0, 0, {vz:.3f})
                float3 xformOp:scale = ({vx:.3f}, {vx:.3f}, {vh:.3f})
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
            }}
        }}
"""


def main() -> None:
    # dimpi5_walk: lidar_imu_subset.py on the .mcap, made a memory2 .db and replayed through PointLio (lidar_raw, imu_raw -> lio_odometry, lio_lidar), then this with --from-m 0 --to-m 60.
    parser = argparse.ArgumentParser()
    parser.add_argument("db", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--odometry", default="lio_odometry")
    parser.add_argument("--lidar", default="lio_lidar")
    parser.add_argument("--voxel", type=float, default=0.2)
    # Finer in height, so a slope is steps a legged robot's planner climbs (Go2: 0.16 m), not walls.
    parser.add_argument("--voxel-height", type=float, default=0.05)
    # Height above the walked ground still counted as ground (curbs, uneven paving): seen by sensors, touched by nothing.
    parser.add_argument("--ground-band", type=float, default=0.25)
    parser.add_argument("--min-hits", type=int, default=5)
    parser.add_argument("--pedestrians", type=int, default=4)
    parser.add_argument("--route-length", type=float, default=10.0)
    parser.add_argument("--sensor-height", type=float, default=1.0)
    parser.add_argument("--name", default="dimpi5_walk")
    parser.add_argument("--from-m", type=float, default=0.0)
    parser.add_argument("--to-m", type=float, default=60.0)
    parser.add_argument("--margin", type=float, default=15.0)
    parser.add_argument("--corridor", type=float, default=0.7)
    args = parser.parse_args()

    poses, points, frames = load(args.db, args.odometry, args.lidar)
    print(f"{len(poses)} poses, {len(points)} clouds, cloud frames {frames}")
    body_frame = not all(frame.endswith("odom") or frame == "world" for frame in frames)
    world = to_world(poses, points, body_frame)
    # a stretch of the walk (from/to metres along it), and the map within margin of it
    steps = np.linalg.norm(np.diff(poses[:, 1:3], axis=0), axis=1)
    along = np.concatenate([[0.0], np.cumsum(steps)])
    keep = (along >= args.from_m) & (along <= args.to_m)
    poses = poses[keep]
    stretch = poses[:: max(1, len(poses) // 400), 1:3]
    near = np.zeros(len(world), dtype=bool)
    for chunk in range(0, len(world), 2_000_000):
        part = world[chunk : chunk + 2_000_000, :2]
        d = np.min(np.linalg.norm(part[:, None, :] - stretch[None, :, :], axis=2), axis=1)
        near[chunk : chunk + 2_000_000] = d <= args.margin
    world = world[near]
    # the walker carrying the sensor: whatever is above the ground within reach of the path
    clear = np.zeros(len(world), dtype=bool)
    dense = poses[:: max(1, len(poses) // 2000), 1:4]
    for chunk in range(0, len(world), 500_000):
        part = world[chunk : chunk + 500_000]
        d = np.linalg.norm(part[:, None, :2] - dense[None, :, :2], axis=2)
        nearest = np.argmin(d, axis=1)
        above_ground = part[:, 2] > dense[nearest, 2] - args.sensor_height + args.voxel
        clear[chunk : chunk + 500_000] = (
            d[np.arange(len(part)), nearest] < args.corridor
        ) & above_ground
    print(f"cleared {int(clear.sum()):,} points of the walker along the path")
    world = world[~clear]
    # the stretch's start is the environment's origin
    shift = poses[0, 1:4].copy()
    world -= shift
    poses[:, 1:4] -= shift
    # Level: the plane through the walked path made horizontal, so a robot at a fixed height (a kinematic one) stays on the street.
    (slope_x, slope_y, _), *_ = np.linalg.lstsq(
        np.c_[poses[:, 1:3], np.ones(len(poses))], poses[:, 3], rcond=None
    )
    world[:, 2] -= slope_x * world[:, 0] + slope_y * world[:, 1]
    poses[:, 3] -= slope_x * poses[:, 1] + slope_y * poses[:, 2]
    print(
        f"levelled a slope of {math.degrees(math.atan(math.hypot(slope_x, slope_y))):.1f} degrees"
    )
    path_xy = poses[:, 1:3]
    print(f"{len(world):,} points")
    size = np.array([args.voxel, args.voxel, args.voxel_height])
    grid, origin = occupancy(world, size, args.min_hits)
    boxes = greedy_boxes(grid)
    print(f"{int(grid.sum()):,} voxels -> {len(boxes):,} boxes")

    v = size
    low, high = origin[2] * v[2], (origin[2] + grid.shape[2]) * v[2]
    # The ground under the walk (the sensor rode sensor_height above it); a box topping out no more than ground_band above the nearest of it is ground, which a sensor sees and nothing touches (a kinematic body slides at a fixed height over it).
    walked = poses[:: max(1, len(poses) // 2000), 1:4] - [0.0, 0.0, args.sensor_height]
    cubes = []
    for n, (i0, j0, k0, i1, j1, k1) in enumerate(boxes):
        x0, y0, z0 = (np.array([i0, j0, k0]) + origin) * v
        x1, y1, z1 = (np.array([i1, j1, k1]) + origin) * v
        r, g, b = height_color((z0 + z1) / 2, low, high)
        nearest = walked[np.argmin(np.hypot(*(walked[:, :2] - [(x0 + x1) / 2, (y0 + y1) / 2]).T))]
        ground = z1 <= nearest[2] + args.ground_band
        cubes.append(
            CUBE.format(
                contact="            int mjc:conaffinity = 0\n            int mjc:contype = 0\n"
                if ground
                else "",
                n=n,
                r=r,
                g=g,
                b=b,
                x=(x0 + x1) / 2,
                y=(y0 + y1) / 2,
                z=(z0 + z1) / 2,
                sx=x1 - x0,
                sy=y1 - y0,
                sz=z1 - z0,
            )
        )

    # path stretches for pedestrians: evenly spaced along the walk, each route-length long
    steps = np.linalg.norm(np.diff(path_xy, axis=0), axis=1)
    along = np.concatenate([[0.0], np.cumsum(steps)])
    total = along[-1]
    print(f"path {total:.1f} m")
    spawns = []
    routes = {}

    def spawn_at(name: str, index: int, size: float, height: float) -> tuple[float, float, float]:
        x, y, z = poses[index, 1:4]
        ground = ground_under(grid, origin, v, x, y, z - args.sensor_height + 2 * args.voxel)
        spawns.append(
            SPAWN.format(name=name, x=x, y=y, z=ground + 0.02, vz=height / 2, vx=size, vh=height)
        )
        return x, y, ground

    spawn_at("robot", int(np.searchsorted(along, min(2.0, total))), 1.0, 1.0)
    for p in range(args.pedestrians):
        start = total * (p + 1) / (args.pedestrians + 1) - args.route_length / 2
        start = max(start, 0.0)
        a = int(np.searchsorted(along, start))
        b = int(np.searchsorted(along, min(start + args.route_length, total)))
        sx, sy, _ = spawn_at(f"walker_{p}", a, 0.8, 1.9)
        # waypoints every ~1.5 m along the stretch, in the spawn point's frame
        picks = np.searchsorted(along, np.arange(along[a], along[b], 1.5))
        routes[f"walker_{p}"] = [
            (round(float(poses[k, 1] - sx), 2), round(float(poses[k, 2] - sy), 2)) for k in picks
        ]

    name = args.name
    usda = f"""#usda 1.0
(
    defaultPrim = "{name}"
    doc = "A sim2 environment from a Point-LIO map of {args.db.name}: {len(boxes)} boxes, voxels {args.voxel} m across and {args.voxel_height} m high"
    kilogramsPerUnit = 1
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "{name}" (
    kind = "component"
)
{{
    def Scope "Geometry"
    {{
{"".join(cubes)}    }}

    def Scope "spawns"
    {{
{"".join(spawns)}    }}
}}

def PhysicsScene "PhysicsScene"
{{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}}
"""
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "scene.usda").write_text(usda)
    (args.out / "routes.json").write_text(json.dumps(routes, indent=1))
    (args.out / "path.json").write_text(json.dumps(poses[:, :4].round(3).tolist()))
    print(
        f"wrote {args.out / 'scene.usda'} ({(args.out / 'scene.usda').stat().st_size / 1e6:.1f} MB)"
    )


if __name__ == "__main__":
    main()
