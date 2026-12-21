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

"""A premap of a sim2 world as its robot's lidar twins see it: their sweeps cast against the world's static shapes (no robot, people or cars) from robot poses along a recorded walk, voxelized, written as PremapModule loads it."""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np
from numpy.typing import NDArray
import open3d as o3d  # type: ignore[import-untyped]

from dimos.mapping.relocalization.utils import map_cloud_stream
from dimos.memory.cli.dataset import open_store
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.modules.view_sensor.ray_scene import RayScene
from dimos.simulation.sensors.airy.lidar import sim_airy
from dimos.simulation.sensors.lidar import SimLidar


def _matrix(transform: object) -> NDArray[np.float64]:
    matrix = np.eye(4)
    matrix[:3, :3] = np.array(transform.rotation.to_rotation_matrix())  # type: ignore[attr-defined]
    t = transform.translation  # type: ignore[attr-defined]
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix


def rig_from_recording(
    recording: Path, base: str, lidars: list[str], spawn: str, settle_s: float
) -> tuple[list[NDArray[np.float64]], float]:
    """Each lidar frame's pose in the base frame, and the base's height over the spawn point (on the ground) once it stands, from a sim run's tf."""
    edges: dict[str, tuple[str, object]] = {}
    first: float | None = None
    with open_store(recording, decode_metadata=True) as store:
        name = next(n for n in store.list_streams() if n.split("/")[-1] == "tf")
        for observation in store.stream(name):
            for transform in observation.data.transforms:
                edges[transform.child_frame_id] = (transform.frame_id, transform)
            if base in edges and all(frame in edges for frame in lidars):
                first = observation.ts if first is None else first
                # the body is dropped onto the spawn point: its height once it has settled
                if observation.ts - first > settle_s:
                    break

    def above(frame: str, root: str) -> NDArray[np.float64]:
        matrix = np.eye(4)
        while frame != root:
            parent, transform = edges[frame]
            matrix = _matrix(transform) @ matrix
            frame = parent
        return matrix

    spawn_to_base = above(base, spawn)
    return [above(frame, base) for frame in lidars], float(spawn_to_base[2, 3])


def walk_poses(traj: Path, ground: Path, step_m: float) -> list[NDArray[np.float64]]:
    """Base poses (z on the ground) one every step_m along the recorded walk, each facing as the recording's lidar did."""
    recorded = np.load(traj)
    mid360 = recorded["T_map_cam"] @ np.linalg.inv(recorded["T_mid360_cam"])
    grid = np.load(ground)
    height, origin, cell = grid["height"], grid["origin_xy"], float(grid["cell"])
    poses, last = [], None
    for pose in mid360:
        xy = pose[:2, 3]
        if last is not None and np.linalg.norm(xy - last) < step_m:
            continue
        i, j = np.floor((xy - origin) / cell).astype(int)
        if not (0 <= i < height.shape[0] and 0 <= j < height.shape[1]) or np.isnan(height[i, j]):
            continue
        yaw = np.arctan2(pose[1, 0], pose[0, 0])
        base = np.eye(4)
        base[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
        base[:3, 3] = [xy[0], xy[1], height[i, j]]
        poses.append(base)
        last = xy
    return poses


def premap_points(
    scene: RayScene,
    poses: list[NDArray[np.float64]],
    lidars: list[NDArray[np.float64]],
    base_height: float,
    sweep_s: float,
) -> NDArray[np.float32]:
    """Every lidar's one sweep from every pose, in the world frame."""
    twins: list[SimLidar] = [sim_airy(scene, seed) for seed in range(len(lidars))]
    lift = np.eye(4)
    lift[2, 3] = base_height
    clouds = []
    for k, pose in enumerate(poses):
        for twin, mount in zip(twins, lidars, strict=True):
            sensor = pose @ lift @ mount
            returns = twin.cast(
                sensor[:3, 3], sensor[:3, :3], int(twin.pattern.point_rate * sweep_s)
            )
            clouds.append(returns.astype(np.float64) @ sensor[:3, :3].T + sensor[:3, 3])
        if k % 100 == 0:
            print(f"{k}/{len(poses)} poses", flush=True)
    return np.concatenate(clouds).astype(np.float32)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path, help="the compiled world (.mjb) a run cached")
    parser.add_argument("shapes", type=Path, help="its shapes file (.shapes)")
    parser.add_argument(
        "traj", type=Path, help="the recorded walk's traj.npz (T_map_cam, T_mid360_cam)"
    )
    parser.add_argument("ground", type=Path, help="the ground.npz height grid")
    parser.add_argument(
        "rig", type=Path, help="a sim run's recording, read for the lidar mounts and base height"
    )
    parser.add_argument("out", type=Path, help="the premap .db to write")
    parser.add_argument("--name", required=True, help="the premap's name (map/<name>/cloud)")
    parser.add_argument("--spawn", default="robot_open")
    parser.add_argument("--lidars", nargs="+", default=["front_lidar/airy", "rear_lidar/airy"])
    parser.add_argument(
        "--settle-s", type=float, default=20.0, help="how long the dropped body takes to stand"
    )
    parser.add_argument("--step-m", type=float, default=1.0)
    parser.add_argument("--sweep-s", type=float, default=0.1)
    parser.add_argument("--voxel-m", type=float, default=0.08)
    parser.add_argument("--groups", type=int, nargs="+", default=[0, 3])
    args = parser.parse_args()

    model = mujoco.MjModel.from_binary_path(str(args.world))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # only what never moves: the robot, people and cars are bodies off the world's weld
    moving = [body for body in range(model.nbody) if model.body_weldid[body] != 0]
    scene = RayScene.from_shapes(args.shapes, data, args.groups, blind_to=moving)
    lidars, base_height = rig_from_recording(
        args.rig,
        f"{args.spawn}/base_link",
        [f"{args.spawn}/{frame}" for frame in args.lidars],
        args.spawn,
        args.settle_s,
    )
    poses = walk_poses(args.traj, args.ground, args.step_m)
    print(f"{len(poses)} poses, base {base_height:.2f} m over the ground", flush=True)
    points = premap_points(scene, poses, lidars, base_height, args.sweep_s)
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points.astype(np.float64)))
    voxels = np.asarray(cloud.voxel_down_sample(args.voxel_m).points, dtype=np.float32)
    print(f"{len(points)} returns -> {len(voxels)} voxels", flush=True)
    args.out.unlink(missing_ok=True)
    with SqliteStore(path=str(args.out)) as store:
        store.stream(map_cloud_stream(args.name, slashed=False), PointCloud2).append(
            PointCloud2.from_numpy(voxels, frame_id=f"map/{args.name}", timestamp=0.0), ts=0.0
        )
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
