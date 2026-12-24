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

"""Join Point-LIO runs over the pieces of a recording split at its data gaps (`<stream prefix>[:from_s:to_s]` each, run with `dimos data add --from --duration --namespace`) into one walk, each moved onto the end of the one before by ICP of their clouds where they meet; writes lio_odometry and lio_lidar for map_environment.py and fit_environment.py."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseWithCovariance import PoseWithCovariance
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def matrix(pose: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(pose[3:7]).as_matrix()
    m[:3, 3] = pose[:3]
    return m


def load_piece(store: SqliteStore, prefix: str, start: float | None, end: float | None, t0: float):
    poses, odoms = [], []
    for obs in store.stream(f"{prefix}odometry").order_by("ts"):
        t = obs.ts - t0
        if (start is not None and t < start) or (end is not None and t > end):
            continue
        p = obs.data.pose
        poses.append(
            (
                obs.ts,
                p.position.x,
                p.position.y,
                p.position.z,
                p.orientation.x,
                p.orientation.y,
                p.orientation.z,
                p.orientation.w,
            )
        )
        odoms.append(obs.data)
    poses = np.array(poses)
    clouds = []
    for obs in store.stream(f"{prefix}lidar").order_by("ts"):
        if poses[0, 0] <= obs.ts <= poses[-1, 0]:
            clouds.append((obs.ts, obs.data))
    return poses, odoms, clouds


def world_points(
    poses: np.ndarray, clouds, moved: np.ndarray, window: tuple[float, float]
) -> np.ndarray:
    """A piece's points (moved by `moved`) from the clouds captured in window (absolute seconds)."""
    out = []
    for ts, cloud in clouds:
        if not window[0] <= ts <= window[1]:
            continue
        i = int(np.clip(np.searchsorted(poses[:, 0], ts), 0, len(poses) - 1))
        m = moved @ matrix(poses[i, 1:])
        xyz = cloud.points_f32()[:, :3].astype(np.float64)
        out.append(xyz @ m[:3, :3].T + m[:3, 3])
    return np.concatenate(out) if out else np.zeros((0, 3))


def icp(
    source: np.ndarray, target: np.ndarray, guess: np.ndarray, voxel: float
) -> tuple[np.ndarray, float, float]:
    import open3d as o3d

    def cloud(xyz: np.ndarray) -> o3d.geometry.PointCloud:
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz)).voxel_down_sample(voxel)
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 3, max_nn=30))
        return pc

    src, tgt = cloud(source), cloud(target)
    result = guess
    # coarse to fine: a 0.8 s gap at walking pace leaves the pieces up to a few metres apart
    for distance in (voxel * 15, voxel * 5, voxel * 2):
        reg = o3d.pipelines.registration.registration_icp(
            src,
            tgt,
            distance,
            result,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60),
        )
        result = reg.transformation
    return result, reg.fitness, reg.inlier_rmse


def yaw_only(m: np.ndarray) -> np.ndarray:
    """Keep a correction's yaw and translation: Point-LIO's gravity alignment already fixes roll and pitch."""
    out = np.eye(4)
    yaw = Rotation.from_matrix(m[:3, :3]).as_euler("zyx")[0]
    out[:3, :3] = Rotation.from_euler("z", yaw).as_matrix()
    out[:3, 3] = m[:3, 3]
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("db", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("pieces", nargs="+")
    parser.add_argument("--seam-seconds", type=float, default=20.0)
    parser.add_argument("--voxel", type=float, default=0.3)
    args = parser.parse_args()

    store = SqliteStore(path=str(args.db))
    store.start()
    first = next(iter(store.stream(args.pieces[0].split(":")[0] + "odometry").order_by("ts")))
    t0 = first.ts
    pieces = []
    for spec in args.pieces:
        prefix, *window = spec.split(":")
        start, end = (float(window[0]), float(window[1])) if window else (None, None)
        pieces.append(load_piece(store, prefix, start, end, t0))
    store.stop()

    moves = [np.eye(4)]
    for k in range(1, len(pieces)):
        (prev_poses, _, prev_clouds), (poses, _, clouds) = pieces[k - 1], pieces[k]
        prev_end, start = matrix(prev_poses[-1, 1:]), matrix(poses[0, 1:])
        # first guess: this piece starts where the last one ended, heading the same way
        guess = yaw_only(moves[-1] @ prev_end @ np.linalg.inv(start))
        target = world_points(
            prev_poses,
            prev_clouds,
            moves[-1],
            (prev_poses[-1, 0] - args.seam_seconds, prev_poses[-1, 0]),
        )
        source = world_points(
            poses, clouds, np.eye(4), (poses[0, 0], poses[0, 0] + args.seam_seconds)
        )
        found, fitness, rmse = icp(source, target, guess, args.voxel)
        shift = np.linalg.norm(found[:3, 3] - guess[:3, 3])
        print(
            f"seam {k}: gap {poses[0, 0] - prev_poses[-1, 0]:.2f} s, ICP fitness {fitness:.2f} rmse {rmse:.3f} m, {shift:.2f} m from the first guess"
        )
        moves.append(found)

    # one walk: every pose and cloud in the first piece's frame
    walk_poses, walk_odoms, walk_clouds = [], [], []
    for (poses, odoms, clouds), move in zip(pieces, moves, strict=True):
        for row, odom in zip(poses, odoms, strict=True):
            m = move @ matrix(row[1:])
            walk_poses.append(
                np.concatenate([[row[0]], m[:3, 3], Rotation.from_matrix(m[:3, :3]).as_quat()])
            )
            walk_odoms.append(odom)
        walk_clouds += clouds
    walk = np.array(walk_poses)
    xy = walk[:, 1:3]
    along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
    print(
        f"walk {along[-1]:.0f} m, end {np.linalg.norm(walk[-1, 1:4] - walk[0, 1:4]):.1f} m from its start"
    )

    np.save(args.out.with_suffix(".poses.npy"), walk)
    out = SqliteStore(path=str(args.out))
    out.start()
    odometry, lidar = out.stream("lio_odometry", Odometry), out.stream("lio_lidar", PointCloud2)
    for row, odom in zip(walk, walk_odoms, strict=True):
        odom.pose = PoseWithCovariance(Pose(*row[1:8]))
        odometry.append(odom, ts=row[0])
    for ts, cloud in walk_clouds:
        lidar.append(cloud, ts=ts)
    out.stop()
    print(f"wrote {len(walk)} poses and {len(walk_clouds)} clouds to {args.out}")


if __name__ == "__main__":
    main()
