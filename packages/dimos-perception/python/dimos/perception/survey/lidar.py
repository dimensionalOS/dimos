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

"""Metric returns from a cloud or a closed recording. No scene geometry is generated here."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field
from scipy.spatial.transform import Rotation, Slerp

from dimos.core.packages import name_missing_package
from dimos.memory.cli.dataset import open_store
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.survey.landmarks import CameraView, Vec3

if TYPE_CHECKING:
    import cv2
    import open3d as o3d
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")
    o3d = lazy_loader.load("open3d")


Returns = NDArray[np.float32]


class Rig(BaseModel):
    """Pose child <- LiDAR extrinsics. Add clock_offset_s to point capture time."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    scans: str
    poses: str
    translation_m: Vec3
    rotation_xyzw: tuple[float, float, float, float]
    clock_offset_s: float = 0
    min_range_m: float = Field(default=0, ge=0)
    scan_stride: int = Field(default=1, ge=1)


def _deskew(path: Path, rig: Rig) -> tuple[Returns, dict[str, Any]]:
    """Interpolate the recorded sensor pose at each return, within its time support."""
    with name_missing_package("deskew a recorded LiDAR stream"):
        from dimos.mapping.relocalization.utils import find_stream

    with open_store(path.resolve(strict=True), decode_metadata=True) as store:
        streams = store.list_streams()
        poses = find_stream(streams, rig.poses)
        scans = find_stream(streams, rig.scans)
        if poses is None or scans is None:
            raise ValueError(f"Expected {rig.poses} and {rig.scans}, found {streams}")
        trajectory: list[Odometry] = [row.data for row in store.streams[poses]]
        frames = {(p.frame_id, p.child_frame_id) for p in trajectory}
        if len(frames) != 1 or len(trajectory) < 2:
            raise ValueError("Need one odometry frame pair and at least two poses")
        world, child = frames.pop()
        t = np.array([p.ts for p in trajectory])
        position = np.stack([p.position.to_numpy() for p in trajectory])
        rotation = Slerp(
            t,
            Rotation.from_quat([(q.x, q.y, q.z, q.w) for q in (p.orientation for p in trajectory)]),
        )
        extrinsic = Rotation.from_quat(rig.rotation_xyzw)
        chunks: list[Returns] = []
        skipped = 0
        count = 0
        sensor_frames: set[str] = set()
        timing: set[str] = set()
        for index, row in enumerate(store.streams[scans]):
            if index % rig.scan_stride:
                continue
            cloud: PointCloud2 = row.data
            sensor_frames.add(cloud.frame_id)
            xyz = cloud.points_f32()
            count += len(xyz)
            stamps = cloud.stamps_f64()
            offsets = cloud.offset_times_u32()
            if stamps is not None:
                timing.add("absolute")
            elif offsets is not None:
                timing.add("offset_ns")
                stamps = cloud.ts + offsets * 1e-9
            else:
                timing.add("scan")
                stamps = np.full(len(xyz), cloud.ts, dtype=float)
            stamps = stamps + rig.clock_offset_s
            use = (stamps >= t[0]) & (stamps <= t[-1])
            skipped += int((~use).sum())
            use &= np.linalg.norm(xyz, axis=1) > rig.min_range_m
            if not use.any():
                continue
            at = stamps[use]
            offset = np.column_stack([np.interp(at, t, axis) for axis in position.T])
            points = extrinsic.apply(xyz[use]) + rig.translation_m
            chunks.append((rotation(at).apply(points) + offset).astype(np.float32))
    if not chunks:
        raise ValueError("No selected returns within recorded pose times. Check clock and range.")
    if len(sensor_frames) != 1:
        raise ValueError(f"LiDAR frames changed during the recording: {sorted(sensor_frames)}")
    return np.concatenate(chunks), {
        "frame": world,
        "pose_child": child,
        "scanner": sensor_frames.pop(),
        "rig": rig.model_dump(),
        "timing": sorted(timing),
        "max_pose_gap_s": float(np.diff(t).max()),
        "sampled_returns": count,
        "outside_pose_interval": skipped,
    }


def read_lidar(
    path: Path, *, rig: Rig | None = None, stream: str | None = None
) -> tuple[Returns, dict[str, Any]]:
    """Read an XYZ array, PLY/PCD or recorded map. Supply rig for raw pose-tagged scans."""
    info: dict[str, Any]
    if rig is not None:
        if stream is not None:
            raise ValueError("Select a map stream or a raw sensor rig")
        points, info = _deskew(path, rig)
    elif path.suffix.lower() == ".npy":
        points = np.asarray(np.load(path, allow_pickle=False), dtype=np.float32)
        info = {"source": "npy"}
    elif path.suffix.lower() in (".ply", ".pcd"):
        points = np.asarray(o3d.io.read_point_cloud(str(path)).points, dtype=np.float32)
        info = {"source": path.suffix.lower()[1:]}
    else:
        with name_missing_package("load a recorded point cloud"):
            from dimos.mapping.relocalization.utils import load_premap

        cloud = load_premap(str(path.resolve(strict=True)), stream)
        points = cloud.points_f32()
        info = {"source": "map", "frame": cloud.frame_id, "stamp_s": cloud.ts, "stream": stream}
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError("Expected a nonempty N by 3 array of finite XYZ returns in metres")
    return points, {
        **info,
        "points": len(points),
        "bounds_m": [points.min(0).tolist(), points.max(0).tolist()],
    }


def project_returns(view: CameraView, points: Returns) -> Returns:
    """Nearest observed optical Z per rectified pixel. Empty pixels stay unknown (zero).

    The cloud can contain points from several scanner positions. This is a sparse
    projection, not evidence that every back surface was visible from the phone.
    """
    depth = np.full((view.height, view.width), np.inf, np.float32)
    f, cx, cy, _ = view.intrinsics
    # Bound scratch memory independently of the length of a recording.
    for start in range(0, len(points), 262144):
        xyz = (points[start : start + 262144] - view.center) @ np.array(view.camera_from_world).T
        xyz = xyz[xyz[:, 2] > 0]
        uv = xyz[:, :2] * (f / xyz[:, 2:]) + (cx, cy)
        inside = ((uv >= 0) & (uv < (view.width, view.height))).all(axis=1)
        x, y = uv[inside].astype(np.intp).T
        np.minimum.at(depth, (y, x), xyz[inside, 2])
    depth[np.isinf(depth)] = 0
    return depth


def visible_returns(depth: Returns, radius_px: int, step_m: float) -> Returns:
    """Mask ambiguous rays from a multi-view scan, independently of the model.

    A farther return can project through a hole in the foreground sampling.
    Keep only original measurements on the nearest layer in the supplied pixel
    neighbourhood. This also loses some real edges. Never fill an empty ray.
    """
    if radius_px < 1 or not 0 < step_m < np.inf:
        raise ValueError("Specify a positive pixel radius and depth step in metres")
    width = 2 * radius_px + 1
    near = cv2.erode(np.where(depth > 0, depth, np.inf), np.ones((width, width), np.uint8))
    return np.where(depth > near + step_m, 0, depth).astype(np.float32)
