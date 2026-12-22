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

"""Shared observation types for live graph ingest and replay."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

# DEPTH16 stores millimetres, matching ScanNet and RealSense depth images.
_DEPTH16_SCALE_M = 0.001
_MIN_DEPTH_M = 0.4
_MAX_DEPTH_M = 5.0


@dataclass
class GraphDetection:
    """One compact object observation: a label and an optional metric center."""

    label: str
    object_id: int | None = None
    center: list[float] | None = None
    kind: str = "object"
    uv: tuple[int, int] | None = None
    bbox: tuple[int, int, int, int] | None = None
    box: list[list[float]] | None = None
    room: dict[str, object] | None = None


@dataclass
class GraphObservation:
    """One keyframe the graph builder accepts from live streams or replay."""

    frame_id: int
    t: float
    color: Image | None = None
    pose: PoseStamped | None = None
    sparse_depth: Image | None = None
    detections: list[GraphDetection] = field(default_factory=list)
    color_intrinsic: NDArray[np.float64] | None = None
    depth_intrinsic: NDArray[np.float64] | None = None


def sparsify_depth(depth: Image, stride: int) -> Image:
    """Keep every ``stride``-th depth sample and zero the rest.

    The robot can publish this compact depth image. Full lidar stays onboard.
    """
    if stride < 1:
        raise ValueError("stride must be >= 1")
    data = np.array(depth.data, copy=True)
    if stride > 1:
        keep = np.zeros(data.shape[:2], dtype=bool)
        keep[::stride, ::stride] = True
        data[~keep] = 0
    return Image.from_numpy(data, format=depth.format, frame_id=depth.frame_id, ts=depth.ts)


def pose_stamped_from_matrix(
    matrix: NDArray[np.float64],
    ts: float,
    frame_id: str = "map",
) -> PoseStamped:
    """Camera-to-world 4x4 pose as ``PoseStamped``."""
    quat = Quaternion.from_rotation_matrix(np.asarray(matrix[:3, :3], dtype=np.float64))
    return PoseStamped(
        ts,
        frame_id,
        position=np.asarray(matrix[:3, 3], dtype=np.float64),
        orientation=quat,
    )


def pose_matrix(pose: PoseStamped) -> NDArray[np.float64]:
    """4x4 camera-to-world matrix from a stamped pose."""
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = pose.orientation.to_rotation_matrix()
    matrix[:3, 3] = (float(pose.x), float(pose.y), float(pose.z))
    return matrix


def pose_from_odom(odom: Odometry) -> PoseStamped:
    """``slam_odom`` as the same ``PoseStamped`` the graph builder stores."""
    return odom.to_pose_stamped()


def compose_pose(base: PoseStamped, base_to_child: NDArray[np.float64]) -> PoseStamped:
    """Apply a base-to-child 4x4 mount to a base pose. Result is the child pose."""
    world = pose_matrix(base) @ np.asarray(base_to_child, dtype=np.float64)
    return pose_stamped_from_matrix(world, float(base.ts), frame_id=base.frame_id or "map")


def optical_mount(
    xyz: tuple[float, float, float],
    optical_xyzw: tuple[float, float, float, float] = (-0.5, 0.5, -0.5, 0.5),
) -> NDArray[np.float64]:
    """Base-to-optical transform: camera center, then the ROS optical rotation."""
    mount = np.eye(4, dtype=np.float64)
    mount[:3, :3] = Quaternion(*optical_xyzw).to_rotation_matrix()
    mount[:3, 3] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
    return mount


def scale_intrinsic(
    intrinsic: NDArray[np.float64],
    source_hw: tuple[int, int],
    target_hw: tuple[int, int],
) -> NDArray[np.float64]:
    """Scale a color intrinsic onto a depth image of a different size."""
    source_h, source_w = int(source_hw[0]), int(source_hw[1])
    target_h, target_w = int(target_hw[0]), int(target_hw[1])
    scaled = np.array(intrinsic, dtype=np.float64, copy=True)
    if source_w <= 0 or source_h <= 0:
        return scaled
    sx = float(target_w) / float(source_w)
    sy = float(target_h) / float(source_h)
    scaled[0, 0] *= sx
    scaled[0, 2] *= sx
    scaled[1, 1] *= sy
    scaled[1, 2] *= sy
    return scaled


def camera_info_from_intrinsic(
    intrinsic: NDArray[np.float64],
    *,
    width: int,
    height: int,
    ts: float,
    frame_id: str = "camera",
) -> CameraInfo:
    """Pack a 3x3 or 4x4 intrinsic matrix into ``CameraInfo``."""
    matrix = np.asarray(intrinsic, dtype=np.float64)
    return CameraInfo(
        height=int(height),
        width=int(width),
        K=[
            float(matrix[0, 0]),
            float(matrix[0, 1]),
            float(matrix[0, 2]),
            float(matrix[1, 0]),
            float(matrix[1, 1]),
            float(matrix[1, 2]),
            float(matrix[2, 0]),
            float(matrix[2, 1]),
            float(matrix[2, 2]),
        ],
        ts=float(ts),
        frame_id=frame_id,
    )


def intrinsic_from_camera_info(info: CameraInfo) -> NDArray[np.float64]:
    """4x4 intrinsic matrix from ``CameraInfo.K``."""
    values = list(info.K or [])
    matrix = np.eye(4, dtype=np.float64)
    if len(values) >= 9:
        matrix[0, 0] = float(values[0])
        matrix[0, 1] = float(values[1])
        matrix[0, 2] = float(values[2])
        matrix[1, 0] = float(values[3])
        matrix[1, 1] = float(values[4])
        matrix[1, 2] = float(values[5])
        matrix[2, 0] = float(values[6])
        matrix[2, 1] = float(values[7])
        matrix[2, 2] = float(values[8])
    return matrix


def depth_meters(depth: Image) -> NDArray[np.float32]:
    """Depth image in metres. ``DEPTH16`` is treated as millimetres."""
    raw = np.asarray(depth.data)
    if depth.format == ImageFormat.DEPTH16 or raw.dtype == np.uint16:
        metres = raw.astype(np.float32) * _DEPTH16_SCALE_M
    else:
        metres = raw.astype(np.float32)
    if metres.ndim == 3:
        metres = metres[:, :, 0]
    invalid = (metres < _MIN_DEPTH_M) | (metres > _MAX_DEPTH_M)
    metres = metres.copy()
    metres[invalid] = 0.0
    return metres


def lift_uv(
    uv: tuple[int, int],
    depth: Image,
    pose: PoseStamped,
    intrinsic: NDArray[np.float64],
    window: int = 2,
) -> list[float] | None:
    """Lift one pixel through compact depth and pose. Returns a world center."""
    metres = depth_meters(depth)
    height, width = metres.shape
    u, v = int(uv[0]), int(uv[1])
    if not (0 <= u < width and 0 <= v < height):
        return None
    u0, u1 = max(0, u - window), min(width, u + window + 1)
    v0, v1 = max(0, v - window), min(height, v + window + 1)
    patch = metres[v0:v1, u0:u1]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    z = float(np.median(valid))
    fx = float(intrinsic[0, 0])
    fy = float(intrinsic[1, 1])
    cx = float(intrinsic[0, 2])
    cy = float(intrinsic[1, 2])
    if fx == 0.0 or fy == 0.0:
        return None
    camera = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z, 1.0], dtype=np.float64)
    world = pose_matrix(pose) @ camera
    return [float(world[0]), float(world[1]), float(world[2])]


def lift_bbox(
    bbox: tuple[int, int, int, int],
    color_shape: tuple[int, int],
    depth: Image,
    pose: PoseStamped,
    metric_intrinsics: NDArray[np.float64],
    *,
    max_search: int = 16,
) -> list[float] | None:
    """Lift a color-image box through sparse metric depth and pose."""
    metres = depth_meters(depth)
    depth_h, depth_w = metres.shape
    color_h, color_w = color_shape
    if color_w <= 0 or color_h <= 0:
        return None
    x0, y0, x1, y1 = bbox
    u0 = int(np.clip(np.floor(x0 * depth_w / color_w), 0, depth_w - 1))
    v0 = int(np.clip(np.floor(y0 * depth_h / color_h), 0, depth_h - 1))
    u1 = int(np.clip(np.ceil(x1 * depth_w / color_w), u0 + 1, depth_w))
    v1 = int(np.clip(np.ceil(y1 * depth_h / color_h), v0 + 1, depth_h))
    region = metres[v0:v1, u0:u1]
    valid_mask = region > 0
    if not np.any(valid_mask):
        grow = max_search
        u0 = max(0, u0 - grow)
        v0 = max(0, v0 - grow)
        u1 = min(depth_w, u1 + grow)
        v1 = min(depth_h, v1 + grow)
        region = metres[v0:v1, u0:u1]
        valid_mask = region > 0
        if not np.any(valid_mask):
            return None
    ys, xs = np.nonzero(valid_mask)
    z = float(np.median(region[valid_mask]))
    u = float(u0 + np.median(xs))
    v = float(v0 + np.median(ys))
    k = np.asarray(metric_intrinsics, dtype=np.float64)
    fx = float(k[0, 0])
    fy = float(k[1, 1])
    cx = float(k[0, 2])
    cy = float(k[1, 2])
    if fx == 0.0 or fy == 0.0:
        return None
    camera = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z, 1.0], dtype=np.float64)
    world = pose_matrix(pose) @ camera
    return [float(world[0]), float(world[1]), float(world[2])]


def lift_bbox_box(
    bbox: tuple[int, int, int, int],
    color_shape: tuple[int, int],
    depth: Image,
    pose: PoseStamped,
    metric_intrinsics: NDArray[np.float64],
    *,
    min_points: int = 8,
    max_search: int = 16,
) -> list[list[float]] | None:
    """3D axis-aligned box from sparse depth inside a color-image bbox.

    Matches the offline ``build_objects`` percentile box shape
    ``[[xmin, ymin, zmin], [xmax, ymax, zmax]]``.
    """
    metres = depth_meters(depth)
    depth_h, depth_w = metres.shape
    color_h, color_w = color_shape
    if color_w <= 0 or color_h <= 0:
        return None
    x0, y0, x1, y1 = bbox
    u0 = int(np.clip(np.floor(x0 * depth_w / color_w), 0, depth_w - 1))
    v0 = int(np.clip(np.floor(y0 * depth_h / color_h), 0, depth_h - 1))
    u1 = int(np.clip(np.ceil(x1 * depth_w / color_w), u0 + 1, depth_w))
    v1 = int(np.clip(np.ceil(y1 * depth_h / color_h), v0 + 1, depth_h))
    region = metres[v0:v1, u0:u1]
    valid_mask = region > 0
    if not np.any(valid_mask):
        grow = max_search
        u0 = max(0, u0 - grow)
        v0 = max(0, v0 - grow)
        u1 = min(depth_w, u1 + grow)
        v1 = min(depth_h, v1 + grow)
        region = metres[v0:v1, u0:u1]
        valid_mask = region > 0
        if not np.any(valid_mask):
            return None
    ys, xs = np.nonzero(valid_mask)
    if int(ys.size) < min_points:
        return None
    k = np.asarray(metric_intrinsics, dtype=np.float64)
    fx = float(k[0, 0])
    fy = float(k[1, 1])
    cx = float(k[0, 2])
    cy = float(k[1, 2])
    if fx == 0.0 or fy == 0.0:
        return None
    z = region[valid_mask].astype(np.float64)
    u = (u0 + xs).astype(np.float64)
    v = (v0 + ys).astype(np.float64)
    camera = np.stack(
        ((u - cx) * z / fx, (v - cy) * z / fy, z, np.ones(z.shape[0], dtype=np.float64)),
        axis=1,
    )
    world = (pose_matrix(pose) @ camera.T).T[:, :3]
    lo, hi = np.percentile(world, [5, 95], axis=0)
    return [
        [float(lo[0]), float(lo[1]), float(lo[2])],
        [float(hi[0]), float(hi[1]), float(hi[2])],
    ]
