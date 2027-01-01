# Copyright 2026-2027 Dimensional Inc.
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

"""Project the latest ``slam_body_points`` cloud onto the front camera as sparse depth."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable

from dimos.agents.graph.observation import intrinsic_from_camera_info, pose_from_odom, pose_matrix
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

FRONT_CAMERA_OPTICAL = "front_camera_optical"
_CLOUD_MAX_AGE_S = 0.5
_DEPTH_MM_PER_M = 1000.0
_POSE_BUFFER = 64
_BODY_FRAMES = frozenset({"body", "base_link"})


class BodyCloudDepthConfig(ModuleConfig):
    optical_frame: str = FRONT_CAMERA_OPTICAL
    cloud_max_age_s: float = _CLOUD_MAX_AGE_S


class BodyCloudDepth(Module):
    """Publish ``sparse_depth`` from the latest body cloud and a color frame.

    The depth image is stamped with the color timestamp so the live builder can
    pair depth to that exact color frame when the LIO clock and the camera clock differ.
    Body-frame points are moved from the pose at the cloud stamp to the pose at
    the color frame before projection. Cloud and LIO poses share one clock;
    the color pose is chosen by arrival so a host camera stamp need not match
    LIO time. Raw lidar is not an input.
    """

    config: BodyCloudDepthConfig

    slam_body_points: In[PointCloud2]
    slam_odom: In[Odometry]
    front_camera_info: In[CameraInfo]
    color_image: In[Image]
    tf: In[TFMessage]
    sparse_depth: Out[Image]
    projection_pose: Out[PoseStamped]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._cloud: PointCloud2 | None = None
        self._cloud_received_mono = 0.0
        self._info: CameraInfo | None = None
        self._tf_lookup: Any = None
        self._poses: deque[tuple[float, float, NDArray[np.float64]]] = deque(maxlen=_POSE_BUFFER)
        self._pose_msgs: deque[tuple[float, PoseStamped]] = deque(maxlen=_POSE_BUFFER)
        self._projection_pose: PoseStamped | None = None
        self._mono: Callable[[], float] = time.monotonic

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.slam_body_points.subscribe(self._on_cloud)))
        self.register_disposable(Disposable(self.slam_odom.subscribe(self._on_odom)))
        self.register_disposable(Disposable(self.front_camera_info.subscribe(self._on_info)))
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color)))

    def set_tf_lookup(self, lookup: Any) -> None:
        """Inject a TF lookup. Tests use this instead of a live tf port."""
        self._tf_lookup = lookup

    def set_clock(self, clock: Callable[[], float]) -> None:
        """Inject a monotonic clock. Tests use this instead of the process clock."""
        self._mono = clock

    def _on_cloud(self, cloud: PointCloud2) -> None:
        with self._lock:
            self._cloud = cloud
            self._cloud_received_mono = self._mono()

    def _on_odom(self, odom: Odometry) -> None:
        stamped = pose_from_odom(odom)
        pose = pose_matrix(stamped)
        with self._lock:
            received = self._mono()
            self._poses.append((float(odom.ts), received, pose))
            self._pose_msgs.append((received, stamped))

    def _on_info(self, info: CameraInfo) -> None:
        with self._lock:
            self._info = info

    def _on_color(self, color: Image) -> None:
        depth = self.project_for_color(color)
        if depth is None:
            return
        self.sparse_depth.publish(depth)
        pose = self._projection_pose
        if pose is not None:
            self.projection_pose.publish(
                PoseStamped(
                    float(color.ts),
                    pose.frame_id,
                    position=pose.position,
                    orientation=pose.orientation,
                )
            )

    def project_for_color(self, color: Image) -> Image | None:
        """Return DEPTH16 millimetres for ``color``, or None when projection cannot run."""
        now = self._mono()
        with self._lock:
            cloud = self._cloud
            info = self._info
            received = self._cloud_received_mono
            poses = list(self._poses)
            pose_msgs = list(self._pose_msgs)
        self._projection_pose = _nearest_pose_msg_by_receive(pose_msgs, now)
        if cloud is None or info is None:
            return None
        if (now - received) > float(self.config.cloud_max_age_s):
            return None
        cloud_frame = str(cloud.frame_id or "")
        if not cloud_frame:
            return None
        transform = self._lookup_transform(cloud_frame)
        if transform is None:
            return None
        width = int(info.width)
        height = int(info.height)
        if width <= 0 or height <= 0:
            return None
        points = np.asarray(cloud.as_numpy()[0], dtype=np.float64)
        points = _motion_align_points(
            points,
            cloud_frame,
            poses,
            float(cloud.ts),
            now,
        )
        depth = project_points_to_depth(
            points,
            transform.to_matrix(),
            intrinsic_from_camera_info(info),
            width,
            height,
        )
        return Image.from_numpy(
            depth,
            format=ImageFormat.DEPTH16,
            frame_id=self.config.optical_frame,
            ts=float(color.ts),
        )

    def _lookup_transform(self, cloud_frame: str) -> Transform | None:
        lookup = self._tf_lookup
        if lookup is None:
            port = getattr(self, "tf", None)
            if port is None or getattr(port, "_transport", None) is None:
                return None
            lookup = self.tfbuffer
        try:
            found = lookup.get(self.config.optical_frame, cloud_frame, warn=False)
        except Exception:
            logger.exception("body cloud TF lookup failed for frame %s", cloud_frame)
            return None
        if isinstance(found, Transform):
            return found
        return None


def _motion_align_points(
    points: NDArray[np.float64],
    cloud_frame: str,
    poses: list[tuple[float, float, NDArray[np.float64]]],
    cloud_ts: float,
    color_mono: float,
) -> NDArray[np.float64]:
    """Move body-frame points from the cloud-stamp pose to the color pose."""
    if cloud_frame not in _BODY_FRAMES or points.size == 0 or len(poses) < 2:
        return points
    pose_then = _nearest_pose_by_stamp(poses, cloud_ts)
    pose_now = _nearest_pose_by_receive(poses, color_mono)
    if pose_then is None or pose_now is None:
        return points
    if np.allclose(pose_then, pose_now):
        return points
    xyz = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    ones = np.ones((xyz.shape[0], 1), dtype=np.float64)
    world = (pose_then @ np.hstack((xyz, ones)).T).T
    aligned = (np.linalg.inv(pose_now) @ world.T).T
    return aligned[:, :3]


def _nearest_pose_by_stamp(
    poses: list[tuple[float, float, NDArray[np.float64]]],
    stamp: float,
) -> NDArray[np.float64] | None:
    if not poses:
        return None
    best_pose = poses[0][2]
    best_dt = abs(poses[0][0] - stamp)
    for msg_ts, _recv, pose in poses[1:]:
        dt = abs(msg_ts - stamp)
        if dt < best_dt:
            best_dt = dt
            best_pose = pose
    return best_pose


def _nearest_pose_by_receive(
    poses: list[tuple[float, float, NDArray[np.float64]]],
    recv_mono: float,
) -> NDArray[np.float64] | None:
    if not poses:
        return None
    best_pose = poses[0][2]
    best_dt = abs(poses[0][1] - recv_mono)
    for _msg_ts, recv, pose in poses[1:]:
        dt = abs(recv - recv_mono)
        if dt < best_dt:
            best_dt = dt
            best_pose = pose
    return best_pose


def _nearest_pose_msg_by_receive(
    poses: list[tuple[float, PoseStamped]],
    recv_mono: float,
) -> PoseStamped | None:
    if not poses:
        return None
    best_pose = poses[0][1]
    best_dt = abs(poses[0][0] - recv_mono)
    for recv, pose in poses[1:]:
        dt = abs(recv - recv_mono)
        if dt < best_dt:
            best_dt = dt
            best_pose = pose
    return best_pose


def project_points_to_depth(
    points: NDArray[np.float64],
    optical_from_cloud: NDArray[np.float64],
    intrinsic: NDArray[np.float64],
    width: int,
    height: int,
) -> NDArray[np.uint16]:
    """Pinhole-project cloud points. Nearest positive depth wins; empty pixels stay 0."""
    depth = np.zeros((int(height), int(width)), dtype=np.uint16)
    if points.size == 0 or width <= 0 or height <= 0:
        return depth
    xyz = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    ones = np.ones((xyz.shape[0], 1), dtype=np.float64)
    optical = (np.asarray(optical_from_cloud, dtype=np.float64) @ np.hstack((xyz, ones)).T).T
    z = optical[:, 2]
    visible = z > 0.0
    if not np.any(visible):
        return depth
    optical = optical[visible]
    z = optical[:, 2]
    fx = float(intrinsic[0, 0])
    fy = float(intrinsic[1, 1])
    cx = float(intrinsic[0, 2])
    cy = float(intrinsic[1, 2])
    if fx == 0.0 or fy == 0.0:
        return depth
    u = np.rint(fx * optical[:, 0] / z + cx).astype(np.int32)
    v = np.rint(fy * optical[:, 1] / z + cy).astype(np.int32)
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    u = u[inside]
    v = v[inside]
    millimetres = np.clip(np.rint(z[inside] * _DEPTH_MM_PER_M), 1, 65535).astype(np.uint16)
    # Farthest first so the nearest sample remains after later writes.
    order = np.argsort(-millimetres)
    depth[v[order], u[order]] = millimetres[order]
    return depth
