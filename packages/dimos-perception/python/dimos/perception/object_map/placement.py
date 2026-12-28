# Copyright 2025-2026 Dimensional Inc.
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

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.detection.type.detection3d.pointcloud import Detection3DPC

BoundingBox = tuple[float, float, float, float]

FLOOR_HEIGHT = 0.2  # meters
BOX_FRACTION = 0.8
MIN_POINTS = 8
SURFACE_DEPTH = 0.3  # meters
OBJECT_DEPTH = 0.5  # meters


def place_box(
    box: BoundingBox,
    cloud: PointCloud2,
    camera_info: CameraInfo,
    world_to_optical: Transform,
) -> NDArray[np.float64] | None:
    """World position of the boxed object."""
    points, pixels = Detection3DPC.project_cloud(cloud, camera_info, world_to_optical)
    keep = _inside_box(pixels, box) & (points[:, 2] > FLOOR_HEIGHT)
    points = points[keep]
    if len(points) < MIN_POINTS:
        return None

    camera = world_to_optical.inverse().translation.to_numpy()
    distances = np.linalg.norm(points - camera, axis=1)
    front = _nearest_surface(distances)
    if front is None:
        return None

    on_object = (distances >= front) & (distances < front + OBJECT_DEPTH)
    position: NDArray[np.float64] = np.median(points[on_object], axis=0)
    return position


def _inside_box(pixels: NDArray[np.float64], box: BoundingBox) -> NDArray[np.bool_]:
    """Pixels near the middle of the box."""
    corners = np.array(box).reshape(2, 2)
    center = corners.mean(axis=0)
    half_size = BOX_FRACTION * (corners[1] - corners[0]) / 2
    inside: NDArray[np.bool_] = (np.abs(pixels - center) < half_size).all(axis=1)
    return inside


def _nearest_surface(distances: NDArray[np.float64]) -> float | None:
    """Closest distance where enough points sit together."""
    ordered = np.sort(distances)
    spread = ordered[MIN_POINTS - 1 :] - ordered[: len(ordered) - MIN_POINTS + 1]
    solid = np.flatnonzero(spread < SURFACE_DEPTH)
    return float(ordered[solid[0]]) if len(solid) else None
