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
from scipy.ndimage import minimum_filter

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.detection.type.detection3d.pointcloud import Detection3DPC

BoundingBox = tuple[float, float, float, float]

FLOOR_CELL = 0.5  # meters
FLOOR_HEIGHT = 0.175  # between two voxel layers
BOX_FRACTION = 0.9
MIN_POINTS = 8
MIN_SHARE = 0.1
MIN_SURFACE = 3  # points
OBJECT_DEPTH = 0.5  # meters


def remove_floor(points: NDArray[np.float64]) -> NDArray[np.float64]:
    """Keep points well above the floor near them."""
    if len(points) == 0:
        return points
    cells = np.floor(points[:, :2] / FLOOR_CELL).astype(int)
    cells -= cells.min(axis=0)
    column, row = cells.T
    lowest = np.full(cells.max(axis=0) + 1, np.inf)
    np.minimum.at(lowest, (column, row), points[:, 2])
    floor = minimum_filter(lowest, size=3, mode="nearest")
    above: NDArray[np.float64] = points[points[:, 2] > floor[column, row] + FLOOR_HEIGHT]
    return above


def place_box(
    box: BoundingBox,
    cloud: PointCloud2,
    camera_info: CameraInfo,
    world_to_optical: Transform,
) -> NDArray[np.float64] | None:
    """Lidar points on the boxed object. The cloud has no floor."""
    points, pixels = Detection3DPC.project_cloud(cloud, camera_info, world_to_optical)
    points = points[_inside_box(pixels, box)]
    if len(points) < MIN_POINTS:
        return None

    camera = world_to_optical.inverse().translation.to_numpy()
    distances = np.linalg.norm(points - camera, axis=1)
    front = _nearest_surface(distances)
    if front is None:
        return None
    on_object = (distances >= front) & (distances < front + OBJECT_DEPTH)
    object_points: NDArray[np.float64] = points[on_object]
    return object_points


def _inside_box(pixels: NDArray[np.float64], box: BoundingBox) -> NDArray[np.bool_]:
    """Pixels near the middle of the box."""
    corners = np.array(box).reshape(2, 2)
    center = corners.mean(axis=0)
    half_size = BOX_FRACTION * (corners[1] - corners[0]) / 2
    inside: NDArray[np.bool_] = (np.abs(pixels - center) < half_size).all(axis=1)
    return inside


def _nearest_surface(distances: NDArray[np.float64]) -> float | None:
    """Closest distance with enough points behind it."""
    ordered = np.sort(distances)
    ends = np.searchsorted(ordered, ordered + OBJECT_DEPTH)
    counts = ends - np.arange(len(ordered))
    enough = max(MIN_SURFACE, MIN_SHARE * len(ordered))
    surfaces = ordered[counts >= enough]
    return float(surfaces[0]) if len(surfaces) > 0 else None
