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

from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.object_map.placement import remove_floor

HISTORY = 8.0  # seconds
VOXEL_SIZE = 0.05  # meters


class RecentLidar:
    """One point per voxel seen in the last few seconds."""

    def __init__(self) -> None:
        self._new_scans: list[PointCloud2] = []
        self._points = np.empty((0, 3))
        self._seen = np.empty(0)

    def add(self, scan: PointCloud2) -> None:
        self._new_scans.append(scan)

    def cloud(self) -> PointCloud2:
        """All recent scans as one, without the floor."""
        newest = self._new_scans[-1]
        for scan in self._new_scans:
            points = scan.points_f32()
            self._points = np.vstack([points, self._points])
            self._seen = np.append(np.full(len(points), scan.ts), self._seen)
        self._new_scans = []

        recent = self._seen >= newest.ts - HISTORY
        self._points = self._points[recent]
        self._seen = self._seen[recent]
        if len(self._points) > 0:
            kept = _first_per_voxel(self._points)
            self._points = self._points[kept]
            self._seen = self._seen[kept]
        return PointCloud2.from_numpy(
            remove_floor(self._points), frame_id=newest.frame_id, timestamp=newest.ts
        )


def _first_per_voxel(points: NDArray[np.float64]) -> NDArray[np.intp]:
    """Index of the first point in each voxel."""
    voxels = np.floor(points / VOXEL_SIZE).astype(int)
    voxels -= voxels.min(axis=0)
    voxel_ids = np.ravel_multi_index(tuple(voxels.T), tuple(voxels.max(axis=0) + 1))
    _, first = np.unique(voxel_ids, return_index=True)
    return first
