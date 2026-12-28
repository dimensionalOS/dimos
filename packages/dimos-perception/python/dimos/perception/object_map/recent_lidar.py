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

from collections import deque

import numpy as np

from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.object_map.placement import remove_floor

HISTORY = 8.0  # seconds
VOXEL_SIZE = 0.05  # meters


class RecentLidar:
    """The last few seconds of lidar scans."""

    def __init__(self) -> None:
        self._scans: deque[PointCloud2] = deque()

    def add(self, scan: PointCloud2) -> None:
        self._scans.append(scan)
        while self._scans[0].ts < scan.ts - HISTORY:
            self._scans.popleft()

    def cloud(self) -> PointCloud2:
        """All recent scans as one, without the floor."""
        points = np.vstack([scan.points_f32() for scan in self._scans])
        newest = self._scans[-1]
        cloud = PointCloud2.from_numpy(points, frame_id=newest.frame_id, timestamp=newest.ts)
        merged = cloud.voxel_downsample(VOXEL_SIZE).as_numpy()[0]
        return PointCloud2.from_numpy(
            remove_floor(merged), frame_id=newest.frame_id, timestamp=newest.ts
        )
