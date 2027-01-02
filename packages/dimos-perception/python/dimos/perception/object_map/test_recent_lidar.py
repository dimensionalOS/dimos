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
import pytest

from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.object_map.recent_lidar import RecentLidar


def scan(ts):
    """A floor point below a point at x = ts."""
    points = np.array([[ts, 0.0, 0.0], [ts, 0.0, 1.0]])
    return PointCloud2.from_numpy(points, frame_id="world", timestamp=ts)


def test_cloud_keeps_recent_points_above_floor():
    lidar = RecentLidar()
    for ts in (1.0, 4.0, 10.0):
        lidar.add(scan(ts))

    cloud = lidar.cloud()

    points = cloud.as_numpy()[0]
    assert sorted(points[:, 0]) == pytest.approx([4.0, 10.0])
    assert points[:, 2] == pytest.approx([1.0, 1.0])
    assert cloud.ts == 10.0


def test_point_seen_again_stays():
    lidar = RecentLidar()
    lidar.add(scan(1.0))
    lidar.cloud()
    again = PointCloud2.from_numpy(scan(1.0).points_f32(), frame_id="world", timestamp=8.0)
    lidar.add(again)
    lidar.cloud()
    lidar.add(scan(10.0))

    points = lidar.cloud().as_numpy()[0]

    assert sorted(points[:, 0]) == pytest.approx([1.0, 10.0])


@pytest.mark.parametrize("earlier", [[], [1.0]])
def test_empty_scan_gives_an_empty_cloud(earlier):
    lidar = RecentLidar()
    for ts in earlier:
        lidar.add(scan(ts))
    lidar.add(PointCloud2.from_numpy(np.empty((0, 3)), frame_id="world", timestamp=20.0))

    assert len(lidar.cloud()) == 0
