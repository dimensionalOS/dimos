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

from collections.abc import Generator

import numpy as np
import pytest

from dimos.mapping.pointclouds.occupancy import height_cost_occupancy
from dimos.mapping.voxels.grid import VoxelGrid
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.utils.data import get_data
from dimos.utils.testing.legacy_pickle import LegacyPickleStore

pytestmark = pytest.mark.self_hosted


@pytest.fixture
def grid() -> Generator[VoxelGrid, None, None]:
    g = VoxelGrid()
    yield g
    g.dispose()


@pytest.fixture
def lidar_store() -> LegacyPickleStore[PointCloud2]:
    return LegacyPickleStore(
        get_data("d208cdf537ad01eed2068a4665e454ed/unitree_go2_office_walk2") / "lidar"
    )


def test_ingest_a_few(grid: VoxelGrid, lidar_store: LegacyPickleStore[PointCloud2]) -> None:
    for i in [1, 4, 8]:
        frame = lidar_store.find_closest_seek(i)
        assert frame is not None
        grid.add_frame(frame)

    assert len(grid.get_global_pointcloud2()) == 30136


@pytest.mark.parametrize(
    "voxel_size, expected_points",
    [
        (0.5, 277),
        (0.1, 7290),
        (0.05, 28199),
    ],
)
def test_roundtrip(
    lidar_store: LegacyPickleStore[PointCloud2],
    voxel_size: float,
    expected_points: int,
    request: pytest.FixtureRequest,
) -> None:
    lidar_frame = lidar_store.find_closest_seek(10.0)
    assert lidar_frame is not None

    grid = VoxelGrid(voxel_size=voxel_size)
    request.addfinalizer(grid.dispose)
    grid.add_frame(lidar_frame)

    global1 = grid.get_global_pointcloud2()
    assert len(global1) == expected_points

    # loseless roundtrip
    if voxel_size == 0.05:
        assert len(global1) == len(lidar_frame)
        # TODO: we want __eq__ on PointCloud2 - should actually compare
        # all points in both frames

    grid.add_frame(global1)
    # no new information, no global map change
    assert len(grid.get_global_pointcloud2()) == len(global1)


def test_roundtrip_range_preserved(
    grid: VoxelGrid, lidar_store: LegacyPickleStore[PointCloud2]
) -> None:
    """Test that input coordinate ranges are preserved in output."""
    frame = lidar_store.find_closest_seek(1.0)
    assert frame is not None
    input_pts = np.asarray(frame.pointcloud.points)

    grid.add_frame(frame)

    out_pcd = grid.get_global_pointcloud().to_legacy()
    out_pts = np.asarray(out_pcd.points)

    voxel_size = grid._voxel_size
    tolerance = voxel_size  # Allow one voxel of difference at boundaries

    # TODO: we want __eq__ on PointCloud2 - should actually compare
    # all points in both frames

    for axis, name in enumerate(["X", "Y", "Z"]):
        in_min, in_max = input_pts[:, axis].min(), input_pts[:, axis].max()
        out_min, out_max = out_pts[:, axis].min(), out_pts[:, axis].max()

        assert abs(in_min - out_min) < tolerance, f"{name} min mismatch: in={in_min}, out={out_min}"
        assert abs(in_max - out_max) < tolerance, f"{name} max mismatch: in={in_max}, out={out_max}"


def test_height_cost_occupancy_from_lidar(lidar_store: LegacyPickleStore[PointCloud2]) -> None:
    frame = lidar_store.find_closest_seek(1.0)
    assert frame is not None

    costmap = height_cost_occupancy(frame, resolution=0.05, can_pass_under=0.6, can_climb=0.15)

    # Basic sanity checks
    assert costmap.grid is not None
    assert costmap.width > 0
    assert costmap.height > 0

    # Costs should be in range -1 to 100 (-1 = unknown)
    assert costmap.grid.min() >= -1
    assert costmap.grid.max() <= 100

    # Check we have some unknown, some known
    known_mask = costmap.grid >= 0
    assert known_mask.sum() > 0, "Expected some known cells"
    assert (~known_mask).sum() > 0, "Expected some unknown cells"
