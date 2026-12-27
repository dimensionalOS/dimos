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

from dimos.mapping.occupancy.gradient import gradient, voronoi_gradient
from dimos.mapping.occupancy.visualizations import visualize_occupancy_grid
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.data import get_data


@pytest.fixture
def occupancy() -> OccupancyGrid:
    return OccupancyGrid(np.load(get_data("e1cf83464442fb284b6f7ba2752546fc/occupancy_simple.npy")))


@pytest.mark.parametrize(
    ("method", "expected_image"),
    [
        ("simple", "e418f2a6858c757cb72bd25772749a16/gradient_simple.png"),
        ("voronoi", "3867c0fb5b00f8cb5e0876e5120a70d6/gradient_voronoi.png"),
    ],
)
def test_gradient(occupancy, method, expected_image) -> None:
    expected = Image.from_file(get_data(expected_image))

    match method:
        case "simple":
            og = gradient(occupancy, max_distance=1.5)
        case "voronoi":
            og = voronoi_gradient(occupancy, max_distance=1.5)
        case _:
            raise ValueError(f"Unknown resampling method: {method}")

    actual = visualize_occupancy_grid(og, "rainbow")
    np.testing.assert_array_equal(actual.data, expected.data)


def test_gradient_of_a_small_grid() -> None:
    """Test converting occupancy grid to gradient field."""
    # Create a small test grid with an obstacle in the middle
    data = np.zeros((10, 10), dtype=np.int8)
    data[4:6, 4:6] = 100  # 2x2 obstacle in center

    grid = OccupancyGrid(grid=data, resolution=0.1)  # 0.1m per cell

    # Convert to gradient
    gradient_grid = gradient(grid, obstacle_threshold=50, max_distance=1.0)

    # Check that we get an OccupancyGrid back
    assert isinstance(gradient_grid, OccupancyGrid)
    assert gradient_grid.grid.shape == (10, 10)
    assert gradient_grid.resolution == grid.resolution
    assert gradient_grid.frame_id == grid.frame_id

    # Obstacle cells should have value 100
    assert gradient_grid.grid[4, 4] == 100
    assert gradient_grid.grid[5, 5] == 100

    # Adjacent cells should have high values (near obstacles)
    assert gradient_grid.grid[3, 4] > 85  # Very close to obstacle
    assert gradient_grid.grid[4, 3] > 85  # Very close to obstacle

    # Cells at moderate distance should have moderate values
    assert 30 < gradient_grid.grid[0, 0] < 60  # Corner is ~0.57m away

    # Check that gradient decreases with distance
    assert gradient_grid.grid[3, 4] > gradient_grid.grid[2, 4]  # Closer is higher
    assert gradient_grid.grid[2, 4] > gradient_grid.grid[0, 4]  # Further is lower

    # Test with unknown cells
    data_with_unknown = data.copy()
    data_with_unknown[0:2, 0:2] = -1  # Add unknown area (close to obstacle)
    data_with_unknown[8:10, 8:10] = -1  # Add unknown area (far from obstacle)

    grid_with_unknown = OccupancyGrid(data_with_unknown, resolution=0.1)
    gradient_with_unknown = gradient(grid_with_unknown, max_distance=1.0)  # 1m max distance

    # Unknown cells should remain unknown (new behavior - unknowns are preserved)
    assert gradient_with_unknown.grid[0, 0] == -1  # Should remain unknown
    assert gradient_with_unknown.grid[1, 1] == -1  # Should remain unknown
    assert gradient_with_unknown.grid[8, 8] == -1  # Should remain unknown
    assert gradient_with_unknown.grid[9, 9] == -1  # Should remain unknown

    # Unknown cells count should be preserved
    assert gradient_with_unknown.unknown_cells == 8  # All unknowns preserved
