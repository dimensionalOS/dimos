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
