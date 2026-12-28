#!/usr/bin/env python3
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


import cv2
import numpy as np
import pytest

from dimos.mapping.occupancy.gradient import gradient
from dimos.mapping.occupancy.visualizations import visualize_occupancy_grid
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.utils.data import get_data


@pytest.fixture
def occupancy_gradient() -> OccupancyGrid:
    occupancy = OccupancyGrid(
        np.load(get_data("e1cf83464442fb284b6f7ba2752546fc/occupancy_simple.npy"))
    )
    return gradient(occupancy, max_distance=1.5)


@pytest.mark.parametrize(
    ("palette", "expected_image"),
    [
        ("rainbow", "3dc1e3b6519f7d7ff25b16c3124ee447/visualize_occupancy_rainbow.png"),
        ("turbo", "c21874bab6ec7cd9692d2b1e67498ddf/visualize_occupancy_turbo.png"),
    ],
)
def test_visualize_occupancy_grid(occupancy_gradient, palette, expected_image) -> None:
    expected = cv2.imread(get_data(expected_image), cv2.IMREAD_COLOR)

    result = visualize_occupancy_grid(occupancy_gradient, palette)

    np.testing.assert_array_equal(result.data, expected)
