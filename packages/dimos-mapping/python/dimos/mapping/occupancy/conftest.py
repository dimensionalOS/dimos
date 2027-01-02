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

from dimos.mapping.occupancy.gradient import gradient
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.utils.data import get_data

# The way A* takes through `occupancy` from (4.0, 2.0) to (6.15, 10.0). Each step goes one
# cell up, and one to the left (<), one to the right (>) or straight (|).
PATH_STEPS = (
    "||<||||>>>>>>>|||>>|>|>>>>|>>||>|||>||||>|||><<<<<<<<|<|<|<<|||<||||||||||>|>>|>"
    "|>>||||||<|||>||>|>>>>>>>>|>|>||>|>|||||>>>|>>||>|>>>|>|>|>|>||>|||||||<||>>|>>>"
)


@pytest.fixture
def occupancy() -> OccupancyGrid:
    return OccupancyGrid(np.load(get_data("e1cf83464442fb284b6f7ba2752546fc/occupancy_simple.npy")))


@pytest.fixture
def occupancy_gradient(occupancy) -> OccupancyGrid:
    return gradient(occupancy, max_distance=1.5)


@pytest.fixture
def planned_path(occupancy) -> Path:
    start = occupancy.world_to_grid((4.0, 2.0))
    columns = np.cumsum([start.x, *("<|>".index(step) - 1 for step in PATH_STEPS)])
    cells = [(column, start.y + row) for row, column in enumerate(columns)]
    return Path(
        frame_id="world",
        poses=[
            PoseStamped(frame_id="world", position=occupancy.grid_to_world(cell)) for cell in cells
        ],
    )
