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

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import CostValues, OccupancyGrid
from dimos.navigation.go2.replanning_a_star.goal_validator import find_safe_goal
from dimos.utils.data import get_data


@pytest.fixture
def costmap() -> OccupancyGrid:
    return OccupancyGrid(np.load(get_data("occupancy_simple.npy")))


@pytest.mark.parametrize(
    "input_pos,expected_pos",
    [
        # Identical.
        ((6.15, 10.0), (6.15, 10.0)),
        # Very slightly off.
        ((6.0, 10.0), (6.05, 10.0)),
        # Don't pick a spot that's the closest, but is actually on the other side of the wall.
        ((5.0, 9.0), (5.85, 9.6)),
    ],
)
def test_find_safe_goal(costmap, input_pos, expected_pos) -> None:
    goal = Vector3(input_pos[0], input_pos[1], 0.0)

    safe_goal = find_safe_goal(
        costmap,
        goal,
        algorithm="bfs_contiguous",
        cost_threshold=CostValues.OCCUPIED,
        min_clearance=0.3,
        max_search_distance=5.0,
        connectivity_check_radius=0,
    )

    assert safe_goal == Vector3(expected_pos[0], expected_pos[1], 0.0)


@pytest.mark.parametrize("algorithm", ["bfs", "bfs_contiguous"])
@pytest.mark.parametrize(
    "goal,radius,expected",
    [
        ((0.75, 0.25, 0.0), 0.25, None),
        ((0.4375, 0.4375, 0.3), 0.125, Vector3(0.5, 0.5, 0.0)),
    ],
)
def test_safe_goal_stays_within_radius_of_request(
    algorithm: str, goal: tuple[float, float, float], radius: float, expected: Vector3 | None
) -> None:
    cells = np.full((4, 4), 100, dtype=np.int8)
    cells[2, 1:3] = 0

    result = find_safe_goal(
        OccupancyGrid(cells, resolution=0.25),
        goal,
        algorithm=algorithm,
        min_clearance=0.0,
        max_search_distance=radius,
        connectivity_check_radius=0,
    )

    assert result == expected


@pytest.mark.parametrize("algorithm", ["bfs", "bfs_contiguous"])
@pytest.mark.parametrize("y", [0.4, 2.0])
def test_zero_radius_requires_exact_goal(algorithm: str, y: float) -> None:
    grid = OccupancyGrid(
        np.zeros((24, 24), dtype=np.int8), resolution=0.1, origin=Pose(0.1, 0.1, 0.0)
    )

    exact = find_safe_goal(grid, (0.4, y), algorithm=algorithm, max_search_distance=0.0)
    nearby = find_safe_goal(grid, (0.41, y), algorithm=algorithm, max_search_distance=0.0)

    assert exact == Vector3(0.4, y, 0.0)
    assert nearby is None


@pytest.mark.parametrize("algorithm", ["bfs", "bfs_contiguous"])
def test_safe_goal_at_radius_from_rounded_down_start(algorithm: str) -> None:
    y, x = np.indices((32, 80))
    free = (abs(y - 15) <= 1) | (x >= 41)
    grid = OccupancyGrid(np.where(free, 0, 100).astype(np.int8), resolution=0.1)

    # 0.3 / 0.1 rounds just below cell 3. The first clear cell is exactly 4 m away.
    result = find_safe_goal(grid, (0.3, 1.5), algorithm=algorithm, max_search_distance=4.0)

    assert result == Vector3(4.3, 1.5, 0.0)
