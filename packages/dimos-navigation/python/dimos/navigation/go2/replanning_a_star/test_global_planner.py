# Copyright 2026 Dimensional Inc.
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

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from itertools import count
import math
from threading import Event
import time
from unittest.mock import MagicMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops

from dimos.core.transport import ZenohTransport
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import CostValues, OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star import global_planner
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner
from dimos.navigation.go2.replanning_a_star.local_planner import (
    LocalPlanner,
    PlannerState,
    StopMessage,
)
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.go2.replanning_a_star.path_clearance import PathClearance
from dimos.navigation.spec import cancel_goal
from dimos.utils.testing.waiting import wait_until


def test_find_wide_path_with_start_inside_inflation() -> None:
    """A wall observed at the last moment can be so close that its inflation
    covers the robot's own cell (the robot drove there before the costmap
    caught up). Planning must still find a way out instead of failing."""

    resolution = 0.05
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[20:40, 30] = 100  # wall at x=1.5m spanning y=1.0..2.0m
    costmap = OccupancyGrid(grid=grid, resolution=resolution, origin=Pose(), frame_id="world")

    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_global_costmap(costmap)

    # 7 cm in front of the wall: within the inflation radius
    # (robot_width * 1.1 / 2 = 0.165m), so the start cell is engulfed.
    robot = Vector3(1.43, 1.5, 0)
    # On the other side of the wall; the path must round a wall end.
    goal = Vector3(2.75, 1.5, 0)

    path = planner._find_wide_path(goal, robot)

    assert path is not None
    assert len(path.poses) > 0


def test_safe_goal_shift_ignores_the_height_of_the_goal(mocker: MockerFixture) -> None:
    """A goal built from odometry sits at the height of the robot's body. Snapping
    it to a costmap cell moves it a few centimetres, which deserves no warning."""

    warning = mocker.patch.object(global_planner.logger, "warning")
    grid = np.zeros((60, 60), dtype=np.int8)
    costmap = OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_global_costmap(costmap)

    safe_goal = planner._find_safe_goal(Vector3(1.52, 1.52, 0.29))

    assert safe_goal is not None
    assert (round(safe_goal.x, 2), round(safe_goal.y, 2)) == (1.5, 1.5)
    warning.assert_not_called()


def test_replan_near_the_goal_ignores_the_height_of_the_robot() -> None:
    """Within the replan tolerance of the goal the robot has arrived, however far
    its body is above a goal on the ground."""

    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.52]))
    planner._current_goal = PoseStamped(position=[1.3, 1.0, 0.0])

    planner._replan_path()

    assert planner.is_goal_reached()


@pytest.fixture
def planner() -> Iterator[GlobalPlanner]:
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    yield planner
    planner.stop()


@pytest.mark.parametrize(
    ("edge", "other_way", "start", "goal", "distance"),
    [
        pytest.param(3, True, 1.0, 1.0, 0.4, id="other-way"),
        pytest.param(3, True, 1.0, 0.2, 0.4, id="goal-by-the-edge"),
        pytest.param(11, True, 0.5, 0.5, 0.4, id="long-other-way"),
        pytest.param(6, True, 0.2, 0.5, 0.4, id="starts-by-the-edge"),
        pytest.param(3, False, 1.0, 1.0, 0.2, id="only-way"),
    ],
)
def test_keeps_off_unseen_floor_where_it_can(
    planner: GlobalPlanner, edge: int, other_way: bool, start: float, goal: float, distance: float
) -> None:
    """Unseen floor can be a drop, and an open edge is the farthest from every obstacle."""
    grid = np.zeros((80, 20 * edge + 20), dtype=np.int8)
    grid[:, 20 * edge :] = CostValues.UNKNOWN
    # A wall that ends 0.5 m from the edge.
    grid[30:50, 15 if other_way else 0 : 20 * edge - 10] = CostValues.OCCUPIED
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(edge - goal, 3.4, 0), Vector3(edge - start, 0.8, 0))

    assert path is not None
    past_the_wall = [edge - pose.x for pose in path.poses if 1.5 <= pose.y < 2.5]
    assert min(past_the_wall) > distance - 0.01


def _add_blind_spot(grid: NDArray[np.int8], row: int, column: int, radius: float) -> None:
    """The lidar doesn't see the floor under the robot, so the way starts on unseen floor."""
    rows, columns = np.indices(grid.shape)
    grid[np.hypot(rows - row, columns - column) < radius] = CostValues.UNKNOWN


@pytest.mark.parametrize(
    ("width", "radius", "start", "distance"),
    [
        pytest.param(10, 0, 70, 0.1, id="all-seen"),
        pytest.param(10, 6, 70, 0.1, id="blind-spot"),
        pytest.param(6, 0, 70, 0.0, id="narrower"),
        pytest.param(6, 10, 70, 0.0, id="narrower-blind-spot"),
        pytest.param(8, 6, 33, 0.0, id="blind-spot-by-the-corner"),
    ],
)
def test_goes_around_the_corner_of_unseen_floor_in_a_narrow_strip(
    planner: GlobalPlanner, width: int, radius: int, start: int, distance: float
) -> None:
    grid = np.full((80, 80), CostValues.OCCUPIED, dtype=np.int8)
    grid[20:, 30 : 30 + width] = CostValues.FREE  # Two strips meet at the corner.
    grid[20 : 20 + width, 30:] = CostValues.FREE
    grid[20 + width :, 30 + width :] = CostValues.UNKNOWN
    _add_blind_spot(grid, start, 34, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    x, y = 1.5 + 0.05 * width, 1 + 0.05 * width  # The corner.
    robot = Vector3(1.725, 0.05 * (start + 0.5), 0)

    path = planner._find_wide_path(Vector3(3.525, 1.225, 0), robot)

    assert path is not None
    on_the_way = [pose for pose in path.poses if pose.y < 3]
    assert all(max(x - pose.x, y - pose.y) > distance for pose in on_the_way)


@pytest.mark.parametrize("radius", [0, 5, 10])
def test_takes_the_detour_around_unseen_floor(planner: GlobalPlanner, radius: int) -> None:
    grid = np.zeros((121, 101), dtype=np.int8)
    grid[:, [8, 92]] = CostValues.OCCUPIED  # Beside walls, a detour costs more.
    grid[120] = CostValues.OCCUPIED
    grid[:100, 44:57] = CostValues.UNKNOWN  # Up to y = 5 m.
    _add_blind_spot(grid, 20, 28, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(3.625, 1.025, 0), Vector3(1.425, 1.025, 0))

    assert path is not None
    across = [pose.y for pose in path.poses if 2.2 <= pose.x < 2.85]
    assert across and min(across) > 5.3


@pytest.mark.parametrize(
    ("width", "radius"),
    [(10, 0), (10, 6), (10, 10), (12, 10)],
    ids=["all-seen", "blind-spot", "narrow-large-blind-spot", "large-blind-spot"],
)
def test_only_crosses_unseen_floor_if_there_is_no_way_around(
    planner: GlobalPlanner, width: int, radius: int
) -> None:
    grid = np.full((100, 2 * width + 20), CostValues.OCCUPIED, dtype=np.int8)
    grid[4:96, 4:-4] = CostValues.FREE  # A gallery around a stairwell of 0.6 m.
    grid[4 + width : 96, 4 + width : 16 + width] = CostValues.UNKNOWN
    stairs = grid == CostValues.UNKNOWN
    middle = 3 + width // 2
    _add_blind_spot(grid, 88, middle, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    start = Vector3(0.05 * (middle + 0.5), 4.425, 0)
    goal = Vector3(0.05 * (grid.shape[1] - middle - 0.5), 4.425, 0)

    path = planner._find_wide_path(goal, start)

    assert path is not None
    assert not any(stairs[round(pose.y / 0.05), round(pose.x / 0.05)] for pose in path.poses)


def test_small_gaps_do_not_push_the_way_to_a_wall(planner: GlobalPlanner) -> None:
    grid = np.zeros((140, 120), dtype=np.int8)
    grid[:2] = CostValues.OCCUPIED
    grid[26:90, 60] = CostValues.OCCUPIED  # A thin wall with a way around both ends.
    grid[102:] = CostValues.UNKNOWN
    grid[[6, 21], 60] = CostValues.UNKNOWN  # Two cells between the lidar's points.
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(4.0, 3.0, 0), Vector3(2.0, 3.0, 0))

    assert path is not None
    assert min(np.hypot(pose.x - 3.0, pose.y - y) for pose in path.poses for y in (1.3, 4.5)) > 0.3


@pytest.mark.parametrize(
    ("strip", "drop", "radius"),
    [(13, 40, 0), (13, 40, 5), (5, 12, 0)],
    ids=["all-seen", "blind-spot", "by-the-edge"],
)
def test_does_not_follow_a_thin_strip_of_unseen_floor(
    planner: GlobalPlanner, strip: int, drop: int, radius: int
) -> None:
    """It's too thin for a drop, but a foot could still get caught in it."""
    grid = np.zeros((40, 130), dtype=np.int8)
    grid[[0, 27]] = CostValues.OCCUPIED  # A hallway, or a gallery that ends at the drop.
    grid[drop:] = CostValues.UNKNOWN
    grid[strip : strip + 2, 35:105] = CostValues.UNKNOWN
    _add_blind_spot(grid, strip, 14, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    y = 0.05 * (strip + 0.5)

    path = planner._find_wide_path(Vector3(5.925, y, 0), Vector3(0.725, y, 0))

    assert path is not None
    cells = [(round(pose.y / 0.05), round(pose.x / 0.05)) for pose in path.poses if pose.x > 1.2]
    assert not any(grid[cell] == CostValues.UNKNOWN for cell in cells)


def _hallways_in_a_ring(width: int = 40) -> NDArray[np.int8]:
    grid = np.zeros((160, 160), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = CostValues.OCCUPIED
    grid[width + 1 : 159 - width, width + 1 : 159 - width] = CostValues.OCCUPIED
    return grid


@pytest.mark.parametrize(
    ("width", "row"),
    [(40, 13), (40, 17), (20, 6)],
    ids=["by-the-wall", "near-the-middle", "narrow-hallway"],
)
def test_goes_past_a_gap_instead_of_all_the_way_around(
    planner: GlobalPlanner, width: int, row: int
) -> None:
    grid = _hallways_in_a_ring(width)
    grid[row : row + 3, 79:82] = CostValues.UNKNOWN
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    y = 0.025 * (width + 1)

    path = planner._find_wide_path(Vector3(5.525, y, 0), Vector3(2.525, y, 0))

    assert path is not None
    assert max(pose.y for pose in path.poses) < 2


def test_goes_around_the_next_corner_as_usual_after_a_gap(planner: GlobalPlanner) -> None:
    closest = []
    for floor in (CostValues.FREE, CostValues.UNKNOWN):
        grid = _hallways_in_a_ring()
        grid[13:16, 79:82] = floor
        planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
        path = planner._find_wide_path(Vector3(6.975, 4.025, 0), Vector3(2.525, 1.025, 0))
        assert path is not None
        closest.append(min(np.hypot(pose.x - 5.925, pose.y - 2.075) for pose in path.poses))
    assert closest[0] == pytest.approx(closest[1], abs=0.05)


@pytest.mark.parametrize("radius", [0, 5], ids=["all-seen", "blind-spot"])
def test_takes_the_door_instead_of_a_long_detour(planner: GlobalPlanner, radius: int) -> None:
    grid = np.zeros((200, 160), dtype=np.int8)
    grid[:120, 80] = CostValues.OCCUPIED  # The way around this wall is 13 m long.
    grid[30:50, 80] = CostValues.FREE
    _add_blind_spot(grid, 40, 40, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(6.025, 2.025, 0), Vector3(2.025, 2.025, 0))

    assert path is not None
    assert max(pose.y for pose in path.poses) < 2.5


def test_unseen_floor_farther_away_does_not_change_the_way(planner: GlobalPlanner) -> None:
    grid = np.zeros((120, 120), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = CostValues.OCCUPIED
    grid[40:44, 20:80] = grid[70:74, 50:119] = CostValues.OCCUPIED
    start, goal = Vector3(1.0, 1.0, 0), Vector3(5.0, 5.0, 0)
    ways = []
    for floor in (CostValues.FREE, CostValues.UNKNOWN):
        grid[100:119, 1:20] = floor
        costmap = OccupancyGrid(grid=grid.copy(), resolution=0.05, origin=Pose())
        planner.handle_global_costmap(costmap)
        path = planner._find_wide_path(goal, start)
        assert path is not None
        ways.append([(pose.x, pose.y) for pose in path.poses])
    assert ways[0] == ways[1]


@pytest.mark.parametrize("radius", [0, 6, 8, 11, 14])
def test_leaves_the_blind_spot_without_crossing_another_opening(
    planner: GlobalPlanner, radius: int
) -> None:
    grid = np.zeros((149, 70), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = CostValues.OCCUPIED
    grid[38:120, 29:41] = CostValues.OCCUPIED  # The way around this is 11 m long.
    grid[1:38, 29:41] = CostValues.UNKNOWN
    opening = grid == CostValues.UNKNOWN
    for column in (6, 21, 46, 61):  # Small gaps make the way around more expensive.
        for row in range(43, 118, 12):
            grid[row : row + 3, column : column + 3] = CostValues.UNKNOWN
    _add_blind_spot(grid, 20, 14, radius)
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(2.775, 1.025, 0), Vector3(0.725, 1.025, 0))

    assert path is not None
    assert not any(opening[round(pose.y / 0.05), round(pose.x / 0.05)] for pose in path.poses)


@pytest.mark.parametrize(
    ("thickness", "gap", "column", "start", "goal"),
    [(2, 24, 34, 32, 67), (6, 13, 42, 40, 59)],
    ids=["a-lot-of-room", "one-cell-of-room"],
)
def test_another_way_keeps_some_room_to_the_wall(
    planner: GlobalPlanner, thickness: int, gap: int, column: int, start: int, goal: int
) -> None:
    """Smoothing cuts corners, so a route that hugs one gets too close."""
    top, bottom = 50 - thickness // 2, 49 + thickness // 2
    grid = np.zeros((100, 80 + gap), dtype=np.int8)
    grid[[0, -1]] = grid[:, 0] = CostValues.OCCUPIED
    grid[top : bottom + 1, :50] = CostValues.OCCUPIED
    grid[:, 50 + gap :] = CostValues.UNKNOWN
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    x = 0.05 * (column + 0.5)

    path = planner._find_wide_path(
        Vector3(x, 0.05 * (goal + 0.5), 0), Vector3(x, 0.05 * (start + 0.5), 0)
    )

    assert path is not None
    cells = [(round(pose.y / 0.05), round(pose.x / 0.05)) for pose in path.poses]
    to_the_wall = [np.hypot(max(top - r, r - bottom, 0), max(c - 49, 0)) for r, c in cells]
    assert min(to_the_wall) > 5


def test_crosses_unseen_floor_where_it_is_narrowest(planner: GlobalPlanner) -> None:
    grid = np.zeros((50, 93), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = CostValues.OCCUPIED
    grid[11:39, 1:-1] = CostValues.UNKNOWN  # 1.4 m from side to side, without a way around.
    grid[11:20, 65:-1] = grid[30:39, 65:-1] = CostValues.FREE  # 0.5 m at the other end.
    planner.handle_global_costmap(OccupancyGrid(grid=grid.copy(), resolution=0.05, origin=Pose()))

    path = planner._find_wide_path(Vector3(0.625, 2.175, 0), Vector3(0.625, 0.325, 0))

    assert path is not None
    cells = [(round(pose.y / 0.05), round(pose.x / 0.05)) for pose in path.poses]
    assert sum(grid[cell] == CostValues.UNKNOWN for cell in cells) < 15


def test_still_finds_a_way_to_unseen_floor(planner: GlobalPlanner) -> None:
    grid = np.zeros((80, 80), dtype=np.int8)
    grid[:, 60:] = CostValues.UNKNOWN
    planner.handle_global_costmap(OccupancyGrid(grid=grid, resolution=0.05, origin=Pose()))
    assert planner._find_wide_path(Vector3(3.5, 2.0, 0), Vector3(1.0, 2.0, 0))


@pytest.fixture
def planner_with_map(planner: GlobalPlanner) -> GlobalPlanner:
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((50, 50), dtype=np.int8),
            resolution=0.1,
            origin=Pose(),
            frame_id="world",
        )
    )
    return planner


@pytest.fixture
def mapped_planner(planner_with_map: GlobalPlanner, mocker: MockerFixture) -> GlobalPlanner:
    # Exercise path planning without starting the local controller thread.
    mocker.patch.object(LocalPlanner, "start_planning")
    return planner_with_map


@pytest.mark.parametrize("distance", [0.0, 0.3], ids=["in_place", "near_goal"])
@pytest.mark.parametrize(
    "robot_degrees, goal_degrees, arrived",
    [(-15, -179, False), (179, -179, True), (-179, 179, True)],
)
def test_replan_near_goal_checks_heading(
    mapped_planner: GlobalPlanner,
    distance: float,
    robot_degrees: float,
    goal_degrees: float,
    arrived: bool,
) -> None:
    planner = mapped_planner
    planner.handle_odom(
        PoseStamped(
            position=[1.0, 1.0, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(robot_degrees))),
        )
    )
    planner.handle_goal_request(
        PoseStamped(
            position=[1.0 + distance, 1.0, 0.0],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(goal_degrees))),
        )
    )
    outcomes: list[bool] = []

    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner._replan_path()

    assert planner.is_goal_reached() == arrived
    assert outcomes == [True] * int(arrived)
    assert planner._replan_limiter.get_attempt() == int(not arrived)


@pytest.mark.parametrize(
    "state, elapsed, attempts, failure",
    [
        ("path_following", 9, 1, None),
        ("initial_rotation", 9, 0, None),
        ("final_rotation", 9, 0, None),
        ("initial_rotation", 31, 0, "GlobalPlanner: initial rotation timed out"),
        ("final_rotation", 31, 0, "GlobalPlanner: final rotation timed out"),
    ],
)
def test_stationary_robot_replans_on_path_and_times_out_during_long_turns(
    mapped_planner: GlobalPlanner,
    mocker: MockerFixture,
    state: PlannerState,
    elapsed: int,
    attempts: int,
    failure: str | None,
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(
        PoseStamped(
            position=[1.0, 1.0, 0.3], orientation=Quaternion.from_euler(Vector3(0, 0, math.pi))
        )
    )
    planner._local_planner._change_state(state)
    # One last odometry sample. The monitor must also catch a frozen heading.
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    clock = mocker.patch.object(global_planner, "time")
    clock.perf_counter.side_effect = count(0, elapsed)
    polls = iter([False, False, True])

    def monitor_tick(timeout: float) -> bool:
        if next(polls):
            planner._stop_planner.set()
        return False

    mocker.patch.object(planner._replan_event, "wait", side_effect=monitor_tick)
    planner._thread_entrypoint()

    assert not planner.is_goal_reached()
    assert not planner.is_goal_cancelled()
    assert planner._replan_limiter.get_attempt() == attempts
    assert planner.get_goal_cancel_reason() == failure
    assert planner.get_state() == (
        NavigationState.FOLLOWING_PATH if failure is None else NavigationState.IDLE
    )


def test_failed_calculation_retires_the_goal(
    planner_with_map: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    mocker.patch.object(planner, "_calculate_path", side_effect=ValueError("invalid map"))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    assert planner.get_state() == NavigationState.IDLE
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: route calculation failed"


def test_cancel_pose_stops_the_current_goal(mapped_planner: GlobalPlanner) -> None:
    mapped_planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    mapped_planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    mapped_planner.handle_goal_request(cancel_goal("map"))
    assert mapped_planner.is_goal_cancelled()
    assert mapped_planner.get_state() == NavigationState.IDLE


def test_first_goal_does_not_log_cancellation_but_explicit_cancel_does(
    mapped_planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    log = mocker.patch.object(global_planner.logger, "info")
    goal = PoseStamped(position=[1.0, 2.0, 0.0])

    planner.handle_goal_request(goal)

    log.assert_any_call("Got new goal", goal=str(goal))
    assert all(call.args != ("Cancelling goal.",) for call in log.call_args_list)

    planner.cancel_goal()

    log.assert_called_with(
        "Cancelling goal.",
        but_will_try_again=False,
        arrived=False,
        reason="GlobalPlanner.cancel_goal: cancellation requested",
        failed=False,
    )


@pytest.mark.parametrize("distance", [0.3, 2.0], ids=["near", "far"])
def test_goal_before_first_costmap_fails_and_can_be_retried(
    planner: GlobalPlanner, mocker: MockerFixture, distance: float
) -> None:
    start_planning = mocker.patch.object(LocalPlanner, "start_planning")
    warning = mocker.patch.object(global_planner.logger, "warning")
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[1.0 + distance, 1.0, 0.3], frame_id="world")
    outcomes: list[bool] = []

    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner.handle_goal_request(goal)

        assert outcomes == [False]
        assert planner.get_state() == NavigationState.IDLE
        assert not planner.is_goal_reached()
        reason = "Missing global costmap: check that lidar data is arriving and mapping is running"
        assert planner.get_goal_cancel_reason() == reason
        warning.assert_called_once_with("Cannot handle goal request.", reason=reason)
        start_planning.assert_not_called()
        # The failed goal must be cleared, not left pending until a map arrives.
        planner.cancel_goal()
        assert outcomes == [False]

        planner.handle_global_costmap(
            OccupancyGrid(
                grid=np.zeros((50, 50), dtype=np.int8),
                resolution=0.1,
                origin=Pose(),
                frame_id="world",
            )
        )
        start_planning.assert_not_called()

        planner.handle_goal_request(goal)

        assert planner.get_goal_cancel_reason() is None
        start_planning.assert_called_once()
        path = start_planning.call_args.args[0]
        assert path.poses[-1].x == pytest.approx(goal.x)
        assert path.poses[-1].y == pytest.approx(goal.y)
        assert outcomes == [False]


@pytest.mark.parametrize(
    "boundary, reason",
    [
        ("_find_safe_goal", "GlobalPlanner: no safe goal found"),
        ("_find_wide_path", "GlobalPlanner: no path found to the goal"),
    ],
)
def test_path_failure_keeps_reason_after_repeated_stop(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, boundary: str, reason: str
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    mocker.patch.object(planner, boundary, return_value=None)
    log = mocker.spy(global_planner.logger, "info")

    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner.cancel_goal(reason="Later external stop")

    assert planner.get_state() == NavigationState.IDLE
    assert not planner.is_goal_reached()
    assert not planner.is_goal_cancelled()
    assert planner.get_goal_cancel_reason() == reason
    log.assert_any_call(
        "Cancelling goal.", but_will_try_again=False, arrived=False, reason=reason, failed=True
    )


@pytest.mark.parametrize("failed", [False, True])
def test_overlapping_stop_preserves_first_outcome(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, failed: bool
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner._local_planner._change_state("path_following")
    outcomes: list[bool] = []
    log = mocker.spy(global_planner.logger, "info")

    # A second stop arrives while the first is notifying path subscribers.
    with (
        planner.path.pipe(ops.take(1)).subscribe(
            lambda _: planner.cancel_goal(reason="Later external stop")
        ),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
    ):
        planner.cancel_goal(reason="Original reason", failed=failed)

    assert planner.get_goal_cancel_reason() == "Original reason"
    assert planner.is_goal_cancelled() == (not failed)
    assert outcomes == [False]
    assert planner.get_state() == NavigationState.IDLE
    log.assert_any_call(
        "Cancelling goal.",
        but_will_try_again=False,
        arrived=False,
        reason="Original reason",
        failed=failed,
    )
    assert sum(call.args == ("Cancelling goal.",) for call in log.call_args_list) == 1


def test_repeated_stop_halts_active_controller_without_replacing_outcome(
    mapped_planner: GlobalPlanner,
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    outcomes: list[bool] = []
    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner.cancel_goal(reason="Original stop")
        planner._local_planner._change_state("path_following")
        planner.cancel_goal(reason="Later stop")

    assert planner.get_state() == NavigationState.IDLE
    assert planner.get_goal_cancel_reason() == "Original stop"
    assert outcomes == [False]


@pytest.mark.parametrize("resubmit", [False, True])
@pytest.mark.parametrize("route_found", [False, True])
def test_stop_during_route_search_discards_its_result(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, resubmit: bool, route_found: bool
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    searching, resume = Event(), Event()
    find_path = planner._find_wide_path
    start = mocker.patch.object(planner._local_planner, "start_planning")

    def search(target: Vector3, position: Vector3) -> Path | None:
        if not searching.is_set():
            searching.set()
            assert resume.wait(timeout=5)
            if not route_found:
                return None
        return find_path(target, position)

    def has_poses(path: Path) -> bool:
        return bool(path.poses)

    mocker.patch.object(planner, "_find_wide_path", side_effect=search)
    paths: list[Path] = []
    outcomes: list[bool] = []
    with (
        planner.path.pipe(ops.filter(has_poses)).subscribe(paths.append),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        request = worker.submit(planner.handle_goal_request, goal)
        try:
            assert searching.wait(timeout=5)
            planner.cancel_goal(reason="Operator stop")
            if resubmit:
                planner.handle_goal_request(goal)
        finally:
            resume.set()
        request.result(timeout=5)

    assert start.call_count == len(paths) == int(resubmit)
    assert planner.get_goal_cancel_reason() == (None if resubmit else "Operator stop")
    assert outcomes == [False]


@pytest.fixture
def odometry_clock(mocker: MockerFixture) -> MagicMock:
    # Advance pose age explicitly so a busy test runner cannot trigger the watchdog.
    clock = mocker.patch("dimos.navigation.go2.replanning_a_star.local_planner.time", wraps=time)
    mocker.patch.object(global_planner, "time", clock)
    clock.monotonic.return_value = 0.0
    return clock


def test_silent_odometry_stops_the_robot_and_fails_the_goal(
    planner_with_map: GlobalPlanner, odometry_clock: MagicMock
) -> None:
    """Odometry stops when the worker of the connection module dies. The planner
    must not keep driving toward a pose that it never sees itself reach."""

    planner = planner_with_map
    pose = PoseStamped(position=[1.0, 1.0, 0.3])
    twists: list[Twist] = []
    outcomes: list[bool] = []
    planner.start()

    with (
        planner.cmd_vel.subscribe(twists.append),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
    ):
        planner.handle_odom(pose)
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        wait_until(lambda: twists[-1].linear.x > 0.0, timeout=5.0, interval=0.01)
        odometry_clock.monotonic.return_value = planner._local_planner._max_odom_age + 0.01
        wait_until(lambda: twists[-1].is_zero(), timeout=5.0, interval=0.01)
        wait_until(lambda: outcomes == [False], timeout=5.0, interval=0.01)

    assert twists[-1].is_zero()
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"
    assert not planner.is_goal_cancelled()
    assert planner._replan_limiter.get_attempt() == 0
    assert planner.get_state() == NavigationState.IDLE


@pytest.mark.usefixtures("odometry_clock")
def test_a_blocked_velocity_subscriber_does_not_prevent_cancellation(
    planner_with_map: GlobalPlanner,
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    publishing, resume = Event(), Event()
    commands: list[Twist] = []
    cancelled: list[bool] = []

    def observe(twist: Twist) -> None:
        if not twist.is_zero():
            publishing.set()
            assert resume.wait(timeout=10.0)
            cancelled.append(planner.is_goal_cancelled())

    with (
        planner.cmd_vel.subscribe(observe),
        planner.cmd_vel.subscribe(commands.append),
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        controller = planner._local_planner._thread
        assert controller is not None
        try:
            assert publishing.wait(timeout=5.0)
            commands.clear()
            pool.submit(planner.cancel_goal).result(timeout=5.0)
            assert commands and commands[-1].is_zero()
        finally:
            resume.set()
        controller.join(timeout=5.0)
        assert not controller.is_alive()
        assert cancelled == [True]
        assert all(twist.is_zero() for twist in commands)


def test_a_delayed_callback_cannot_replace_newer_odometry(
    planner: GlobalPlanner, odometry_clock: MagicMock
) -> None:
    received = Event()
    fresh = PoseStamped(position=[2.0, 0.0, 0.0])

    def timestamp() -> float:
        if received.is_set():
            return 2.0
        received.set()
        return 0.0

    odometry_clock.monotonic.side_effect = timestamp
    with ThreadPoolExecutor(max_workers=1) as worker:
        with planner._lock:
            older = worker.submit(planner.handle_odom, PoseStamped())
            assert received.wait(timeout=5.0)
            planner.handle_odom(fresh)
        older.result(timeout=5.0)

    assert planner._current_odom is fresh
    assert planner._local_planner._current_odom is fresh
    assert not planner._local_planner._odometry_lost()
    assert planner._position_tracker.is_stuck()


def test_odometry_ages_while_waiting_for_a_velocity_send(
    planner: GlobalPlanner, odometry_clock: MagicMock
) -> None:
    received = Event()
    now = 0.0

    def timestamp() -> float:
        sample_time = now
        received.set()
        return sample_time

    odometry_clock.monotonic.side_effect = timestamp
    with ThreadPoolExecutor(max_workers=1) as worker:
        with planner._lock:
            delivery = worker.submit(planner.handle_odom, PoseStamped())
            assert received.wait(timeout=5.0)
            now = planner._local_planner._max_odom_age + 1.0
        delivery.result(timeout=5.0)
    assert planner._local_planner._odometry_lost()


@pytest.mark.usefixtures("odometry_clock")
def test_goal_remains_active_while_replanning(planner_with_map: GlobalPlanner) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    commands: list[Twist] = []
    stopping, resume = Event(), Event()

    def hold_stop(command: Twist) -> None:
        if command.is_zero() and not stopping.is_set():
            stopping.set()
            assert resume.wait(10)

    with planner.cmd_vel.subscribe(commands.append), ThreadPoolExecutor(max_workers=1) as pool:
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        wait_until(lambda: bool(commands) and commands[-1].linear.x > 0.0, timeout=5)
        with planner.cmd_vel.subscribe(hold_stop):
            retry = pool.submit(planner._replan_path)
            try:
                assert stopping.wait(5)
                assert planner.get_state() == NavigationState.FOLLOWING_PATH
                assert not planner.is_goal_cancelled()
            finally:
                resume.set()
            retry.result(timeout=5)
        wait_until(lambda: commands[-1].linear.x > 0.0, timeout=5)


@pytest.mark.usefixtures("odometry_clock")
def test_goal_status_is_available_while_a_velocity_send_is_blocked(
    planner_with_map: GlobalPlanner,
) -> None:
    planner = planner_with_map
    sending, resume = Event(), Event()

    def publish(twist: Twist) -> None:
        if not twist.is_zero():
            sending.set()
            assert resume.wait(timeout=10.0)

    def status() -> tuple[bool, bool, str | None, NavigationState]:
        return (
            planner.is_goal_reached(),
            planner.is_goal_cancelled(),
            planner.get_goal_cancel_reason(),
            planner.get_state(),
        )

    with planner.cmd_vel.subscribe(publish), ThreadPoolExecutor(max_workers=1) as reader:
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        try:
            assert sending.wait(timeout=5.0)
            assert reader.submit(status).result(timeout=5.0) == (
                False,
                False,
                None,
                NavigationState.FOLLOWING_PATH,
            )
        finally:
            resume.set()


def test_arrival_stays_active_until_the_final_stop_returns(
    planner_with_map: GlobalPlanner, odometry_clock: MagicMock
) -> None:
    planner = planner_with_map
    sending, resume = Event(), Event()
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    driving = Event()

    def publish(twist: Twist) -> None:
        if not twist.is_zero():
            driving.set()
        elif driving.is_set():
            sending.set()
            assert resume.wait(timeout=10.0)

    with planner.cmd_vel.subscribe(publish):
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(goal)
        try:
            assert driving.wait(timeout=5.0)
            planner.handle_odom(goal)
            assert sending.wait(timeout=5.0)
            odometry_clock.monotonic.return_value = planner._local_planner._max_odom_age + 1.0
            assert not planner.is_goal_reached()
            assert planner.get_state() == NavigationState.FOLLOWING_PATH
            planner.start()
        finally:
            resume.set()
        wait_until(
            lambda: planner.is_goal_reached() and planner.get_state() == NavigationState.IDLE,
            timeout=5.0,
        )


def test_odometry_expires_during_the_obstacle_check(
    planner_with_map: GlobalPlanner, mocker: MockerFixture, odometry_clock: MagicMock
) -> None:
    planner = planner_with_map

    def check_path() -> bool:
        odometry_clock.monotonic.return_value = planner._local_planner._max_odom_age + 0.1
        return False

    mocker.patch.object(PathClearance, "is_obstacle_ahead", side_effect=check_path)
    twists: list[Twist] = []
    outcomes: list[bool] = []
    planner.start()
    with (
        planner.cmd_vel.subscribe(twists.append),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
    ):
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        wait_until(lambda: outcomes == [False], timeout=5.0)

    assert twists and all(twist.is_zero() for twist in twists)
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"


def test_a_failed_stop_publish_still_reports_the_goal_outcome(
    planner_with_map: GlobalPlanner,
) -> None:
    planner = planner_with_map
    driving, failed = Event(), Event()
    outcomes: list[bool] = []

    def publish(twist: Twist) -> None:
        if not twist.is_zero():
            driving.set()
        elif driving.is_set():
            failed.set()
            raise OSError("velocity transport is down")

    planner._local_planner._max_odom_age = 30.0
    planner.start()
    with (
        planner.cmd_vel.subscribe(publish),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
    ):
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        assert driving.wait(timeout=5.0)
        planner._local_planner._max_odom_age = 0.0
        assert failed.wait(timeout=5.0)
        wait_until(lambda: outcomes == [False], timeout=5.0)

    assert planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"
    assert planner.get_state() == NavigationState.IDLE


@pytest.mark.parametrize("replanning", [True, False])
def test_an_odometry_stop_wins_over_a_stuck_check(
    planner_with_map: GlobalPlanner,
    odometry_clock: MagicMock,
    mocker: MockerFixture,
    replanning: bool,
) -> None:
    planner = planner_with_map
    mocker.patch("dimos.navigation.go2.replanning_a_star.local_planner.Thread")
    planner.set_replanning_enabled(replanning)
    pose = PoseStamped(position=[1.0, 1.0, 0.3])
    planner.handle_odom(pose)
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    local = planner._local_planner
    local._change_state("path_following")
    planner.handle_odom(pose)
    odometry_clock.perf_counter.side_effect = count(0, 10)
    ticks = count()

    def stop_during_stuck_check() -> bool:
        # The monitor already saw path_following. The controller stops and a
        # fresh pose arrives before the monitor can commit its replan.
        odometry_clock.monotonic.return_value = 2.0
        local._thread_entrypoint(planner._plan_id, local._stop_planning_event)
        planner.handle_odom(pose)
        return True

    def monitor_tick(timeout: float) -> bool:
        if next(ticks) == 3:
            planner._stop_planner.set()
        return planner._replan_event.is_set()

    check = mocker.patch.object(
        planner._position_tracker, "is_stuck", side_effect=stop_during_stuck_check
    )
    mocker.patch.object(planner._replan_event, "wait", side_effect=monitor_tick)
    with local.stopped_navigating.subscribe(planner._on_stopped_navigating):
        planner._thread_entrypoint()

    check.assert_called_once_with()
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"
    assert planner.get_state() == NavigationState.IDLE


def test_a_delayed_odometry_stop_does_not_cancel_a_replacement_goal(
    planner_with_map: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    pose = PoseStamped(position=[1.0, 1.0, 0.3])
    planner.handle_odom(pose)
    planner._local_planner._max_odom_age = 0.0
    handled = Event()
    handle = planner._handle_stop_message
    paths: list[Path] = []
    outcomes: list[bool] = []
    twists: list[Twist] = []

    def replace_before_handling(plan_id: int, message: StopMessage) -> None:
        planner._local_planner._max_odom_age = 30.0
        planner.handle_odom(pose)
        planner.handle_goal_request(PoseStamped(position=[4.0, 1.0, 0.3]))
        handle(plan_id, message)
        handled.set()

    mocker.patch.object(planner, "_handle_stop_message", side_effect=replace_before_handling)
    planner.start()
    with (
        planner.path.subscribe(paths.append),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
        planner.cmd_vel.subscribe(twists.append),
    ):
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        assert handled.wait(timeout=5.0)
        assert outcomes == []
        assert planner.get_goal_cancel_reason() is None
        assert paths[-1].poses[-1].x == pytest.approx(4.0)
        wait_until(lambda: twists[-1].linear.x > 0.0, timeout=5.0)


def test_an_exiting_controller_cannot_clear_the_replacement_path(
    planner_with_map: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner._local_planner._max_odom_age = 30.0
    checking, resume = Event(), Event()

    def check_path() -> bool:
        if not checking.is_set():
            checking.set()
            assert resume.wait(timeout=5.0)
        return False

    mocker.patch.object(PathClearance, "is_obstacle_ahead", side_effect=check_path)
    twists: list[Twist] = []
    with planner.cmd_vel.subscribe(twists.append):
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        previous = planner._local_planner._thread
        assert previous is not None
        try:
            assert checking.wait(timeout=5.0)
            planner.handle_goal_request(PoseStamped(position=[4.0, 1.0, 0.3]))
            wait_until(lambda: twists[-1].linear.x > 0.0, timeout=5.0)
        finally:
            resume.set()
        previous.join(timeout=5.0)
        assert not previous.is_alive()
        assert planner.get_state() == NavigationState.FOLLOWING_PATH
        assert twists[-1].linear.x > 0.0


@pytest.mark.usefixtures("odometry_clock")
def test_cancellation_inside_a_velocity_callback_stops_later_subscribers(
    planner_with_map: GlobalPlanner,
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    commands: list[Twist] = []
    cancelled = Event()

    def cancel(twist: Twist) -> None:
        if not twist.is_zero():
            planner.cancel_goal()
            cancelled.set()

    with planner.cmd_vel.subscribe(cancel), planner.cmd_vel.subscribe(commands.append):
        with planner._lock:
            planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
            controller = planner._local_planner._thread
        assert controller is not None
        assert cancelled.wait(timeout=5.0)
        controller.join(timeout=5.0)
        assert not controller.is_alive()
        assert commands[-1].is_zero()


def test_monitor_reports_arrival_only_after_stopping(mapped_planner: GlobalPlanner) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner._local_planner._change_state("path_following")
    statuses: list[tuple[bool, NavigationState]] = []
    with planner.cmd_vel.subscribe(
        lambda _: statuses.append((planner.is_goal_reached(), planner.get_state()))
    ):
        planner.cancel_goal(arrived=True)
    assert statuses == [(False, NavigationState.FOLLOWING_PATH)]
    assert planner.is_goal_reached()
    assert planner.get_state() == NavigationState.IDLE


@pytest.mark.usefixtures("odometry_clock")
def test_cancellation_repeats_a_stop_if_the_first_zero_is_dropped(
    planner_with_map: GlobalPlanner,
) -> None:
    planner = planner_with_map
    driving, dropped = Event(), Event()
    received: list[Twist] = []

    def deliver(command: Twist) -> None:
        if command.is_zero() and driving.is_set() and not dropped.is_set():
            dropped.set()
            return
        received.append(command)
        if not command.is_zero():
            driving.set()

    with planner.cmd_vel.subscribe(deliver):
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        assert driving.wait(5)
        planner.cancel_goal()
        assert dropped.is_set()
        assert received[-1].is_zero()


@pytest.mark.parametrize("between_sends", [False, True])
def test_a_stalled_drive_expires_without_failing_a_goal_with_fresh_odometry(
    planner_with_map: GlobalPlanner,
    odometry_clock: MagicMock,
    monkeypatch: pytest.MonkeyPatch,
    between_sends: bool,
) -> None:
    planner = planner_with_map
    sending, resume = Event(), Event()
    commands: list[Twist] = []

    def pause(command: Twist) -> None:
        if not between_sends and not command.is_zero() and not sending.is_set():
            sending.set()
            assert resume.wait(10)

    def costmap_callback(grid: OccupancyGrid) -> None:
        if between_sends and commands and not commands[-1].is_zero() and not sending.is_set():
            sending.set()
            assert resume.wait(10)

    monkeypatch.setenv("DEBUG_NAVIGATION", "1")
    monkeypatch.setattr(planner._local_planner, "_navigation_costmap_interval", 0.0)
    planner.start()
    pose = PoseStamped(position=[1.0, 1.0, 0.3])
    with (
        planner.cmd_vel.subscribe(pause),
        planner.cmd_vel.subscribe(commands.append),
        planner.navigation_costmap.subscribe(costmap_callback),
    ):
        planner.handle_odom(pose)
        limit = planner._local_planner._max_odom_age
        # The pose is still usable but has only a tenth of its lifetime left.
        odometry_clock.monotonic.return_value = 0.9 * limit
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        try:
            assert sending.wait(5)
            commands.clear()
            with planner._lock:
                odometry_clock.monotonic.return_value = (2.0 if between_sends else 1.1) * limit
                planner.handle_odom(pose)
            wait_until(lambda: bool(commands), timeout=5)
            assert commands[-1].is_zero()
            assert planner.get_goal_cancel_reason() is None
            assert planner.get_state() == NavigationState.FOLLOWING_PATH
        finally:
            resume.set()
        wait_until(lambda: commands[-1].linear.x > 0.0, timeout=5)


@pytest.mark.parametrize("expire", [True, False])
def test_a_drive_still_encoding_when_cancelled_cannot_follow_the_stop(
    planner_with_map: GlobalPlanner, mocker: MockerFixture, odometry_clock: MagicMock, expire: bool
) -> None:
    module = ReplanningAStarPlanner()
    planner = module._planner = planner_with_map
    pool = mocker.Mock()
    put = pool.acquire.return_value.declare_publisher.return_value.put
    module.nav_cmd_vel.transport = ZenohTransport("nav_cmd_vel", Twist, session_pool=pool)
    encoding, resume = Event(), Event()
    encode = Twist.lcm_encode

    def pause(command: Twist) -> bytes:
        if not command.is_zero():
            encoding.set()
            assert resume.wait(timeout=10.0)
        return encode(command)

    mocker.patch.object(Twist, "lcm_encode", autospec=True, side_effect=pause)
    try:
        for stream in module.inputs.values():
            stream.transport = mocker.Mock()
        module.start()
        planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        controller = planner._local_planner._thread
        assert controller is not None
        try:
            assert encoding.wait(timeout=5.0)
            put.reset_mock()
            if expire:
                odometry_clock.monotonic.return_value = planner._local_planner._max_odom_age + 1.0
                wait_until(lambda: planner.get_goal_cancel_reason() is not None, timeout=5.0)
                assert (
                    planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"
                )
            else:
                planner.cancel_goal()
            assert put.called
        finally:
            resume.set()
        controller.join(timeout=5.0)
        assert not controller.is_alive()
        assert all(Twist.lcm_decode(call.args[0]).is_zero() for call in put.call_args_list)
    finally:
        resume.set()
        module.stop()


@pytest.mark.usefixtures("odometry_clock")
def test_a_replacement_from_the_stop_callback_starts_only_one_controller(
    planner_with_map: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    thread = mocker.patch("dimos.navigation.go2.replanning_a_star.local_planner.Thread")
    stops: list[Twist] = []

    def replace(command: Twist) -> None:
        if command.is_zero():
            stops.append(command)
            if len(stops) == 1:
                planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]))

    with planner.cmd_vel.subscribe(replace):
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    assert len(stops) == 2
    thread.return_value.start.assert_called_once()
    path = planner._local_planner._path
    assert path is not None and path.poses[-1].y == pytest.approx(3.0)
