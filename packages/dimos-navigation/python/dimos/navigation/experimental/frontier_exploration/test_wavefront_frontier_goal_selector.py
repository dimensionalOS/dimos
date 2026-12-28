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

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from itertools import combinations, count, cycle
import math
from threading import Event, current_thread
from typing import Any
from unittest.mock import MagicMock, patch

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.agents.mcp.tool_stream import TOOL_STREAM_STOPPED_METHOD
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.experimental.frontier_exploration import (
    wavefront_frontier_goal_selector as wf,
)
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.spec import cancel_goal
from dimos.protocol.rpc.spec import RPCSpec


class MockRPC(MagicMock, RPCSpec):
    """Keep RPC local to the test."""


Rig = tuple[wf.WavefrontFrontierExplorer, list[PoseStamped], MagicMock]


def is_cancel(goal: PoseStamped) -> bool:
    return all(math.isnan(v) for v in (goal.x, goal.y, goal.z))


@pytest.fixture
def rig(mocker: MockerFixture) -> Iterator[Rig]:
    explorer = wf.WavefrontFrontierExplorer(rpc_transport=MockRPC)
    goals: list[PoseStamped] = []
    explorer.goal_request.subscribe(goals.append)
    frames = mocker.patch("dimos.agents.mcp.tool_stream.make_transport").return_value.publish
    explorer.latest_costmap = OccupancyGrid(grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1)
    explorer.latest_odometry = PoseStamped()
    try:
        yield explorer, goals, frames
    finally:
        explorer.stop()
        explorer.goal_reached_event.set()
        if worker := explorer.exploration_thread:
            worker.join(timeout=5)
            assert not worker.is_alive()


@pytest.mark.parametrize("phase", ["goal-wait", "search", "subscriber"])
def test_direct_stop_cancels_at_once_and_releases_movement(
    rig: Rig, mocker: MockerFixture, phase: str
) -> None:
    explorer, goals, frames = rig
    busy, cancelled = Event(), Event()
    publish = mocker.spy(explorer.goal_request, "publish")
    states: list[bool] = []

    def select(*args: object) -> Vector3:
        if phase == "search":
            busy.set()
            cancelled.wait(5)
        return Vector3(1, 1, 0)

    def receive(goal: PoseStamped) -> None:
        if is_cancel(goal):
            cancelled.set()
        elif phase == "subscriber":
            check = publish.call_args.kwargs.get("cancelled", lambda: False)
            states.append(check())
            busy.set()
            cancelled.wait(5)
            states.append(check())
        else:
            busy.set()

    explorer.goal_request.subscribe(receive)
    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    explorer.begin_exploration()
    with ThreadPoolExecutor(1) as pool:
        try:
            assert busy.wait(2)
            assert pool.submit(explorer.stop_exploration).result(timeout=1)
        finally:
            cancelled.set()
    if phase == "subscriber":
        assert states == [False, True]
    *before, cancel = goals
    assert is_cancel(cancel) and [goal.x for goal in before] == ([] if phase == "search" else [1])
    cancel_guard = publish.call_args.kwargs.get("cancelled")
    assert callable(cancel_guard) and cancel_guard() is False
    assert frames.call_args.args[0]["method"] == TOOL_STREAM_STOPPED_METHOD


@pytest.mark.parametrize("phase", ["after-restart", "during-restart"])
def test_old_search_cannot_end_restarted_exploration(
    rig: Rig, mocker: MockerFixture, phase: str
) -> None:
    explorer, goals, frames = rig
    searching, resume, waiting = Event(), Event(), Event()
    replacement_sent = Event()

    def receive(goal: PoseStamped) -> None:
        if goal.x == 2:
            replacement_sent.set()

    def select(*args: object) -> Vector3:
        if searching.is_set():
            return Vector3(2, 2, 0)
        searching.set()
        resume.wait(5)
        return Vector3(1, 1, 0)

    explorer.goal_request.subscribe(receive)
    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    explorer.begin_exploration()
    old = explorer.exploration_thread
    assert old is not None
    try:
        assert searching.wait(2)
        assert "cancelled" in explorer.end_exploration()
        assert old.is_alive() and is_cancel(goals[-1])
        frames.assert_called_once()
        frames.reset_mock()
        if phase != "after-restart":
            lock, explore = explorer._goal_lock, explorer.explore

            def acquire() -> None:
                if not lock.acquire(blocking=False):
                    if current_thread() is old:
                        waiting.set()
                    assert lock.acquire(timeout=5)

            def restart() -> bool:
                # The old loop must contend with the restart before its replacement starts.
                resume.set()
                assert waiting.wait(2)
                return explore()

            observed = mocker.patch.object(explorer, "_goal_lock")
            observed.__enter__.side_effect = acquire
            observed.__exit__.side_effect = lock.__exit__
            mocker.patch.object(explorer, "explore", side_effect=restart)
        explorer.begin_exploration()
    finally:
        resume.set()
        old.join(timeout=5)
    assert not old.is_alive() and explorer.is_exploration_active()
    assert replacement_sent.wait(2)
    assert [goal.x for goal in goals[1:]] == [2]
    frames.assert_not_called()
    explorer.end_exploration()
    frames.assert_called_once()


def test_restart_before_end_returns_keeps_movement_hold(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, frames = rig
    mocker.patch.object(explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    explorer.begin_exploration()
    stop = explorer.stop_exploration

    def stop_and_restart() -> bool:
        stopped = stop()
        frames.assert_called_once()
        frames.reset_mock()
        explorer.begin_exploration()
        return stopped

    with patch.object(explorer, "stop_exploration", stop_and_restart):
        explorer.end_exploration()
    assert explorer.is_exploration_active()
    frames.assert_not_called()
    explorer.end_exploration()
    frames.assert_called_once()


def test_stop_before_first_position_sends_nothing(rig: Rig) -> None:
    explorer, goals, _ = rig
    explorer.latest_odometry = None
    assert explorer.explore()
    assert explorer.stop_exploration()
    assert not goals


def seen(columns: int) -> OccupancyGrid:
    """Four by four meters, of which the robot has seen a strip on the left."""
    costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    costmap.grid[:, :columns] = 0
    return costmap


def two_rooms(doorway: int, floor: int = 0) -> OccupancyGrid:
    """The robot stands in the left room, and the right one is half seen. 5 cm per cell."""
    costmap = OccupancyGrid(width=61, height=41, resolution=0.05)
    costmap.grid[:, :40] = 0
    costmap.grid[:, 20] = 100
    costmap.grid[20 - doorway // 2 : 21 + doorway // 2, 20] = floor
    return costmap


@pytest.mark.parametrize(
    ("doorway", "floor", "passable"),
    [(7, 0, False), (9, 0, True), (13, 40, True), (13, 50, False), (13, -1, False)],
    ids=["35 cm", "45 cm", "low sill", "high sill", "unseen, maybe a drop"],
)
def test_goal_is_behind_a_door_only_if_the_robot_gets_through(
    rig: Rig, doorway: int, floor: int, passable: bool
) -> None:
    explorer, _, _ = rig
    goals = explorer.detect_frontiers(Vector3(0.5, 1.0, 0), two_rooms(doorway, floor))
    assert any(goal.x > 1 for goal in goals) == passable


def test_search_takes_diagonal_steps_like_the_planner(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=61, height=41, resolution=0.05)
    costmap.grid[:, :45] = 0
    costmap.grid[:15, 20] = 100
    costmap.grid[20:, 26] = 100
    assert explorer.detect_frontiers(Vector3(0.4, 1, 0), costmap)


@pytest.mark.parametrize(
    ("x", "cell"), [(0.5, -1), (0.5, 100), (-3, 0)], ids=["blind-spot", "blocked", "off-the-map"]
)
def test_search_starts_from_the_nearest_floor(rig: Rig, x: float, cell: int) -> None:
    explorer, _, _ = rig
    costmap = two_rooms(doorway=13)
    costmap.grid[13:28, 3:16] = cell
    assert explorer.detect_frontiers(Vector3(x, 1.0, 0), costmap)


@pytest.mark.parametrize(
    ("room", "x", "chamber"),
    [(0, 1.2, 0), (100, 1.8, 0), (0, 1.2, 3)],
    ids=["from-a-room", "from-inside", "chamber-at-the-end"],
)
def test_gets_to_the_end_of_a_narrow_passage(rig: Rig, room: int, x: float, chamber: int) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=80, height=60, resolution=0.05)
    costmap.grid[:, :30] = room
    costmap.grid[:, 30:60] = 100
    costmap.grid[25:36, 30:60] = 0  # 55 cm wide, too narrow to turn.
    costmap.grid[25 - chamber : 36 + chamber, 50:60] = 0
    robot = Vector3(x, 1.5, 0)
    explorer._record_drive(robot, True, costmap)
    goal = explorer.get_exploration_goal(robot, costmap)
    assert goal is not None and goal.x > 2.5


@pytest.mark.parametrize("flipped", [False, True], ids=["ahead", "sideways"])
@pytest.mark.parametrize(
    ("patches", "distance"),
    [
        pytest.param([], 0.625, id="open-floor"),
        pytest.param([(np.s_[4::16, 36:58:16], -1)], 0.775, id="some-gaps"),
        pytest.param([(np.s_[4::8, 36:58:8], -1)], 1.825, id="many-gaps"),
        pytest.param([(np.s_[1::7, 1:60:7], 40)], 0.625, id="raised-spots"),
        pytest.param([(np.s_[:, 40:59], 40)], 0.625, id="raised-floor"),
        pytest.param([(np.s_[20:, 57:60], 40), (np.s_[:16, 30:50], 100)], 0.625, id="raised-edge"),
        pytest.param([(np.s_[20:60, 40:50], 100)], 0.625, id="cabinet-by-the-edge"),
        pytest.param([(np.s_[20:60, 36:46], 100)], 0.625, id="cabinet-farther-back"),
        pytest.param(
            [(np.s_[10:35, 40:50], 100), (np.s_[45:70, 40:50], 100)], 0.425, id="between-cabinets"
        ),
        pytest.param(
            [(np.s_[:25, 40:50], 100), (np.s_[55:, 40:50], 100)], 0.625, id="wide-between-cabinets"
        ),
        pytest.param(  # The lidar sees the walls less far than the floor.
            [
                (np.s_[:34, 40:57], 100),
                (np.s_[45:, 40:57], 100),
                (np.s_[:34, 57:], -1),
                (np.s_[45:, 57:], -1),
            ],
            0.425,
            id="narrow-passage",
        ),
    ],
)
def test_distance_from_an_open_edge(
    rig: Rig, patches: list[tuple[Any, int]], distance: float, flipped: bool
) -> None:
    """Unseen floor can be a drop."""
    explorer, _, _ = rig
    grid = np.full((80, 100), -1, dtype=np.int8)
    grid[:, :60] = 0  # The edge is at 3 m.
    for cells, cost in patches:
        grid[cells] = cost
    costmap = OccupancyGrid(grid=grid.T.copy() if flipped else grid, resolution=0.05)
    robot = Vector3(2, 0.5, 0) if flipped else Vector3(0.5, 2, 0)
    closest = 0.0
    for _ in range(30):  # Also after a visit to every place along it.
        for goal in explorer.detect_frontiers(robot, costmap):
            explorer.mark_explored_goal(goal)
            closest = max(closest, goal.y if flipped else goal.x)
    assert 3 - closest == pytest.approx(distance)


def test_starts_from_all_the_floor_around_a_blind_spot(rig: Rig) -> None:
    """The nearest floor can be a tiny pocket."""
    explorer, _, _ = rig
    grid = np.full((100, 100), -1, dtype=np.int8)
    grid[10:90, 10:90] = 0
    rows, columns = np.indices(grid.shape)
    grid[np.hypot(rows - 50, columns - 50) < 9.5] = -1
    grid[50, 58] = 0
    assert explorer.detect_frontiers(
        Vector3(2.5, 2.5, 0), OccupancyGrid(grid=grid, resolution=0.05)
    )


def test_does_not_start_from_the_floor_across_a_drop(rig: Rig) -> None:
    explorer, _, _ = rig
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = 100
    grid[:, 50:56] = -1
    goals = explorer.detect_frontiers(
        Vector3(2.3, 2.5, 0), OccupancyGrid(grid=grid, resolution=0.05)
    )
    assert all(goal.x < 2.5 for goal in goals)


def test_no_goal_when_unseen_floor_is_close_everywhere(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=100, height=100, resolution=0.05)
    costmap.grid[10:90, 10:90] = 0
    costmap.grid[15:90:10, 15:90:10] = -1
    assert explorer.detect_frontiers(Vector3(2.5, 2.5, 0), costmap) == []


@pytest.mark.parametrize("flipped", [False, True], ids=["ahead", "sideways"])
def test_a_passage_is_between_two_obstacles(flipped: bool) -> None:
    blocked = np.zeros((20, 20), dtype=np.bool_)
    blocked[5:15, [2, 7, 17]] = True
    passage = np.zeros_like(blocked)
    passage[5:15, 3:7] = True  # The other gap is too wide.
    if flipped:
        blocked, passage = blocked.T, passage.T
    found = wf.WavefrontFrontierExplorer._find_passages(blocked, width=6)
    assert np.array_equal(found, passage)


def test_small_blind_spot_is_not_worth_a_trip(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(grid=np.zeros((160, 160), dtype=np.int8), resolution=0.05)
    costmap.grid[140:150, 140:150] = -1
    assert explorer.get_exploration_goal(Vector3(1, 1, 0), costmap) is None
    costmap.grid[100:, 100:] = -1  # A room.
    assert explorer.get_exploration_goal(Vector3(1, 1, 0), costmap) is not None


def test_other_places_come_before_a_second_try(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = seen(19)
    costmap.grid[:, 19] = 100
    costmap.grid[5:12, 19] = 0
    costmap.grid[29:36, 19] = 0
    robot = Vector3(1, 2, 0)
    doors = []
    for _ in range(4):
        goal = explorer.get_exploration_goal(robot, costmap)
        assert goal is not None
        doors.append(goal.y > 2)
        explorer._record_drive(goal, False, costmap)
        explorer._record_drive(Vector3(0.3, 2, 0), True, costmap)  # Doesn't change the order.
    assert doors[0] != doors[1] and doors[2] != doors[3]


def test_long_frontier_is_seen_from_several_places(rig: Rig) -> None:
    explorer, _, _ = rig
    robot = Vector3(0.5, 2.05, 0)
    goals: list[Vector3] = []
    for arrived in (False, True, True):
        goal = explorer.get_exploration_goal(robot, seen(20))
        assert goal is not None and all(goal.distance(other) > 0.5 for other in goals)
        goals.append(goal)
        explorer._record_drive(goal, arrived, seen(20))


def test_planner_accepts_a_goal_in_a_narrow_passage(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=110, height=80, resolution=0.05)
    costmap.grid[:, :40] = 0
    costmap.grid[:, 40:56] = 100
    costmap.grid[30:40, 40:56] = 0
    goal = explorer.get_exploration_goal(Vector3(0.55, 1.8, 0), costmap)
    assert goal is not None
    module = ReplanningAStarPlanner(rpc_transport=MockRPC)
    try:
        module._planner.handle_global_costmap(costmap)
        safe = module._planner._find_safe_goal(goal)
    finally:
        module.stop()
    assert safe is not None and safe.distance(goal) <= 0.5


def explore_until_done(
    rig: Rig, mocker: MockerFixture, drive: Callable[[PoseStamped], bool | None]
) -> tuple[list[PoseStamped], str]:
    """Return the goals of a run, and its report. `drive` returns the planner's answer."""
    explorer, goals, frames = rig
    goals.clear()
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    received = explorer.goal_reached_event.is_set
    waits = count()

    def wait(timeout: float) -> bool:
        assert next(waits) < 200, "exploration never ends"
        answer = drive(goals[-1])
        if answer is not None:
            explorer._on_goal_reached(Bool(answer))
        return received()

    mocker.patch.object(explorer.goal_reached_event, "wait", side_effect=wait)
    mocker.patch.object(explorer.stop_event, "wait", return_value=False)
    explorer.begin_exploration()
    worker = explorer.exploration_thread
    assert worker is not None
    worker.join(timeout=5)
    assert not worker.is_alive() and not explorer.is_exploration_active()
    report, stopped = (call.args[0] for call in frames.call_args_list[-2:])
    assert stopped["method"] == TOOL_STREAM_STOPPED_METHOD
    *sent, last = goals or [cancel_goal("world")]
    assert is_cancel(last) and not any(map(is_cancel, sent))  # Even if it says it arrived.
    return sent, str(report)


@pytest.mark.parametrize("answer", [None, False, True], ids=["silence", "failure", "late-arrival"])
def test_unreached_places_are_retried_then_reported(
    rig: Rig, mocker: MockerFixture, answer: bool | None
) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    for _ in range(2):  # A new start has its own tries.
        # The robot never gets there, whatever the planner says.
        sent, report = explore_until_done(rig, mocker, lambda goal: answer)
        places = {goal.y for goal in sent}
        assert len(sent) == 16  # The first map is new floor.
        assert len({goal.y for goal in sent[: len(places)]}) == len(places) < 16
        assert "more to see at: (" in report and report.count("(") == 1

    explorer.latest_costmap = seen(41)
    sent, report = explore_until_done(rig, mocker, lambda goal: answer)
    assert not sent
    assert "complete" in report


@pytest.mark.parametrize(
    ("columns", "goes_on"),
    [
        ((16, 16, 20), True),
        ((16, 18, 20), True),
        ((16, 18, 19, 19), False),
        ((16, 16, 16), False),
        ((20, 16, 16, 20), False),
    ],
    ids=["new-floor", "small-steps", "too-little-lately", "only-new-walls", "the-same-floor-again"],
)
def test_only_new_floor_keeps_exploration_going(
    rig: Rig, mocker: MockerFixture, columns: tuple[int, ...], goes_on: bool
) -> None:
    explorer, _, _ = rig
    mocker.patch.object(explorer.config, "num_no_gain_attempts", 2)
    for drive, seen_columns in enumerate(columns):
        costmap = seen(seen_columns)
        costmap.grid[:, 41 - 5 * drive :] = 100
        explorer._record_drive(Vector3(1, 1, 0), True, costmap)
    goal = explorer.get_exploration_goal(Vector3(0.5, 2.05, 0), seen(20))
    assert (goal is not None) == goes_on


@pytest.mark.parametrize("arrived", [True, False], ids=["arrived", "stuck-right-before-it"])
def test_only_a_reached_place_is_done(rig: Rig, mocker: MockerFixture, arrived: bool) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)

    def drive(goal: PoseStamped) -> bool:
        explorer.latest_odometry = PoseStamped(position=[goal.x - 0.3, goal.y, 0.3])
        return arrived

    sent, report = explore_until_done(rig, mocker, drive)
    if arrived:
        assert all(abs(a.y - b.y) > 0.5 for a, b in combinations(sent, 2))
        assert "complete" in report
    else:
        assert len(sent) == 16
        assert "more to see at: (" in report


def test_ends_although_only_one_place_is_blocked(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    blocked: list[PoseStamped] = []

    def drive(goal: PoseStamped) -> bool:
        blocked[:] = blocked or [goal]
        if abs(goal.y - blocked[0].y) <= 0.5:
            return False
        explorer.latest_odometry = goal  # But nothing new is seen from there.
        return True

    _, report = explore_until_done(rig, mocker, drive)
    assert "more to see at: (" in report


def test_long_drive_gets_more_time_while_the_robot_gets_somewhere(
    rig: Rig, mocker: MockerFixture
) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    waits: list[PoseStamped] = []

    def drive(goal: PoseStamped) -> None:
        waits.append(goal)
        if len(waits) <= 3:
            explorer.latest_odometry = PoseStamped(position=[-2 * len(waits), 2.05, 0.3])

    explore_until_done(rig, mocker, drive)
    assert waits[0] is waits[3] and waits[3] is not waits[4]


def test_ends_although_the_robot_drives_in_circles(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    turns = cycle([0.5, 3.5])

    def drive(goal: PoseStamped) -> None:
        explorer.latest_odometry = PoseStamped(position=[-3, next(turns), 0.3])

    sent, _ = explore_until_done(rig, mocker, drive)
    assert len(sent) == 16
