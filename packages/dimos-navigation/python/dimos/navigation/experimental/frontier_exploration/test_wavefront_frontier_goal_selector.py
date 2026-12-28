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
from itertools import combinations
import math
from threading import Event, current_thread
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


def test_goal_on_a_ring_is_a_place_the_robot_can_see_from(rig: Rig) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=61, height=41, resolution=0.1)
    costmap.grid[12:29, 12:29] = 0
    costmap.grid[5:36, 36:56] = 0  # A larger patch beyond unknown space.
    robot = Vector3(2.05, 2.05, 0)

    (goal,) = explorer.detect_frontiers(robot, costmap)

    assert costmap.cell_value(goal) == 0
    assert robot.distance(goal) == pytest.approx(0.5)


def two_rooms(doorway: int, floor: int = 0) -> OccupancyGrid:
    """The robot stands in the left room, and the right one is half seen. 5 cm per cell."""
    costmap = OccupancyGrid(width=61, height=41, resolution=0.05)
    costmap.grid[:, :40] = 0
    costmap.grid[:, 20] = 100
    costmap.grid[20 - doorway // 2 : 21 + doorway // 2, 20] = floor
    return costmap


@pytest.mark.parametrize(
    ("doorway", "floor", "passable"),
    [(7, 0, False), (9, 0, True), (13, 40, True), (13, 100, False)],
    ids=["35 cm", "45 cm", "door sill", "closed"],
)
def test_goal_is_behind_a_door_only_if_the_robot_gets_through(
    rig: Rig, doorway: int, floor: int, passable: bool
) -> None:
    explorer, _, _ = rig
    goals = explorer.detect_frontiers(Vector3(0.5, 1.0, 0), two_rooms(doorway, floor))
    assert [goal.x for goal in goals] == ([pytest.approx(1.725)] if passable else [])


@pytest.mark.parametrize("cell", [-1, 100], ids=["blind-spot", "blocked"])
def test_robot_finds_its_way_out_of_the_cells_under_it(rig: Rig, cell: int) -> None:
    explorer, _, _ = rig
    costmap = two_rooms(doorway=13)
    costmap.grid[13:28, 3:16] = cell
    assert explorer.detect_frontiers(Vector3(0.5, 1.0, 0), costmap)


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
        explorer._record_drive(goal, arrived=False)
        explorer._record_drive(Vector3(0.3, 2, 0), arrived=True)  # Doesn't change the order.
    assert doors[0] != doors[1] and doors[2] != doors[3]


def test_long_frontier_is_seen_from_several_places(rig: Rig) -> None:
    explorer, _, _ = rig
    robot = Vector3(0.5, 2.05, 0)
    first = explorer.get_exploration_goal(robot, seen(20))
    assert first is not None

    explorer._record_drive(first, arrived=False)
    second = explorer.get_exploration_goal(robot, seen(20))
    assert second is not None and second.distance(first) > 0.5

    explorer._record_drive(second, arrived=True)
    third = explorer.get_exploration_goal(robot, seen(20))
    assert third is not None and third.distance(second) > 1


@pytest.mark.parametrize("width", [10, 12])
def test_planner_accepts_a_goal_in_a_narrow_passage(rig: Rig, width: int) -> None:
    explorer, _, _ = rig
    costmap = OccupancyGrid(width=110, height=80, resolution=0.05)
    costmap.grid[:, :40] = 0
    costmap.grid[:, 40:56] = 100
    costmap.grid[30 : 30 + width, 40:56] = 0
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
    """Return what was sent to the planner, and the report. `drive` returns the planner's answer."""
    explorer, goals, frames = rig
    goals.clear()
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    received = explorer.goal_reached_event.is_set

    def wait(timeout: float) -> bool:
        assert len(goals) < 50, "exploration never ends"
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
    return list(goals), str(report)


@pytest.mark.parametrize("answer", [None, False, True], ids=["silence", "failure", "late-arrival"])
def test_unreached_places_are_retried_then_reported_and_the_drive_ends(
    rig: Rig, mocker: MockerFixture, answer: bool | None
) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    for _ in range(2):  # A new start has its own tries.
        # The robot never gets there, whatever the planner says.
        (*sent, last), report = explore_until_done(rig, mocker, lambda goal: answer)
        assert len(sent) == 10 and not any(map(is_cancel, sent))
        places = {goal.y for goal in sent}
        assert len({goal.y for goal in sent[: len(places)]}) == len(places) < 10
        assert is_cancel(last)
        assert "couldn't get to these places: (" in report

    explorer.latest_costmap = seen(41)
    sent, report = explore_until_done(rig, mocker, lambda goal: answer)
    assert not sent
    assert "complete" in report


def test_only_failures_in_a_row_end_exploration(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, _ = rig
    mocker.patch.object(explorer.config, "num_no_gain_attempts", 2)
    costmap = seen(19)
    costmap.grid[:, 19] = 100
    costmap.grid[5:12, 19] = 0  # The only way out.
    robot = Vector3(1, 2, 0)
    door = explorer.get_exploration_goal(robot, costmap)
    assert door is not None

    explorer._record_drive(door, arrived=False)
    explorer._record_drive(Vector3(1, 3.5, 0), arrived=True)
    explorer._record_drive(door, arrived=False)
    assert explorer.get_exploration_goal(robot, costmap) is not None
    explorer._record_drive(door, arrived=False)
    assert explorer.get_exploration_goal(robot, costmap) is None


def test_every_place_gets_a_try_even_after_many_failures(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, _ = rig
    mocker.patch.object(explorer.config, "num_no_gain_attempts", 1)
    explorer.latest_costmap = seen(20)
    (*sent, _), _ = explore_until_done(rig, mocker, lambda goal: False)
    assert len({goal.y for goal in sent}) == len(sent) > 3


@pytest.mark.parametrize("arrived", [True, False], ids=["arrived", "stuck-right-before-it"])
def test_only_a_reached_place_is_done(rig: Rig, mocker: MockerFixture, arrived: bool) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)

    def drive(goal: PoseStamped) -> bool:
        explorer.latest_odometry = PoseStamped(position=[goal.x - 0.3, goal.y, 0.3])
        return arrived

    sent, report = explore_until_done(rig, mocker, drive)
    if arrived:
        assert all(abs(a.y - b.y) > 1 for a, b in combinations(sent, 2))
        assert "complete" in report
    else:
        assert len(sent) == 11 and is_cancel(sent[-1])
        assert "couldn't get to these places: (" in report


def test_ends_although_only_one_place_is_blocked(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, _ = rig
    explorer.latest_costmap = seen(20)
    blocked: list[float] = []

    def drive(goal: PoseStamped) -> bool:
        blocked[:] = blocked or [goal.y]
        if abs(goal.y - blocked[0]) <= 0.5:
            return False
        explorer.latest_odometry = goal  # But nothing new is seen from there.
        return True

    sent, _ = explore_until_done(rig, mocker, drive)
    assert len(sent) < 10
