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
from dataclasses import dataclass
from itertools import combinations, count, cycle
import math
from threading import Event, current_thread
from typing import Any
from unittest.mock import MagicMock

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

TIMEOUT = 5.0
STOP_DEADLINE = 1.0


class MockRPC(MagicMock, RPCSpec):
    """Keep RPC local to the test."""


@dataclass
class Rig:
    explorer: wf.WavefrontFrontierExplorer
    goals: list[PoseStamped]
    frames: MagicMock
    runs: list[wf._ExplorationRun]


def is_cancel(goal: PoseStamped) -> bool:
    return all(math.isnan(v) for v in (goal.x, goal.y, goal.z))


def released_movement(frames: MagicMock) -> bool:
    return bool(frames.call_args.args[0]["method"] == TOOL_STREAM_STOPPED_METHOD)


def stop_promptly(explorer: wf.WavefrontFrontierExplorer) -> None:
    with ThreadPoolExecutor(1) as pool:
        assert pool.submit(explorer.stop_exploration).result(timeout=STOP_DEADLINE)


@pytest.fixture
def rig(mocker: MockerFixture) -> Iterator[Rig]:
    explorer = wf.WavefrontFrontierExplorer(rpc_transport=MockRPC)
    goals: list[PoseStamped] = []
    explorer.goal_request.subscribe(goals.append)
    frames = mocker.patch("dimos.agents.mcp.tool_stream.make_transport").return_value.publish
    runs = mocker.spy(wf, "_ExplorationRun").spy_return_list
    explorer.latest_costmap = OccupancyGrid(grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1)
    explorer.latest_odometry = PoseStamped()
    try:
        yield Rig(explorer, goals, frames, runs)
    finally:
        explorer.stop()
        for run in runs:
            run.thread.join(timeout=TIMEOUT)
            assert not run.thread.is_alive()


def test_stop_during_goal_wait_cancels_at_once(rig: Rig, mocker: MockerFixture) -> None:
    sent = Event()
    rig.explorer.goal_request.subscribe(lambda goal: sent.set())
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    assert sent.wait(TIMEOUT)

    stop_promptly(rig.explorer)

    *before, cancel = rig.goals
    assert [goal.x for goal in before] == [1] and is_cancel(cancel)
    assert released_movement(rig.frames)


def test_stop_during_search_sends_only_the_cancel(rig: Rig, mocker: MockerFixture) -> None:
    searching, cancelled = Event(), Event()
    rig.explorer.goal_request.subscribe(lambda goal: cancelled.set() if is_cancel(goal) else None)

    def search(*args: object) -> Vector3:
        searching.set()
        cancelled.wait(TIMEOUT)
        return Vector3(1, 1, 0)

    mocker.patch.object(rig.explorer, "get_exploration_goal", side_effect=search)
    rig.explorer.begin_exploration()
    try:
        assert searching.wait(TIMEOUT)
        stop_promptly(rig.explorer)
    finally:
        cancelled.set()

    assert len(rig.goals) == 1 and is_cancel(rig.goals[0])
    assert released_movement(rig.frames)


def test_stop_skips_the_goal_for_subscribers_after_a_blocked_one(
    rig: Rig, mocker: MockerFixture
) -> None:
    holding, cancelled = Event(), Event()
    later: list[PoseStamped] = []

    def hold_goal(goal: PoseStamped) -> None:
        if is_cancel(goal):
            cancelled.set()
        else:
            holding.set()
            cancelled.wait(TIMEOUT)

    rig.explorer.goal_request.subscribe(hold_goal)
    rig.explorer.goal_request.subscribe(later.append)
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    try:
        assert holding.wait(TIMEOUT)
        stop_promptly(rig.explorer)
    finally:
        cancelled.set()

    assert len(later) == 1 and is_cancel(later[0])
    assert released_movement(rig.frames)


def test_subscriber_holding_the_cancel_does_not_block_restart(
    rig: Rig, mocker: MockerFixture
) -> None:
    holding, release = Event(), Event()

    def hold_cancel(goal: PoseStamped) -> None:
        if is_cancel(goal):
            holding.set()
            release.wait(TIMEOUT)

    rig.explorer.goal_request.subscribe(hold_cancel)
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=None)
    rig.explorer.begin_exploration()
    with ThreadPoolExecutor(2) as pool:
        stopping = pool.submit(rig.explorer.stop_exploration)
        try:
            assert holding.wait(TIMEOUT)
            restart = pool.submit(rig.explorer.begin_exploration)
            assert "Started" in restart.result(timeout=STOP_DEADLINE)
        finally:
            release.set()
        assert stopping.result(timeout=TIMEOUT)
    assert rig.explorer.is_exploration_active()


@pytest.mark.parametrize(
    ("method", "old_result"),
    [("get_exploration_goal", Vector3(1, 1, 0)), ("_summarize", "Exploration complete.")],
)
def test_old_run_cannot_affect_restarted_run(
    rig: Rig, mocker: MockerFixture, method: str, old_result: object
) -> None:
    blocked, resume, replacement_sent = Event(), Event(), Event()
    rig.explorer.goal_request.subscribe(
        lambda goal: replacement_sent.set() if goal.x == 2 else None
    )
    mocker.patch.object(wf, "_RETRY_DELAY", 0)
    mocker.patch.object(
        rig.explorer,
        "get_exploration_goal",
        side_effect=lambda *args: Vector3(2, 2, 0) if blocked.is_set() else None,
    )
    after_first_call = getattr(rig.explorer, method)

    def block_first_call(*args: object) -> object:
        if blocked.is_set():
            return after_first_call(*args)
        blocked.set()
        resume.wait(TIMEOUT)
        return old_result

    mocker.patch.object(rig.explorer, method, side_effect=block_first_call)
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    rig.explorer.begin_exploration()
    try:
        assert blocked.wait(TIMEOUT)
        assert "cancelled" in rig.explorer.end_exploration()
        assert released_movement(rig.frames)
        rig.frames.reset_mock()
        rig.explorer.begin_exploration()
        assert replacement_sent.wait(TIMEOUT)
    finally:
        resume.set()
    old = rig.runs[0].thread
    old.join(timeout=TIMEOUT)

    assert not old.is_alive() and rig.explorer.is_exploration_active()
    assert is_cancel(rig.goals[0]) and [goal.x for goal in rig.goals[1:]] == [2]
    rig.frames.assert_not_called()
    rig.explorer.end_exploration()
    assert released_movement(rig.frames)


def test_old_run_cannot_cancel_the_goal_of_a_restarted_run(rig: Rig, mocker: MockerFixture) -> None:
    explorer, publish = rig.explorer, rig.explorer.goal_request.publish
    restarted, replacement_sent = Event(), Event()
    explorer.goal_request.subscribe(lambda goal: replacement_sent.set() if goal.x == 2 else None)

    def restart_before_the_first_cancel(goal: PoseStamped, **kwargs: Any) -> None:
        from_the_run = current_thread() is rig.runs[0].thread
        if from_the_run and is_cancel(goal) and not restarted.is_set():
            restarted.set()
            explorer.config.goal_timeout = TIMEOUT
            explorer.stop_exploration()
            explorer.begin_exploration()
            assert replacement_sent.wait(TIMEOUT)
        publish(goal, **kwargs)

    mocker.patch.object(
        explorer.goal_request, "publish", side_effect=restart_before_the_first_cancel
    )
    found = iter([Vector3(1, 1, 0), None, Vector3(2, 2, 0)])
    mocker.patch.object(
        explorer, "get_exploration_goal", side_effect=lambda *args: next(found, None)
    )
    mocker.patch.object(explorer.config, "goal_timeout", 0)
    explorer.begin_exploration()
    old = rig.runs[0].thread
    old.join(timeout=TIMEOUT)

    assert not old.is_alive() and explorer.is_exploration_active()
    first, cancel, replacement = rig.goals
    assert first.x == 1 and is_cancel(cancel) and replacement.x == 2


def test_a_search_changes_nothing(rig: Rig) -> None:
    """It can outlive its run, and must not steer the next one."""
    assert rig.explorer.get_exploration_goal(Vector3(0.5, 2.05, 0), seen(20))
    assert rig.explorer.exploration_direction == Vector3(0, 0, 0)


def test_a_crash_cancels_the_drive(rig: Rig, mocker: MockerFixture) -> None:
    restarted: list[bool] = []

    def restart(goal: PoseStamped) -> None:
        if is_cancel(goal) and not restarted:
            restarted.append(rig.explorer.explore())

    rig.explorer.goal_request.subscribe(restart)
    excepthook = mocker.patch("threading.excepthook")
    mocker.patch.object(rig.explorer.config, "goal_timeout", 0)
    mocker.patch.object(
        rig.explorer, "get_exploration_goal", side_effect=[Vector3(1, 1, 0), RuntimeError]
    )
    rig.explorer.begin_exploration()
    rig.runs[0].thread.join(timeout=TIMEOUT)

    excepthook.assert_called_once()  # That logs the error.
    assert not rig.explorer.is_exploration_active() and released_movement(rig.frames)
    goal, cancel = rig.goals
    assert goal.x == 1 and is_cancel(cancel)
    assert restarted == [False]  # The cancel would hit the first goal of a new run.


def test_a_crash_of_an_old_run_leaves_the_new_one_alone(rig: Rig, mocker: MockerFixture) -> None:
    searching, crash = Event(), Event()
    found = iter([Vector3(2, 2, 0)])

    def crash_later(*args: Any) -> Vector3 | None:
        if searching.is_set():
            return next(found, None)
        searching.set()
        crash.wait(TIMEOUT)
        raise RuntimeError

    mocker.patch("threading.excepthook")
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    mocker.patch.object(rig.explorer, "get_exploration_goal", side_effect=crash_later)
    sent = Event()
    rig.explorer.goal_request.subscribe(lambda goal: sent.set() if goal.x == 2 else None)
    rig.explorer.begin_exploration()
    assert searching.wait(TIMEOUT)
    rig.explorer.stop_exploration()
    rig.explorer.begin_exploration()
    assert sent.wait(TIMEOUT)
    before = len(rig.goals)

    crash.set()
    rig.runs[0].thread.join(timeout=TIMEOUT)

    assert not rig.runs[0].thread.is_alive() and rig.explorer.is_exploration_active()
    assert len(rig.goals) == before


def test_a_stopped_drive_is_not_a_failed_one(rig: Rig, mocker: MockerFixture) -> None:
    driving = Event()
    wait = rig.explorer.goal_reached_event.wait

    def wait_for_the_goal(timeout: float) -> bool:
        driving.set()
        return wait(timeout)

    mocker.patch.object(rig.explorer.goal_reached_event, "wait", side_effect=wait_for_the_goal)
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    assert driving.wait(TIMEOUT)

    stop_promptly(rig.explorer)

    assert not rig.explorer.failed_goals and not rig.explorer.explored_goals


def test_restart_before_end_returns_keeps_movement_hold(rig: Rig, mocker: MockerFixture) -> None:
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    stop = rig.explorer.stop_exploration

    def stop_and_restart() -> bool:
        stopped = stop()
        assert released_movement(rig.frames)
        rig.frames.reset_mock()
        rig.explorer.begin_exploration()
        return stopped

    restarting_stop = mocker.patch.object(
        rig.explorer, "stop_exploration", side_effect=stop_and_restart
    )
    rig.explorer.end_exploration()

    assert rig.explorer.is_exploration_active()
    rig.frames.assert_not_called()
    mocker.stop(restarting_stop)
    rig.explorer.end_exploration()
    assert released_movement(rig.frames)


def test_stop_before_first_position_sends_nothing(rig: Rig) -> None:
    rig.explorer.latest_odometry = None
    assert rig.explorer.explore()
    assert rig.explorer.stop_exploration()
    assert not rig.goals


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
    explorer = rig.explorer
    goals = explorer.detect_frontiers(Vector3(0.5, 1.0, 0), two_rooms(doorway, floor))
    assert any(goal.x > 1 for goal in goals) == passable


def test_search_takes_diagonal_steps_like_the_planner(rig: Rig) -> None:
    explorer = rig.explorer
    costmap = OccupancyGrid(width=61, height=41, resolution=0.05)
    costmap.grid[:, :45] = 0
    costmap.grid[:15, 20] = 100
    costmap.grid[20:, 26] = 100
    assert explorer.detect_frontiers(Vector3(0.4, 1, 0), costmap)


@pytest.mark.parametrize(
    ("x", "cell"), [(0.5, -1), (0.5, 100), (-3, 0)], ids=["blind-spot", "blocked", "off-the-map"]
)
def test_search_starts_from_the_nearest_floor(rig: Rig, x: float, cell: int) -> None:
    explorer = rig.explorer
    costmap = two_rooms(doorway=13)
    costmap.grid[13:28, 3:16] = cell
    assert explorer.detect_frontiers(Vector3(x, 1.0, 0), costmap)


@pytest.mark.parametrize(
    ("room", "x", "chamber"),
    [(0, 1.2, 0), (100, 1.8, 0), (0, 1.2, 3)],
    ids=["from-a-room", "from-inside", "chamber-at-the-end"],
)
def test_gets_to_the_end_of_a_narrow_passage(rig: Rig, room: int, x: float, chamber: int) -> None:
    explorer = rig.explorer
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
    explorer = rig.explorer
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
    explorer = rig.explorer
    grid = np.full((100, 100), -1, dtype=np.int8)
    grid[10:90, 10:90] = 0
    rows, columns = np.indices(grid.shape)
    grid[np.hypot(rows - 50, columns - 50) < 9.5] = -1
    grid[50, 58] = 0
    assert explorer.detect_frontiers(
        Vector3(2.5, 2.5, 0), OccupancyGrid(grid=grid, resolution=0.05)
    )


def test_does_not_start_from_the_floor_across_a_drop(rig: Rig) -> None:
    explorer = rig.explorer
    grid = np.zeros((100, 100), dtype=np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = 100
    grid[:, 50:56] = -1
    goals = explorer.detect_frontiers(
        Vector3(2.3, 2.5, 0), OccupancyGrid(grid=grid, resolution=0.05)
    )
    assert all(goal.x < 2.5 for goal in goals)


def test_no_goal_when_unseen_floor_is_close_everywhere(rig: Rig) -> None:
    explorer = rig.explorer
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
    explorer = rig.explorer
    costmap = OccupancyGrid(grid=np.zeros((160, 160), dtype=np.int8), resolution=0.05)
    costmap.grid[140:150, 140:150] = -1
    assert explorer.get_exploration_goal(Vector3(1, 1, 0), costmap) is None
    costmap.grid[100:, 100:] = -1  # A room.
    assert explorer.get_exploration_goal(Vector3(1, 1, 0), costmap) is not None


def test_other_places_come_before_a_second_try(rig: Rig) -> None:
    explorer = rig.explorer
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
    explorer = rig.explorer
    robot = Vector3(0.5, 2.05, 0)
    goals: list[Vector3] = []
    for arrived in (False, True, True):
        goal = explorer.get_exploration_goal(robot, seen(20))
        assert goal is not None and all(goal.distance(other) > 0.5 for other in goals)
        goals.append(goal)
        explorer._record_drive(goal, arrived, seen(20))


def test_planner_accepts_a_goal_in_a_narrow_passage(rig: Rig) -> None:
    explorer = rig.explorer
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
    explorer, goals = rig.explorer, rig.goals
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
    mocker.patch.object(wf, "_RETRY_DELAY", 0)
    explorer.begin_exploration()
    worker = rig.runs[-1].thread
    worker.join(timeout=TIMEOUT)
    assert not worker.is_alive() and not explorer.is_exploration_active()
    assert released_movement(rig.frames)
    report = rig.frames.call_args_list[-2].args[0]
    *sent, last = goals or [cancel_goal("world")]
    assert is_cancel(last) and not any(map(is_cancel, sent))  # Even if it says it arrived.
    return sent, str(report)


@pytest.mark.parametrize("answer", [None, False, True], ids=["silence", "failure", "late-arrival"])
def test_unreached_places_are_retried_then_reported(
    rig: Rig, mocker: MockerFixture, answer: bool | None
) -> None:
    explorer = rig.explorer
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
    explorer = rig.explorer
    mocker.patch.object(explorer.config, "num_no_gain_attempts", 2)
    for drive, seen_columns in enumerate(columns):
        costmap = seen(seen_columns)
        costmap.grid[:, 41 - 5 * drive :] = 100
        explorer._record_drive(Vector3(1, 1, 0), True, costmap)
    goal = explorer.get_exploration_goal(Vector3(0.5, 2.05, 0), seen(20))
    assert (goal is not None) == goes_on


@pytest.mark.parametrize("arrived", [True, False], ids=["arrived", "stuck-right-before-it"])
def test_only_a_reached_place_is_done(rig: Rig, mocker: MockerFixture, arrived: bool) -> None:
    explorer = rig.explorer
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
    explorer = rig.explorer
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


def test_remembers_the_direction_of_the_last_drive(rig: Rig, mocker: MockerFixture) -> None:
    found = iter([Vector3(0.5, 5.05, 0), Vector3(3.5, 2.05, 0)])
    mocker.patch.object(
        rig.explorer, "get_exploration_goal", side_effect=lambda *args: next(found, None)
    )
    explore_until_done(rig, mocker, lambda goal: None)
    assert rig.explorer.exploration_direction == Vector3(1, 0, 0)


def test_long_drive_gets_more_time_while_the_robot_gets_somewhere(
    rig: Rig, mocker: MockerFixture
) -> None:
    explorer = rig.explorer
    explorer.latest_costmap = seen(20)
    waits: list[PoseStamped] = []

    def drive(goal: PoseStamped) -> None:
        waits.append(goal)
        if len(waits) <= 3:
            explorer.latest_odometry = PoseStamped(position=[-2 * len(waits), 2.05, 0.3])

    explore_until_done(rig, mocker, drive)
    assert waits[0] is waits[3] and waits[3] is not waits[4]


def test_ends_although_the_robot_drives_in_circles(rig: Rig, mocker: MockerFixture) -> None:
    explorer = rig.explorer
    explorer.latest_costmap = seen(20)
    turns = cycle([0.5, 3.5])

    def drive(goal: PoseStamped) -> None:
        explorer.latest_odometry = PoseStamped(position=[-3, next(turns), 0.3])

    sent, _ = explore_until_done(rig, mocker, drive)
    assert len(sent) == 16
