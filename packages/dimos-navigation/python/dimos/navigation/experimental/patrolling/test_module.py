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

import asyncio
from collections.abc import Iterator
import math
from threading import Event
from unittest.mock import MagicMock, call

import pytest
from pytest_mock import MockerFixture

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.experimental.frontier_exploration.wavefront_frontier_goal_selector import (
    WavefrontFrontierExplorer,
)
from dimos.navigation.experimental.patrolling.module import PatrollingModule
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.go2.replanning_a_star.module_spec import ReplanningAStarPlannerSpec
from dimos.protocol.rpc.spec import RPCSpec


@pytest.fixture
async def patrol(mocker):
    module = PatrollingModule()
    try:
        mocker.patch.object(
            module, "_planner_spec", mocker.Mock(spec=ReplanningAStarPlannerSpec), create=True
        )
        mocker.patch.object(module.goal_request, "publish")
        mocker.patch.object(module, "stop_tool")
        module._latest_pose = PoseStamped()
        yield module
    finally:
        module.stop()


async def test_stopping_idle_patrol_does_not_call_the_planner(patrol) -> None:
    assert await patrol.stop_patrol() == "Patrol stopped."

    assert patrol._planner_spec.mock_calls == []
    patrol.goal_request.publish.assert_not_called()
    patrol.stop_tool.assert_called_once_with("start_patrol")


async def test_stopping_active_patrol_cancels_once(patrol, mocker) -> None:
    mocker.patch.object(patrol, "_patrol_loop", asyncio.Event().wait)
    await patrol.start_patrol()
    task = patrol._patrol_task
    try:
        assert patrol.is_patrolling()
        await patrol.stop_patrol()
        await patrol.stop_patrol()

        assert task.cancelled()
        assert not patrol.is_patrolling()
        assert patrol._planner_spec.set_replanning_enabled.call_args_list == [
            call(False),
            call(True),
        ]
        patrol._planner_spec.reset_safe_goal_clearance.assert_called_once_with()
        patrol.goal_request.publish.assert_called_once_with(patrol._latest_pose)
    finally:
        await patrol.stop_patrol()


async def test_stopping_after_failed_start_restores_the_planner(patrol) -> None:
    patrol._planner_spec.set_safe_goal_clearance.side_effect = RuntimeError("planner down")
    with pytest.raises(RuntimeError):
        await patrol.start_patrol()

    await patrol.stop_patrol()

    assert not patrol.is_patrolling()
    assert patrol._planner_spec.set_replanning_enabled.call_args_list == [call(False), call(True)]
    patrol._planner_spec.reset_safe_goal_clearance.assert_called_once_with()


class _LocalRPC(MagicMock, RPCSpec):
    """Keep the explorer's RPC calls in process."""


@pytest.fixture
def explorer(mocker: MockerFixture) -> Iterator[WavefrontFrontierExplorer]:
    module = WavefrontFrontierExplorer(
        rpc_transport=_LocalRPC, goal_timeout=0, num_no_gain_attempts=1
    )
    mocker.patch.object(module.stop_event, "wait", return_value=False)
    try:
        yield module
    finally:
        module.stop()


def test_explorer_picks_a_reachable_viewpoint_on_a_ring(
    explorer: WavefrontFrontierExplorer,
) -> None:
    costmap = OccupancyGrid(width=61, height=41, resolution=0.1)
    costmap.grid[12:29, 12:29] = 0
    costmap.grid[5:36, 36:56] = 0  # A larger patch beyond unknown space.
    robot = Vector3(2.05, 2.05, 0)

    (goal,) = explorer.detect_frontiers(robot, costmap)

    assert costmap.cell_value(goal) == 0
    assert robot.distance(goal) == pytest.approx(0.5)


def test_explorer_requires_a_passable_door_to_the_frontier(
    explorer: WavefrontFrontierExplorer,
) -> None:
    costmap = OccupancyGrid(width=61, height=41, resolution=0.05)
    costmap.grid[:, :40] = 0
    costmap.grid[:, 20] = 100
    costmap.grid[17:24, 20] = 0
    robot = Vector3(0.5, 1.0, 0)

    assert not explorer.detect_frontiers(robot, costmap)  # 35 cm
    costmap.grid[16:25, 20] = 0  # 45 cm
    (goal,) = explorer.detect_frontiers(robot, costmap)
    assert goal.x == pytest.approx(1.725)

    costmap.grid[18:23, 8:13] = -1  # Lidar blind spot around the robot.
    assert explorer.detect_frontiers(robot, costmap)


def test_explorer_tries_another_door_before_giving_up(explorer: WavefrontFrontierExplorer) -> None:
    costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    costmap.grid[:, :19] = 0
    costmap.grid[:, 19] = 100
    costmap.grid[5:12, 19] = 0
    costmap.grid[29:36, 19] = 0
    robot = Vector3(1, 2, 0)

    first = explorer.get_exploration_goal(robot, costmap)
    assert first is not None
    assert not explorer.explored_goals
    explorer._record_drive(first, arrived=False)
    second = explorer.get_exploration_goal(robot, costmap)

    assert second is not None
    assert sorted([first.y, second.y]) == pytest.approx([0.85, 3.25])
    explorer._record_drive(second, arrived=False)
    assert not explorer.explored_goals
    assert explorer.no_gain_counter == 0
    assert explorer.get_exploration_goal(robot, costmap) is not None

    costmap.grid[:, 20:] = 0  # Both places have since been seen from elsewhere.
    assert explorer.get_exploration_goal(robot, costmap) is None
    assert len(explorer.explored_goals) == 2


def _finish_run(explorer: WavefrontFrontierExplorer) -> None:
    assert "report" in explorer.begin_exploration()
    worker = explorer.exploration_thread
    assert worker is not None
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert not explorer.is_exploration_active()


@pytest.fixture
def service() -> Iterator[ReplanningAStarPlanner]:
    module = ReplanningAStarPlanner(rpc_transport=_LocalRPC)
    yield module
    module.stop()


@pytest.mark.parametrize("reply", ["timeout", "failure", "late-arrival", "cancel"])
def test_explorer_retries_a_place_from_other_sides_then_reports_it(
    explorer: WavefrontFrontierExplorer,
    mocker: MockerFixture,
    reply: str,
    service: ReplanningAStarPlanner,
) -> None:
    costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    costmap.grid[:, :20] = 0
    explorer.latest_costmap = costmap
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    goals: list[PoseStamped] = []
    stream = mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")

    explorer._planner = service
    planner = service._planner
    planner.goal_reached.subscribe(explorer._on_goal_reached)

    def drive(_plan: int, goal: PoseStamped, _odom: PoseStamped | None) -> None:
        goals.append(goal)
        if reply != "timeout":
            planner.cancel_goal(arrived=reply == "late-arrival", failed=reply == "failure")

    mocker.patch.object(planner, "_plan_path", side_effect=drive)
    for _ in range(2):
        goals.clear()
        _finish_run(explorer)
        if reply == "cancel":
            assert len(goals) == 1  # Only the next explicit start can issue another goal.
            continue
        assert len(goals) == 4
        assert min(goals[1].y, goals[2].y) < goals[0].y < max(goals[1].y, goals[2].y)
        assert not explorer.explored_goals
        assert explorer.no_gain_counter == 0
        stream.assert_called_with("begin_exploration")
        summary = stream.return_value.send.call_args.args[0]
        assert "Unreached places: 1 at (" in summary
        assert stream.return_value.method_calls[-2:] == [call.send(summary), call.stop()]

    generation = service.exploration_generation()
    service.cancel_goal()  # Stop between drives, while an old request is in flight.
    stale = goals[0]
    goals.clear()
    assert not service.set_exploration_goal(stale, generation)
    assert not goals
    costmap.grid[:] = 0
    _finish_run(explorer)
    assert not goals
    assert "Everything" in stream.return_value.send.call_args.args[0]


def test_explorer_accepts_arrival_during_publish(
    explorer: WavefrontFrontierExplorer, mocker: MockerFixture
) -> None:
    costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    costmap.grid[:, :20] = 0
    explorer.latest_costmap = costmap
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    stream = mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")

    def drive(goal: PoseStamped) -> None:
        explorer.latest_odometry = goal
        explorer._on_goal_reached(Bool(True))

    explorer.goal_request.subscribe(drive)
    _finish_run(explorer)
    assert len(explorer.explored_goals) == 1
    assert explorer.no_gain_counter == 1
    assert "Unknown cells remain" in stream.return_value.send.call_args.args[0]


@pytest.mark.parametrize("width", [10, 12], ids=["bounded_retries", "safe_turn"])
def test_explorer_in_a_narrow_passage(
    explorer: WavefrontFrontierExplorer, service: ReplanningAStarPlanner, width: int
) -> None:
    cm = OccupancyGrid(width=110, height=80, resolution=0.05)
    cm.grid[:, :40] = 0
    cm.grid[:, 40:56] = 100
    cm.grid[30 : 30 + width, 40:56] = 0
    robot = Vector3(0.55, 1.8, 0)
    planner = service._planner
    planner.handle_global_costmap(cm)
    for _ in range(4):
        goal = explorer.get_exploration_goal(robot, cm)
        assert goal is not None
        safe = planner._find_safe_goal(goal)
        assert safe is not None and safe.distance(goal) <= 0.5
        explorer._record_drive(goal, arrived=False)
    assert explorer.get_exploration_goal(robot, cm) is None


@pytest.mark.parametrize("late", ["cancel", "reply"])
def test_explorer_restart_ignores_old_messages(
    explorer: WavefrontFrontierExplorer,
    service: ReplanningAStarPlanner,
    mocker: MockerFixture,
    late: str,
) -> None:
    explorer._planner = service
    explorer.config.goal_timeout = 5
    explorer.latest_costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    explorer.latest_costmap.grid[:, :20] = 0
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    planner = service._planner
    drives = mocker.patch.object(planner, "_plan_path")
    bus: list[PoseStamped] = []
    replies: list[Bool] = []
    explorer.goal_request.subscribe(bus.append)
    planner.goal_reached.subscribe(replies.append)
    waiting = Event()
    original = explorer.goal_reached_event.wait

    def wait(timeout: float) -> bool:
        if not waiting.is_set():
            waiting.set()
        elif replies:
            explorer._on_goal_reached(replies.pop())
        else:
            explorer.latest_odometry = drives.call_args.args[1]
            explorer.latest_costmap.grid[:] = 0
            planner.cancel_goal(arrived=True)
            explorer._on_goal_reached(replies.pop())
        return original(timeout)

    mocker.patch.object(explorer.goal_reached_event, "wait", side_effect=wait)
    explorer.begin_exploration()
    assert waiting.wait(2)
    explorer.end_exploration()
    if late == "reply" and bus:
        planner.handle_goal_request(bus.pop())

    select = explorer.get_exploration_goal

    def choose(pose: Vector3, costmap: OccupancyGrid) -> Vector3 | None:
        # Deliver an outstanding bus cancellation after the restart read its generation.
        if bus:
            planner.handle_goal_request(bus.pop())
        return select(pose, costmap)

    mocker.patch.object(explorer, "get_exploration_goal", side_effect=choose)
    _finish_run(explorer)
    assert drives.call_count == 2
    assert len(explorer.explored_goals) == 1
    assert not explorer._failures


@pytest.mark.parametrize("failed", [True, False], ids=["failure", "operator-cancel"])
def test_explorer_reports_an_ambiguous_stop_without_resuming(
    explorer: WavefrontFrontierExplorer,
    service: ReplanningAStarPlanner,
    mocker: MockerFixture,
    failed: bool,
) -> None:
    explorer.latest_costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    explorer.latest_costmap.grid[:, :20] = 0
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    stream = mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    planner = service._planner
    # Topic only. Both terminal outcomes send exactly the same Bool(False).
    planner.goal_reached.subscribe(explorer._on_goal_reached)
    explorer.goal_request.subscribe(planner.handle_goal_request)
    drives = mocker.patch.object(
        planner, "_plan_path", side_effect=lambda *_: planner.cancel_goal(failed=failed)
    )
    _finish_run(explorer)
    assert drives.call_count == 1
    stream.return_value.send.assert_called_once()
    assert "failure or cancellation" in stream.return_value.send.call_args.args[0]


def test_explorer_stop_does_not_wait_for_a_dead_planner(
    explorer: WavefrontFrontierExplorer, mocker: MockerFixture
) -> None:
    # A plain call would wait for the RPC's own timeout, two minutes.
    cancel = mocker.Mock(side_effect=AssertionError)
    cancel.call_with_timeout.side_effect = TimeoutError
    explorer._planner = mocker.Mock(cancel_goal=cancel)
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    explorer.exploration_active = True
    sent: list[PoseStamped] = []
    explorer.goal_request.subscribe(sent.append)

    assert explorer.stop_exploration()

    cancel.call_with_timeout.assert_called_once_with(DEFAULT_THREAD_JOIN_TIMEOUT)
    assert [math.isnan(goal.x) for goal in sent] == [True]


@pytest.mark.parametrize("operator", [False, True])
def test_explorer_ends_a_drive_that_ran_out_of_time(
    explorer: WavefrontFrontierExplorer,
    service: ReplanningAStarPlanner,
    mocker: MockerFixture,
    operator: bool,
) -> None:
    explorer._planner = service
    explorer.latest_costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    planner = service._planner
    mocker.patch.object(planner, "_plan_path")  # The robot is still on its way.
    clicked = PoseStamped(position=[1.0, 1.0, 0.3])
    goals = iter([Vector3(1.5, 2.05, 0)])

    def choose(*_: object) -> Vector3 | None:
        goal = next(goals, None)
        if goal is None and operator:
            service.set_goal(clicked)
        return goal

    mocker.patch.object(explorer, "get_exploration_goal", side_effect=choose)
    _finish_run(explorer)
    assert planner._current_goal is (clicked if operator else None)


@pytest.mark.parametrize("call", ["set_exploration_goal", "get_exploration_status"])
def test_explorer_stops_the_robot_when_an_answer_gets_lost(
    explorer: WavefrontFrontierExplorer,
    service: ReplanningAStarPlanner,
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
    call: str,
) -> None:
    explorer._planner = service
    explorer.latest_costmap = OccupancyGrid(width=41, height=41, resolution=0.1)
    explorer.latest_odometry = PoseStamped(position=[0.5, 2.05, 0.3])
    stream = mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    planner = service._planner
    mocker.patch.object(planner, "_plan_path")  # The robot is still on its way.
    mocker.patch.object(explorer, "get_exploration_goal", return_value=Vector3(1.5, 2.05, 0))
    ask = getattr(service, call)
    driving: list[bool] = []

    def lost(*args: object) -> None:
        ask(*args)
        driving.append(planner._current_goal is not None)
        raise TimeoutError

    monkeypatch.setattr(service, call, lost)
    _finish_run(explorer)
    assert driving == [True]
    assert planner._current_goal is None
    assert "error" in stream.return_value.send.call_args.args[0]


def test_explorer_does_not_start_without_an_answer_from_the_planner(
    explorer: WavefrontFrontierExplorer, mocker: MockerFixture
) -> None:
    generation = mocker.Mock(side_effect=AssertionError)
    generation.call_with_timeout.side_effect = TimeoutError
    explorer._planner = mocker.Mock(exploration_generation=generation)
    stream = mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")

    with pytest.raises(TimeoutError):
        explorer.begin_exploration()

    generation.call_with_timeout.assert_called_once_with(DEFAULT_THREAD_JOIN_TIMEOUT)
    assert not explorer.is_exploration_active()
    stream.return_value.stop.assert_called_once_with()
