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

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from itertools import count
import math
from threading import Event, current_thread

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star import global_planner
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner
from dimos.navigation.go2.replanning_a_star.local_planner import LocalPlanner, PlannerState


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
def planner():
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    yield planner
    planner.stop()


@pytest.fixture
def driving_planner(planner: GlobalPlanner) -> GlobalPlanner:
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
def mapped_planner(driving_planner: GlobalPlanner, mocker: MockerFixture) -> GlobalPlanner:
    # Exercise path planning without starting the local controller thread.
    mocker.patch.object(LocalPlanner, "start_planning")
    return driving_planner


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
        NavigationState.FOLLOWING_PATH
        if attempts == 0 and failure is None
        else NavigationState.IDLE
    )


def test_first_goal_does_not_log_cancellation_but_explicit_cancel_does(mapped_planner, mocker):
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
def test_path_failure_keeps_reason_after_repeated_stop(mapped_planner, mocker, boundary, reason):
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
def test_overlapping_stop_preserves_first_outcome(mapped_planner, mocker, failed):
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner._local_planner._change_state("path_following")
    outcomes = []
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

    mocker.patch.object(planner, "_find_wide_path", side_effect=search)
    paths: list[Path] = []
    outcomes: list[bool] = []
    with (
        planner.path.pipe(ops.filter(lambda path: bool(path.poses))).subscribe(paths.append),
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


def test_replaced_goal_cannot_stop_an_identical_copy(mapped_planner: GlobalPlanner) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    frames: list[bool] = []
    planner.goal_reached.subscribe(lambda msg: frames.append(msg.data))
    planner.handle_goal_request(goal, "first")
    old_plan = planner._plan_id
    planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]))  # Unnamed waypoint.
    planner.handle_goal_request(deepcopy(goal), "copy")
    planner._replan_path()
    planner._handle_stop_message("arrived", old_plan)
    assert not planner.cancel_goal(goal_id="first", reason="late timeout")
    first = planner.get_goal_status("first")
    assert first.goal_id.id == "first"
    assert (first.status, first.text) == (GoalStatus.PREEMPTED, "replaced by another goal")
    assert frames == []
    assert planner.get_goal_status("copy").status == GoalStatus.ACTIVE


def test_late_controller_exit_preserves_the_replacement_path(
    driving_planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = driving_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    local = planner._local_planner
    paused, replaced, arrived = Event(), Event(), Event()

    def pause_until_replaced(*args: object) -> None:
        if paused.is_set():
            replaced.set()
        else:
            paused.set()
            assert replaced.wait(5)

    mocker.patch.object(local, "_send_navigation_costmap", side_effect=pause_until_replaced)
    planner.goal_reached.subscribe(lambda msg: arrived.set() if msg.data else None)
    planner.start()
    planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]), "A")
    assert paused.wait(5)
    old = local._thread
    assert old is not None
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    planner.handle_goal_request(goal, "B")
    old.join(timeout=5)
    assert not old.is_alive()
    assert local._path is not None and planner.get_goal_status("B").status == GoalStatus.ACTIVE
    # Only the controller sees the arrival, so the monitor cannot mask a lost path.
    local.handle_odom(goal)
    assert arrived.wait(5)
    assert planner.get_goal_status("B").status == GoalStatus.SUCCEEDED


@pytest.mark.parametrize("replace", [False, True])
def test_monitor_survives_replan_failure(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, replace: bool
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    planner.handle_goal_request(goal, "A")
    planner._replan_reason = ("obstacle_found", planner._plan_id)
    send = mocker.patch.object(planner.cmd_vel, "on_next")

    def fail_replan(*args: object) -> None:
        search.side_effect = None
        if replace:
            planner.handle_goal_request(goal, "B")
        else:
            send.side_effect = OSError("stop failed")
        raise OSError("route failed")

    search = mocker.patch.object(
        planner, "_calculate_path", side_effect=fail_replan, return_value=Path()
    )

    def tick(timeout: float) -> bool:
        if wait.call_count == 2:
            send.side_effect = None
            if not replace:
                planner.handle_goal_request(goal, "B")
            planner.handle_odom(goal)
        elif wait.call_count > 2:
            planner._stop_planner.set()
        return wait.call_count == 1

    wait = mocker.patch.object(planner._replan_event, "wait", side_effect=tick)
    planner._thread_entrypoint()
    first = planner.get_goal_status("A")
    if replace:
        assert first.status == GoalStatus.PREEMPTED
    else:
        assert first.status == GoalStatus.ABORTED and "route failed" in first.text
    assert planner.get_goal_status("B").status == GoalStatus.SUCCEEDED


def test_a_late_command_is_followed_by_a_stop(driving_planner: GlobalPlanner) -> None:
    planner = driving_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    sending, driving, resume = Event(), Event(), Event()
    sent: list[Twist] = []

    def send(command: Twist) -> None:
        if not command.is_zero() and not sending.is_set():
            sending.set()
            assert resume.wait(5)
        elif not command.is_zero():
            driving.set()
        sent.append(command)

    with planner.cmd_vel.subscribe(send):
        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
        older = planner._local_planner._thread
        assert older is not None
        try:
            assert sending.wait(5)
            # Neither the replacement nor its timeout waits for the older command.
            planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]), "B")
            newer = planner._local_planner._thread
            assert newer is not None and driving.wait(2)
            assert planner.cancel_goal(
                reason="UnitreeSkillContainer.move_to: navigation timed out", goal_id="B"
            )
            newer.join(timeout=2)
            assert not newer.is_alive() and sent[-1].is_zero()
            sent.clear()
        finally:
            resume.set()
            older.join(timeout=5)
    assert not older.is_alive()
    assert [cmd.is_zero() for cmd in sent] == [False, True]


def test_a_stop_that_cannot_be_sent_still_ends_the_run(
    driving_planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = driving_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]), "goal")
    worker = planner._local_planner._thread
    assert worker is not None
    send = planner.cmd_vel.on_next

    def fail_the_stop(command: Twist) -> None:
        if current_thread() is not worker:
            raise OSError
        send(command)

    mocker.patch.object(planner.cmd_vel, "on_next", side_effect=fail_the_stop)

    with pytest.raises(OSError):
        planner.cancel_goal(goal_id="goal")

    worker.join(timeout=5)
    assert not worker.is_alive()
