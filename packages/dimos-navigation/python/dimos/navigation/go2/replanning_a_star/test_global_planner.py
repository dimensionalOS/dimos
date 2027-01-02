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

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from itertools import count
import math
from threading import Event
import time
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops

from dimos.core.transport import ZenohTransport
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

    planner._replan_path(expected_plan=planner._plan_id)

    assert planner.is_goal_reached()


@pytest.fixture
def planner() -> Iterator[GlobalPlanner]:
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    yield planner
    planner.stop()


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
        planner._replan_path(expected_plan=planner._plan_id)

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


def test_a_controller_that_cannot_start_fails_the_goal(
    planner_with_map: GlobalPlanner, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    mocker.patch.object(LocalPlanner, "start_planning", side_effect=RuntimeError("no more threads"))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]), "goal")
    report = planner.get_goal_status("goal")
    assert report.status == GoalStatus.ABORTED
    assert report.text == "GlobalPlanner: controller failed to start"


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
            retry = pool.submit(planner._replan_path, expected_plan=planner._plan_id)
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


def _three_ticks(planner: GlobalPlanner) -> Callable[[float], bool]:
    """A wait for the monitor that ends it, should the check under test never run."""
    ticks = count()

    def wait(timeout: float) -> bool:
        if next(ticks) == 3:
            planner._stop_planner.set()
        return False

    return wait


@pytest.mark.parametrize("new_goal", [False, True], ids=["same goal", "new goal"])
@pytest.mark.usefixtures("odometry_clock")
def test_deviation_from_old_path_replans_only_its_own_goal(
    planner_with_map: GlobalPlanner, mocker: MockerFixture, new_goal: bool
) -> None:
    planner = planner_with_map
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner.handle_odom(PoseStamped(position=[1.0, 3.0, 0.3]))
    measure_distance = planner._local_planner.get_distance_to_path
    deviations: list[float | None] = []

    def measure_then_maybe_replace() -> float | None:
        deviations.append(measure_distance())
        if new_goal:
            # Inside the replan tolerance, but still outside the arrival tolerance.
            planner.handle_goal_request(PoseStamped(position=[1.4, 3.0, 0.3]))
        planner._stop_planner.set()  # Run just this monitor tick.
        return deviations[-1]

    mocker.patch.object(
        planner._local_planner, "get_distance_to_path", side_effect=measure_then_maybe_replace
    )
    mocker.patch.object(planner._replan_event, "wait", side_effect=_three_ticks(planner))
    paths: list[Path] = []
    with planner.path.subscribe(paths.append):
        planner._thread_entrypoint()

    assert deviations[0] is not None and deviations[0] > planner._max_path_deviation
    assert not planner.is_goal_reached()
    assert planner._replan_limiter.get_attempt() == int(not new_goal)
    end = paths[-1].poses[-1]
    assert (end.x, end.y) == pytest.approx((1.4, 3.0) if new_goal else (3.0, 1.0), abs=0.1)
    assert planner.get_state() == NavigationState.FOLLOWING_PATH


def test_stuck_on_old_path_cannot_complete_new_goal(
    planner_with_map: GlobalPlanner, odometry_clock: MagicMock, mocker: MockerFixture
) -> None:
    planner = planner_with_map
    mocker.patch("dimos.navigation.go2.replanning_a_star.local_planner.Thread")
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner._local_planner._change_state("path_following")
    odometry_clock.perf_counter.side_effect = count(0, 10)

    def replace_during_check() -> bool:
        # Inside the replan tolerance, but still outside the arrival tolerance.
        planner.handle_goal_request(PoseStamped(position=[1.4, 1.0, 0.3]))
        planner._stop_planner.set()
        return True

    check = mocker.patch.object(
        planner._position_tracker, "is_stuck", side_effect=replace_during_check
    )
    mocker.patch.object(planner._replan_event, "wait", side_effect=_three_ticks(planner))
    paths: list[Path] = []
    with planner.path.subscribe(paths.append):
        planner._thread_entrypoint()

    check.assert_called_once_with()
    assert not planner.is_goal_reached()
    assert paths[-1].poses[-1].x == pytest.approx(1.4, abs=0.1)
    assert planner.get_state() == NavigationState.FOLLOWING_PATH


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


def test_replaced_goal_cannot_stop_an_identical_copy(mapped_planner: GlobalPlanner) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    outcomes: list[bool] = []
    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner.handle_goal_request(goal, "first")
        old_plan = planner._plan_id
        planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]))  # Unnamed waypoint.
        planner.handle_goal_request(deepcopy(goal), "copy")
        planner._replan_path(expected_plan=planner._plan_id)
        planner._handle_stop_message(old_plan, "arrived")
        assert not planner.cancel_goal(goal_id="first", reason="late timeout")
    first = planner.get_goal_status("first")
    assert first.goal_id.id == "first"
    assert (first.status, first.text) == (GoalStatus.PREEMPTED, "replaced by another goal")
    assert outcomes == []
    assert planner.get_goal_status("copy").status == GoalStatus.ACTIVE


def test_a_goal_stays_active_until_its_stop_was_sent(mapped_planner: GlobalPlanner) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]), "goal")
    stopping, resume = Event(), Event()

    def block(twist: Twist) -> None:
        stopping.set()
        assert resume.wait(timeout=5.0)

    with planner.cmd_vel.subscribe(block), ThreadPoolExecutor(max_workers=2) as pool:
        cancelled = pool.submit(planner.cancel_goal, goal_id="goal", reason="Operator stop")
        try:
            assert stopping.wait(timeout=5.0)
            report = pool.submit(planner.get_goal_status, "goal").result(timeout=2.0)
            assert report.status == GoalStatus.ACTIVE
        finally:
            resume.set()
        assert cancelled.result(timeout=5.0)
    report = planner.get_goal_status("goal")
    assert (report.status, report.text) == (GoalStatus.PREEMPTED, "Operator stop")


def test_a_goal_sent_during_a_stop_leaves_the_outcome_alone(mapped_planner: GlobalPlanner) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]), "first")

    def send_next(twist: Twist) -> None:
        planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]), "next")

    with planner.cmd_vel.subscribe(send_next):
        planner.cancel_goal(arrived=True)
    assert planner.get_goal_status("first").status == GoalStatus.SUCCEEDED
    assert planner.get_goal_status("next").status == GoalStatus.ACTIVE


@pytest.mark.parametrize("check", ["off_track", "stuck"])
def test_a_late_replan_leaves_the_next_goal_alone(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, check: str
) -> None:
    planner = mapped_planner
    local = planner._local_planner
    local._max_odom_age = 30.0
    planner._stuck_time_window = 0.0
    planner.set_replanning_enabled(False)  # A replan now fails its goal.
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]), "first")
    local._change_state("path_following")

    def replace_goal() -> float:
        planner.handle_goal_request(PoseStamped(position=[1.0, 3.0, 0.3]), "next")
        planner._stop_planner.set()
        return 99.0

    if check == "off_track":
        mocker.patch.object(local, "get_distance_to_path", side_effect=replace_goal)
    else:
        mocker.patch.object(planner._position_tracker, "is_stuck", side_effect=replace_goal)
    planner._thread_entrypoint()
    assert planner.get_goal_status("first").status == GoalStatus.PREEMPTED
    assert planner.get_goal_status("next").status == GoalStatus.ACTIVE
