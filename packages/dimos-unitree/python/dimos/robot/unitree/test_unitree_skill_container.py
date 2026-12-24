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
import difflib
from itertools import count
import math
from threading import Event
from unittest.mock import Mock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.core.coordination.blueprints import DisabledModuleProxy
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star import global_planner
from dimos.navigation.go2.replanning_a_star.local_planner import LocalPlanner, StopMessage
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.robot.unitree import unitree_skill_container
from dimos.robot.unitree.unitree_skill_container import (
    _UNITREE_COMMANDS,
    UnitreeSkillContainer,
    _goal_pose,
)


@pytest.fixture
def navigation() -> Iterator[ReplanningAStarPlanner]:
    module = ReplanningAStarPlanner()
    yield module
    module.stop()


@pytest.fixture
def skill(
    navigation: ReplanningAStarPlanner, mocker: MockerFixture
) -> Iterator[UnitreeSkillContainer]:
    module = UnitreeSkillContainer()
    mocker.patch.object(module, "_navigation", navigation, create=True)
    yield module
    module.stop()


@pytest.mark.parametrize(
    "has_odometry, reason",
    [
        (False, "GlobalPlanner: missing odometry"),
        (True, "Missing global costmap: check that lidar data is arriving and mapping is running"),
    ],
)
def test_move_to_before_planner_inputs_returns_failure(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    mocker: MockerFixture,
    has_odometry: bool,
    reason: str,
) -> None:
    pose = Transform(translation=Vector3(1.0, 1.0, 0.3), child_frame_id="base_link")
    if has_odometry:
        navigation._planner.handle_odom(pose.to_pose())
    tfbuffer = mocker.patch.object(
        UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock
    )
    tfbuffer.return_value.get.return_value = pose
    # Advance the skill's polling clock without sleeping or mocking navigation results.
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = count()

    result = skill.move_to(x=0.3, relative=True)

    assert result == (
        f"Navigation failed: {reason}. "
        "Robot is at x=1.00 y=1.00 heading=0deg; goal was x=1.30 y=1.00 heading=0deg."
    )


@pytest.mark.parametrize(
    "replanning_enabled, stop_message, attempts, reason",
    [
        (False, "error", 1, "Local planner error: replanning is disabled"),
        (True, "obstacle_found", 7, "Obstacle found: replan attempts exhausted"),
        (True, "odometry_lost", 1, "GlobalPlanner: odometry stopped arriving"),
    ],
)
def test_move_to_reports_failed_turn_reason(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    mocker: MockerFixture,
    replanning_enabled: bool,
    stop_message: StopMessage,
    attempts: int,
    reason: str,
) -> None:
    planner = navigation._planner
    pose = Transform(translation=Vector3(1.0, 1.0, 0.3), child_frame_id="base_link")
    planner.handle_odom(pose.to_pose())
    planner.handle_global_costmap(
        OccupancyGrid(grid=np.zeros((50, 50), dtype=np.int8), resolution=0.1, origin=Pose())
    )
    navigation.set_replanning_enabled(replanning_enabled)
    mocker.patch.object(LocalPlanner, "start_planning")
    tfbuffer = mocker.patch.object(
        UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock
    )
    tfbuffer.return_value.get.return_value = pose
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = count()
    log = mocker.spy(global_planner.logger, "info")
    set_goal = navigation.set_goal

    def fail_turn(goal: PoseStamped, goal_id: str) -> bool:
        set_goal(goal, goal_id)
        # Exercise both immediate cancellation and exhaustion of real retries.
        for _ in range(attempts):
            planner._handle_stop_message(planner._plan_id, stop_message)
        return True

    mocker.patch.object(navigation, "set_goal", side_effect=fail_turn)

    result = skill.move_to(degrees=180, relative=True)

    assert result == (
        f"Navigation failed: {reason}. "
        "Robot is at x=1.00 y=1.00 heading=0deg; goal was x=1.00 y=1.00 heading=180deg."
    )
    assert not navigation.is_goal_reached()
    log.assert_any_call(
        "Cancelling goal.", but_will_try_again=False, arrived=False, reason=reason, failed=True
    )

    # A new request must not inherit the previous failure reason.
    planner.handle_goal_request(PoseStamped(position=[2.0, 1.0, 0.3]))
    assert navigation.get_goal_cancel_reason() is None


@pytest.fixture
def movement_manager(navigation):
    manager = MovementManager()
    unsubscribe = manager.stop_movement.subscribe(navigation._on_stop_movement)
    yield manager
    unsubscribe()
    manager.stop()


@pytest.mark.parametrize(
    "source, reason",
    [
        ("rpc", "cancel_goal RPC: cancellation requested"),
        ("skill", "NavigationSkillContainer.stop_navigation: stop requested"),
        ("stop_stream", "stop_movement: external stop requested (teleop or manual stop)"),
        ("teleop", "stop_movement: external stop requested (teleop or manual stop)"),
        ("zero_teleop", "stop_movement: external stop requested (teleop or manual stop)"),
        ("shutdown", "GlobalPlanner.stop: planner shutting down"),
    ],
)
def test_move_to_reports_external_cancellation(
    skill, navigation, movement_manager, mocker, source, reason
):
    planner = navigation._planner
    pose = Transform(translation=Vector3(1.0, 1.0, 0.3), child_frame_id="base_link")
    planner.handle_odom(pose.to_pose())
    planner.handle_global_costmap(
        OccupancyGrid(grid=np.zeros((50, 50), dtype=np.int8), resolution=0.1, origin=Pose())
    )
    # Run the real local planner setup/stop, but keep its controller thread off hardware.
    mocker.patch("dimos.navigation.go2.replanning_a_star.local_planner.Thread.start")
    tfbuffer = mocker.patch.object(
        UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock
    )
    tfbuffer.return_value.get.return_value = pose
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = count()
    log = mocker.spy(global_planner.logger, "info")
    actions = {
        "rpc": navigation.cancel_goal,
        "skill": lambda: navigation.cancel_goal(reason=reason),
        "stop_stream": lambda: navigation._on_stop_movement(Bool(True)),
        "teleop": lambda: movement_manager._on_teleop(Twist(linear=Vector3(0.3, 0, 0))),
        "zero_teleop": lambda: movement_manager._on_teleop(Twist.zero()),
        "shutdown": navigation.stop,
    }

    def cancel_during_wait(seconds):
        if seconds == 0.1:
            planner._local_planner._change_state("path_following")
            assert navigation.get_state() == NavigationState.FOLLOWING_PATH
            navigation._on_stop_movement(Bool(False))
            assert navigation.get_state() == NavigationState.FOLLOWING_PATH
            actions[source]()

    clock.sleep.side_effect = cancel_during_wait

    result = skill.move_to(x=2, relative=True)

    assert result == (
        f"Navigation cancelled: {reason}. "
        "Robot is at x=1.00 y=1.00 heading=0deg; goal was x=3.00 y=1.00 heading=0deg."
    )
    assert navigation.get_state() == NavigationState.IDLE
    assert not navigation.is_goal_reached()
    log.assert_any_call(
        "Cancelling goal.", but_will_try_again=False, arrived=False, reason=reason, failed=False
    )
    # Subsequent teleop frames must not overwrite the reason or repeat the terminal event.
    log.reset_mock()
    navigation._on_stop_movement(Bool(True))
    assert navigation.get_goal_cancel_reason() == reason
    log.assert_not_called()

    navigation.set_goal(PoseStamped(position=[3.0, 1.0, 0.3]))
    assert not navigation.is_goal_cancelled()
    assert navigation.get_goal_cancel_reason() is None


def test_did_you_mean() -> None:
    suggestions = difflib.get_close_matches("Pounce", _UNITREE_COMMANDS.keys(), n=3, cutoff=0.6)
    assert "FrontPounce" in suggestions
    assert "Pose" in suggestions


def _pose(x_pos: float, y_pos: float, yaw_deg: float) -> PoseStamped:
    return PoseStamped(
        position=Vector3(x_pos, y_pos, 0.3),
        orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(yaw_deg))),
    )


def _xy(pose: PoseStamped) -> tuple[float, float]:
    return pose.position.x, pose.position.y


def _yaw_deg(pose: PoseStamped) -> float:
    return math.degrees(pose.orientation.to_euler().yaw)


def test_move_to_world_keeps_heading() -> None:
    goal = _goal_pose(_pose(1, 1, 90), 4, 1, None, relative=False)
    assert _xy(goal) == pytest.approx((4, 1))
    assert goal.position.z == pytest.approx(0.3)
    assert _yaw_deg(goal) == pytest.approx(90)


def test_move_to_world_explicit_heading_is_absolute() -> None:
    goal = _goal_pose(_pose(0, 0, 45), 2, 2, 90, relative=False)
    assert _xy(goal) == pytest.approx((2, 2))
    assert _yaw_deg(goal) == pytest.approx(90)


def test_move_to_relative_offset_rotates_into_world() -> None:
    # Facing north, 2 m forward and 1 m left lands at (-1, 2), still facing north.
    goal = _goal_pose(_pose(0, 0, 90), 2, 1, None, relative=True)
    assert _xy(goal) == pytest.approx((-1, 2))
    assert _yaw_deg(goal) == pytest.approx(90)


def test_move_to_relative_turn_in_place() -> None:
    goal = _goal_pose(_pose(0, 0, 90), 0, 0, -90, relative=True)
    assert _xy(goal) == pytest.approx((0, 0))
    assert _yaw_deg(goal) == pytest.approx(0)


@pytest.fixture
def move_clock(navigation: ReplanningAStarPlanner, mocker: MockerFixture) -> Mock:
    mocker.patch.object(navigation._planner, "_calculate_path", return_value=Path())
    mocker.patch.object(LocalPlanner, "start_planning")
    tf = mocker.patch.object(UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock)
    tf.return_value.get.return_value = Transform()
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = count()
    return clock


def test_move_to_with_disabled_planner(
    skill: UnitreeSkillContainer, move_clock: Mock, mocker: MockerFixture
) -> None:
    mocker.patch.object(skill, "_navigation", DisabledModuleProxy("NavigationInterfaceSpec"))
    assert skill.move_to(x=3) == "Navigation is unavailable."
    move_clock.sleep.assert_not_called()


def test_cancel_before_set_goal(navigation: ReplanningAStarPlanner, move_clock: Mock) -> None:
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    navigation.set_goal(goal, "current")
    for i in range(1000):
        assert not navigation.cancel_goal("stop", str(i))
    assert navigation.get_goal_status("0").status == GoalStatus.LOST
    report = navigation.get_goal_status("1")
    assert (report.status, report.text) == (GoalStatus.PREEMPTED, "stop")
    navigation.set_goal(goal, "1")
    assert navigation.get_goal_status("current").status == GoalStatus.ACTIVE

    during_stop: list[int] = []

    def on_stop(twist: Twist) -> None:
        navigation.cancel_goal("stop", "late")  # The history is full.
        during_stop.append(navigation.get_goal_status("current").status)

    with navigation._planner.cmd_vel.subscribe(on_stop):
        navigation.set_goal(goal, "next")
    assert during_stop == [GoalStatus.ACTIVE]  # Not replaced until it has stopped driving.
    navigation.set_goal(goal, "current")  # Retry just after replacement at capacity.
    assert navigation.get_goal_status("current").status == GoalStatus.PREEMPTED
    assert navigation.get_goal_status("next").status == GoalStatus.ACTIVE


def test_a_retry_learns_that_the_goal_failed_to_start(
    navigation: ReplanningAStarPlanner, mocker: MockerFixture
) -> None:
    search = mocker.patch.object(navigation._planner, "_calculate_path", side_effect=OSError)
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    navigation.set_goal(goal, "goal")
    # Zenoh sends a call again when its answer gets lost.
    navigation.set_goal(goal, "goal")
    search.assert_called_once()
    report = navigation.get_goal_status("goal")
    assert report.status == GoalStatus.ABORTED
    assert report.text == "GlobalPlanner: route calculation failed"


@pytest.mark.parametrize("step", [1, 51], ids=["poll", "at_deadline"])
def test_move_to_reports_replacement(
    skill: UnitreeSkillContainer, navigation: ReplanningAStarPlanner, move_clock: Mock, step: int
) -> None:
    def replace(seconds: float) -> None:
        move_clock.sleep.side_effect = lambda _: navigation._planner.cancel_goal(arrived=True)
        assert skill.move_to(x=3).startswith("Navigation goal reached")

    move_clock.monotonic.side_effect = count(0, step)
    move_clock.sleep.side_effect = replace
    assert skill.move_to(x=3).startswith("Navigation cancelled: replaced by another goal")


def test_move_to_lets_a_long_drive_carry_on(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    move_clock: Mock,
    mocker: MockerFixture,
) -> None:
    poll = mocker.spy(navigation, "get_goal_status")
    cancel = mocker.spy(navigation, "cancel_goal")
    tf = mocker.patch.object(UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock)
    uphill = Transform(translation=Vector3(1.0, 0.0, 2.0))
    tf.return_value.get.side_effect = [Transform(), uphill, Transform(), Transform()]
    move_clock.monotonic.side_effect = [0.0, 99.0, 100.0]
    assert skill.move_to(x=3) == (
        "Navigation is still in progress, 2.0 m from the goal. "
        "Robot is at x=1.00 y=0.00 heading=0deg; goal was x=3.00 y=0.00 heading=0deg."
    )
    cancel.assert_not_called()
    first = poll.call_args.args[0]
    assert navigation.get_goal_status(first).status == GoalStatus.ACTIVE

    # A second call for the same goal takes over from the first.
    move_clock.monotonic.side_effect = count()
    move_clock.sleep.side_effect = lambda _: navigation._planner.cancel_goal(arrived=True)
    assert skill.move_to(x=3).startswith("Navigation goal reached")


@pytest.mark.parametrize("while_driving", [True, False], ids=["wait", "long_drive_answer"])
def test_move_to_cancels_its_goal_when_interrupted(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    move_clock: Mock,
    mocker: MockerFixture,
    while_driving: bool,
) -> None:
    poll = mocker.spy(navigation, "get_goal_status")
    cancel_goal = navigation.cancel_goal
    answered, cancelled = Event(), Event()

    def cancel_after_answer(**kwargs: str) -> bool:
        # The planner may be gone, so the call must not wait for this.
        assert answered.wait(5)
        result = cancel_goal(**kwargs)
        cancelled.set()
        return result

    cancel = mocker.patch.object(navigation, "cancel_goal", side_effect=cancel_after_answer)
    if while_driving:
        move_clock.sleep.side_effect = KeyboardInterrupt
    else:
        move_clock.monotonic.side_effect = [0.0, 100.0]
        skill.tfbuffer.get.side_effect = [Transform(), KeyboardInterrupt]
    with pytest.raises(KeyboardInterrupt):
        skill.move_to(x=3)
    answered.set()
    assert cancelled.wait(5)
    cancel.assert_called_once()
    goal_id = cancel.call_args.kwargs["goal_id"]
    poll.assert_called_once_with(goal_id)
    # A retried set_goal after cancellation must not restart motion.
    navigation.set_goal(PoseStamped(position=[3.0, 0.0, 0.0]), goal_id)
    assert navigation.get_goal_status(goal_id).status == GoalStatus.PREEMPTED


def test_move_to_waits_through_a_long_idle_replan(
    skill: UnitreeSkillContainer, navigation: ReplanningAStarPlanner, move_clock: Mock
) -> None:
    def poll(seconds: float) -> None:
        if move_clock.sleep.call_count == 5:  # One simulated second per poll, idle throughout.
            navigation._planner.cancel_goal(arrived=True)

    move_clock.sleep.side_effect = poll
    assert skill.move_to(x=3).startswith("Navigation goal reached")
