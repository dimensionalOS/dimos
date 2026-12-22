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

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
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

    def fail_turn(goal: PoseStamped) -> bool:
        set_goal(goal)
        # Exercise both immediate cancellation and exhaustion of real retries.
        for _ in range(attempts):
            planner._handle_stop_message(stop_message, planner._plan_id)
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
        if seconds == 1.0:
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


@pytest.mark.parametrize(
    "second_x, during_search", [(5.0, True), (3.0, False)], ids=["during_search", "at_deadline"]
)
def test_move_to_reports_replaced_goal_when_superseded(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    mocker: MockerFixture,
    second_x: float,
    during_search: bool,
) -> None:
    planner = navigation._planner
    start = mocker.patch.object(LocalPlanner, "start_planning")
    tfbuffer = mocker.patch.object(
        UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock
    )
    tfbuffer.return_value.get.return_value = Transform(
        translation=Vector3(1.0, 1.0, 0.3), child_frame_id="base_link"
    )
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = count(0, 51)
    second_result: str | None = None

    def search(goal: PoseStamped, odom: PoseStamped | None) -> Path:
        nonlocal second_result
        if during_search and planner._plan_id == 1:
            assert not skill._goal_lock.locked()
            second_result = skill.move_to(x=second_x, y=1.0)
        return Path()

    def on_sleep(seconds: float) -> None:
        nonlocal second_result
        if planner._plan_id == 1 and seconds == 0.1:
            second_result = skill.move_to(x=second_x, y=1.0)
        elif planner._plan_id == 2 and planner._current_goal is not None:
            tfbuffer.return_value.get.return_value = Transform(
                translation=Vector3(second_x, 1.0, 0.3), child_frame_id="base_link"
            )
            planner._handle_stop_message("arrived", planner._plan_id)

    mocker.patch.object(planner, "_calculate_path", side_effect=search)
    clock.sleep.side_effect = on_sleep
    frames = mocker.spy(planner.goal_reached, "on_next")

    first_result = skill.move_to(x=3.0, y=1.0)

    assert start.call_count == (1 if during_search else 2)
    # No unkeyed cancellation for a polled goal. A new stream waiter could consume it.
    assert [call.args[0].data for call in frames.call_args_list] == [True]
    assert first_result == (
        "Navigation cancelled: replaced by a newer goal. "
        f"Robot is at x={second_x:.2f} y=1.00 heading=0deg; goal was x=3.00 y=1.00 heading=0deg."
    )
    assert second_result == (
        "Navigation goal reached. "
        f"Robot is at x={second_x:.2f} y=1.00 heading=0deg; goal was x={second_x:.2f} y=1.00 heading=0deg."
    )


@pytest.mark.parametrize(
    "mode, expected_reason",
    [
        ("timeout", "UnitreeSkillContainer.move_to: navigation timed out"),
        ("idle", "UnitreeSkillContainer.move_to: planner stayed idle"),
        ("interrupt", "UnitreeSkillContainer.move_to: navigation interrupted"),
    ],
)
def test_move_to_cancels_goal_when_giving_up(
    skill: UnitreeSkillContainer,
    navigation: ReplanningAStarPlanner,
    mocker: MockerFixture,
    mode: str,
    expected_reason: str,
) -> None:
    planner = navigation._planner
    pose = Transform(translation=Vector3(1.0, 1.0, 0.3), child_frame_id="base_link")
    mocker.patch.object(planner, "_calculate_path", return_value=Path())
    mocker.patch.object(LocalPlanner, "start_planning")
    tfbuffer = mocker.patch.object(
        UnitreeSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock
    )
    tfbuffer.return_value.get.return_value = pose
    clock = mocker.patch.object(unitree_skill_container, "time")
    clock.monotonic.side_effect = [0.0, 101.0] if mode == "timeout" else count()

    def on_sleep(seconds: float) -> None:
        if seconds == 1.0 and mode != "idle":
            planner._local_planner._change_state("path_following")
        elif mode == "interrupt":
            raise RuntimeError("caller aborted")

    clock.sleep.side_effect = on_sleep

    if mode == "timeout":
        result = skill.move_to(x=2, relative=True)
        assert result == (
            "Navigation timed out. "
            "Robot is at x=1.00 y=1.00 heading=0deg; goal was x=3.00 y=1.00 heading=0deg."
        )
    elif mode == "idle":
        assert skill.move_to(x=2, relative=True).startswith("Navigation was cancelled or failed.")
    else:
        with pytest.raises(RuntimeError, match="caller aborted"):
            skill.move_to(x=2, relative=True)

    assert navigation.get_state() == NavigationState.IDLE
    assert navigation.is_goal_cancelled()
    assert navigation.get_goal_cancel_reason() == expected_reason
