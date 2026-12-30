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

"""Behavior tests for unified single- and two-hand WebXR teleoperation."""

from pathlib import Path
from typing import cast

import pytest
from pytest_mock import MockerFixture

from dimos.control.coordinator import TaskConfig
from dimos.control.routing import Routing, StreamBinding
from dimos.control.task import ControlMode, CoordinatorState, JointStateSnapshot
from dimos.control.tasks.pose_target_ik import PinkPoseTargetSolver, PoseTargetIKTaskConfig
from dimos.control.tasks.registry import control_task_registry
from dimos.control.tasks.teleop_ik_task.teleop_ik_task import (
    OperatorHand,
    TeleopHandBinding,
    TeleopIKTask,
    TeleopIKTaskConfig,
    create_task,
)
from dimos.control.teleop_coordinator import TeleopControlCoordinator
from dimos.core.clock import Clock
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.teleop.webxr.controller_types import Buttons


def _robot_model() -> RobotModelConfig:
    return RobotModelConfig(
        model=RobotModel.from_file(Path("fake.urdf")),
        joint_names=["robot/left", "robot/right"],
    )


def _binding(
    hand: str,
    frame: str,
) -> TeleopHandBinding:
    return TeleopHandBinding(
        hand=cast("OperatorHand", hand),
        target_frame=frame,
    )


def _config(bindings: tuple[TeleopHandBinding, ...], *, timeout: float = 0.5) -> TeleopIKTaskConfig:
    return TeleopIKTaskConfig(
        joint_names=("robot/left", "robot/right"),
        robot_model=_robot_model(),
        bindings=bindings,
        timeout=timeout,
    )


def _solver(mocker: MockerFixture) -> PinkPoseTargetSolver:
    solver = mocker.Mock(spec=PinkPoseTargetSolver)
    solver.frame_poses.return_value = {
        "left_tool": PoseStamped(
            position=Vector3(1.0, 0.0, 0.0),
            orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
        ),
        "right_tool": PoseStamped(
            position=Vector3(-1.0, 0.0, 0.0),
            orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
        ),
    }
    solver.step.return_value = JointState(
        name=["robot/left", "robot/right"], position=[0.01, -0.01]
    )
    return solver


def _state(t_now: float = 1.0) -> CoordinatorState:
    return CoordinatorState(
        joints=JointStateSnapshot(joint_positions={"robot/left": 0.0, "robot/right": 0.0}),
        t_now=t_now,
        dt=0.01,
    )


def _buttons(
    *,
    left: bool = False,
    right: bool = False,
) -> Buttons:
    buttons = Buttons()
    buttons.left_grip = left
    buttons.right_grip = right
    return buttons


def test_face_buttons_do_not_engage_arm_teleop(mocker: MockerFixture) -> None:
    task = TeleopIKTask(
        "quest",
        _config((_binding("right", "right_tool"),)),
        solver=_solver(mocker),
    )
    buttons = Buttons()
    buttons.right_primary = True

    task.on_teleop_buttons(buttons, 1.0)
    task.on_right_cartesian_command(_pose(0.5), 1.0)

    assert task.compute(_state()) is None


def _pose(x: float) -> PoseStamped:
    return PoseStamped(
        position=Vector3(x, 0.0, 0.0),
        orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
    )


class _CustomPoseTargetSolver(PinkPoseTargetSolver):
    instances: list["_CustomPoseTargetSolver"] = []

    def __init__(self, config: PoseTargetIKTaskConfig) -> None:
        self.received_config = config
        self.instances.append(self)


@pytest.mark.parametrize(
    ("bindings", "message"),
    [
        ((), "exactly one or two"),
        (
            (
                _binding("left", "left_tool"),
                _binding("right", "right_tool"),
                _binding("left", "third_tool"),
            ),
            "exactly one or two",
        ),
        (
            (_binding("left", "left_tool"), _binding("left", "right_tool")),
            "unique operator hands",
        ),
        (
            (_binding("left", "tool"), _binding("right", "tool")),
            "unique target frames",
        ),
    ],
)
def test_binding_configuration_rejects_invalid_collections(
    mocker: MockerFixture,
    bindings: tuple[TeleopHandBinding, ...],
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        TeleopIKTask("teleop", _config(bindings), solver=_solver(mocker))


def test_single_binding_tracks_relative_controller_motion(mocker: MockerFixture) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config((_binding("right", "right_tool"),)),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(right=True), 1.0)
    task.on_right_cartesian_command(_pose(0.5), 1.0)
    assert task.compute(_state()) is not None

    task.on_right_cartesian_command(_pose(0.7), 1.1)
    output = task.compute(_state(1.1))

    assert output is not None
    target = solver.step.call_args.args[0]["right_tool"]
    assert target.position.x == pytest.approx(-0.8)


def test_bimanual_task_requires_both_hands_and_releases_atomically(
    mocker: MockerFixture,
) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config(
            (
                _binding("left", "left_tool"),
                _binding("right", "right_tool"),
            )
        ),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    task.on_right_cartesian_command(_pose(-0.1), 1.0)
    assert task.compute(_state()) is None

    task.on_teleop_buttons(_buttons(left=True, right=True), 1.1)
    task.on_left_cartesian_command(_pose(0.1), 1.1)
    task.on_right_cartesian_command(_pose(-0.1), 1.1)
    assert task.compute(_state(1.1)) is not None
    assert solver.frame_poses.call_count == 1

    task.on_teleop_buttons(_buttons(left=True, right=False), 1.2)
    assert task.compute(_state(1.2)) is None
    assert not task.is_active()


def test_deadman_reengagement_reseeds_command_from_feedback(
    mocker: MockerFixture,
) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config((_binding("left", "left_tool"),)),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    solver.step.return_value = JointState(name=["robot/left", "robot/right"], position=[0.1, -0.1])
    assert task.compute(_state()) is not None

    task.on_teleop_buttons(_buttons(), 1.1)
    task.on_teleop_buttons(_buttons(left=True), 1.2)
    task.on_left_cartesian_command(_pose(0.2), 1.2)
    solver.step.return_value = JointState(
        name=["robot/left", "robot/right"], position=[0.01, -0.01]
    )
    assert task.compute(_state(1.2)) is not None

    assert solver.reset.call_count >= 1


def test_estop_and_preemption_clear_command_session(mocker: MockerFixture) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config((_binding("left", "left_tool"),)),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    assert task.compute(_state()) is not None

    task.set_estop(True)
    assert not task.is_active()
    task.set_estop(False)
    task.on_teleop_buttons(_buttons(left=True), 1.1)
    task.on_left_cartesian_command(_pose(0.2), 1.1)
    assert task.compute(_state(1.1)) is not None
    assert solver.reset.call_count >= 1

    task.on_preempted("trajectory", frozenset({"robot/left"}))
    assert not task.is_active()


def test_bimanual_timeout_clears_both_sides_and_reengagement_recaptures(
    mocker: MockerFixture,
) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config(
            (
                _binding("left", "left_tool"),
                _binding("right", "right_tool"),
            ),
            timeout=0.2,
        ),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True, right=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    task.on_right_cartesian_command(_pose(-0.1), 1.0)
    assert task.compute(_state(1.0)) is not None

    task.on_left_cartesian_command(_pose(0.2), 1.25)
    assert task.compute(_state(1.25)) is None
    assert not task.is_active()

    task.on_teleop_buttons(_buttons(), 1.3)
    task.on_teleop_buttons(_buttons(left=True, right=True), 1.4)
    task.on_left_cartesian_command(_pose(0.2), 1.4)
    task.on_right_cartesian_command(_pose(-0.2), 1.4)
    assert task.compute(_state(1.4)) is not None
    assert solver.frame_poses.call_count == 2
    assert solver.reset.call_count >= 1


@pytest.mark.parametrize(
    ("bindings", "buttons"),
    [
        ((_binding("left", "left_tool"),), _buttons(left=True)),
        (
            (_binding("left", "left_tool"), _binding("right", "right_tool")),
            _buttons(left=True, right=True),
        ),
    ],
)
def test_stale_deadman_stops_fresh_pose_streams(
    mocker: MockerFixture,
    bindings: tuple[TeleopHandBinding, ...],
    buttons: Buttons,
) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask("teleop", _config(bindings, timeout=0.2), solver=solver)
    task.on_teleop_buttons(buttons, 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    if len(bindings) == 2:
        task.on_right_cartesian_command(_pose(-0.1), 1.0)
    assert task.compute(_state(1.0)) is not None

    task.on_left_cartesian_command(_pose(0.2), 1.25)
    if len(bindings) == 2:
        task.on_right_cartesian_command(_pose(-0.2), 1.25)

    assert task.compute(_state(1.25)) is None
    assert not task.is_active()
    assert solver.step.call_count == 1


def test_fresh_deadman_keeps_pose_stream_active(mocker: MockerFixture) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config((_binding("left", "left_tool"),), timeout=0.2),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    assert task.compute(_state(1.0)) is not None

    task.on_teleop_buttons(_buttons(left=True), 1.15)
    task.on_left_cartesian_command(_pose(0.2), 1.25)

    assert task.compute(_state(1.25)) is not None
    assert task.is_active()


def test_bimanual_step_contains_both_targets(
    mocker: MockerFixture,
) -> None:
    solver = _solver(mocker)
    task = TeleopIKTask(
        "teleop",
        _config(
            (
                _binding("left", "left_tool"),
                _binding("right", "right_tool"),
            )
        ),
        solver=solver,
    )
    task.on_teleop_buttons(_buttons(left=True, right=True), 1.0)
    task.on_left_cartesian_command(_pose(0.1), 1.0)
    task.on_right_cartesian_command(_pose(-0.1), 1.0)

    output = task.compute(_state())

    assert output is not None
    assert set(solver.step.call_args.args[0]) == {
        "left_tool",
        "right_tool",
    }
    assert output.joint_names == ["robot/left", "robot/right"]


def test_factory_constructs_plain_pose_target_solver_by_default(
    mocker: MockerFixture,
) -> None:
    init = mocker.patch.object(PinkPoseTargetSolver, "__init__", return_value=None)
    cfg = TaskConfig(
        name="teleop",
        type="teleop_ik",
        joint_names=["robot/left", "robot/right"],
        params={
            "robot_model": _robot_model(),
            "bindings": [{"hand": "left", "target_frame": "left_tool"}],
        },
    )

    task = create_task(cfg)

    assert type(task._solver) is PinkPoseTargetSolver
    assert task._config.max_joint_velocity_rad_s == 5.0
    assert task._config.joint_velocity_limits_rad_s == {}
    assert task._config.joint_command_filter_cutoff_hz == 5.0
    assert task._config.max_command_tracking_error_deg == 10.0
    assert task._config.feedback_limit_tolerance == 1e-3
    assert init.call_args.args[0].pink == task._config.pink


def test_factory_constructs_fresh_custom_solver_for_each_task() -> None:
    _CustomPoseTargetSolver.instances.clear()
    cfg = TaskConfig(
        name="teleop",
        type="teleop_ik",
        joint_names=["robot/left", "robot/right"],
        params={
            "robot_model": _robot_model(),
            "bindings": [{"hand": "left", "target_frame": "left_tool"}],
            "solver_type": _CustomPoseTargetSolver,
        },
    )

    first = create_task(cfg)
    second = create_task(cfg)

    assert len(_CustomPoseTargetSolver.instances) == 2
    assert first._solver is _CustomPoseTargetSolver.instances[0]
    assert second._solver is _CustomPoseTargetSolver.instances[1]
    assert first._solver is not second._solver
    assert _CustomPoseTargetSolver.instances[0].received_config == first._config


def test_direct_pose_uses_standard_coordinator_port_and_shared_deadman(
    mocker: MockerFixture,
) -> None:
    coordinator = TeleopControlCoordinator()
    emitted: list[PoseStamped] = []
    coordinator.ee_pose_command.subscribe(emitted.append)
    mocker.patch.object(PinkPoseTargetSolver, "__init__", side_effect=AssertionError("no solver"))
    model = RobotModel.from_urdf_string("""
        <robot name="test">
          <link name="robot_base"/><link name="left_link"/><link name="right_link"/>
          <joint name="robot/left" type="revolute">
            <parent link="robot_base"/><child link="left_link"/>
            <limit lower="-1" upper="1" effort="1" velocity="1"/>
          </joint>
          <joint name="robot/right" type="revolute">
            <parent link="robot_base"/><child link="right_link"/>
            <limit lower="-1" upper="1" effort="1" velocity="1"/>
          </joint>
        </robot>
    """).with_fixed_frame("right_tool", "right_link", xyz=(1.0, 2.0, 3.0))
    cfg = TaskConfig(
        name="quest",
        type="teleop_ik",
        joint_names=["robot/left", "robot/right"],
        params={
            "robot_model": RobotModelConfig(
                model=model, joint_names=["robot/left", "robot/right"], base_link="robot_base"
            ),
            "output_mode": "pose",
            "bindings": [{"hand": "right", "target_frame": "right_tool"}],
        },
    )
    try:
        task = coordinator._create_task_from_config(cfg)
        assert isinstance(task, TeleopIKTask)
        task.on_teleop_buttons(_buttons(right=True), 1.0)
        task.on_right_cartesian_command(_pose(3.0), 1.0)
        hold = task.compute(_state())
        assert hold is not None
        assert hold.joint_names == ["robot/left", "robot/right"]
        assert hold.positions == [0.0, 0.0]
        assert hold.mode == ControlMode.SERVO_POSITION
        assert not emitted
        assert hold.post_arbitration is not None
        assert hold.post_arbitration.required_joints == tuple(hold.joint_names)
        hold.post_arbitration.publish()
        assert emitted[-1].frame_id == "robot_base"
        assert emitted[-1].position.x == pytest.approx(1.0)
        task.on_right_cartesian_command(_pose(3.25), 1.1)
        hold = task.compute(_state(1.1))
        assert hold is not None and hold.post_arbitration is not None
        hold.post_arbitration.publish()
        assert emitted[-1].position.x == pytest.approx(1.25)
        task.on_teleop_buttons(_buttons(), 1.2)
        assert task.compute(_state(1.2)) is None
        assert len(emitted) == 2
        task.on_teleop_buttons(_buttons(right=True), 2.0)
        task.on_right_cartesian_command(_pose(3.0), 2.0)
        assert task.compute(_state(2.6)) is None
        assert not task.is_active()
        coordinator.set_estop(True)
        task.on_teleop_buttons(_buttons(right=True), 3.0)
        task.on_right_cartesian_command(_pose(3.0), 3.0)
        # This task is not registered for E-stop notifications; the coordinator
        # still fences its direct pose publication.
        hold = task.compute(_state(3.0))
        assert hold is not None and hold.post_arbitration is not None
        hold.post_arbitration.publish()
        assert len(emitted) == 2
    finally:
        coordinator.stop()


def test_the_registry_has_the_tasks_card() -> None:
    card = control_task_registry.bindings_for("teleop_ik")
    assert card.consumes == (
        StreamBinding("left_cartesian_command", "on_left_cartesian_command", Routing.DIRECT),
        StreamBinding("right_cartesian_command", "on_right_cartesian_command", Routing.DIRECT),
        StreamBinding("teleop_buttons", "on_teleop_buttons", Routing.BROADCAST),
    )


@pytest.mark.parametrize("refresh", ["neither", "pose", "grip"])
def test_operator_deadman_runs_through_a_simulation_pause(
    mocker: MockerFixture, refresh: str
) -> None:
    host = mocker.patch("dimos.control.tasks.teleop_ik_task.teleop_ik_task.time")
    host.monotonic.return_value = 10.0
    task = TeleopIKTask("teleop", _config((_binding("left", "left_tool"),)), solver=_solver(mocker))
    task.bind_clock(Clock(simulated=True))
    task.on_teleop_buttons(_buttons(left=True), 0.0)
    task.on_left_cartesian_command(_pose(0.1), 0.0)
    assert task.compute(_state(0.0)) is not None
    host.monotonic.return_value = 10.65
    if refresh == "pose":
        task.on_left_cartesian_command(_pose(0.2), 0.01)
    if refresh == "grip":
        task.on_teleop_buttons(_buttons(left=True), 0.01)
    assert task.compute(_state(0.01)) is None
    assert not task.is_active()
