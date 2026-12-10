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

"""Behavior tests for the primitive manipulation RPCs."""

from pathlib import Path
from unittest.mock import MagicMock, call

import pytest
from pytest_mock import MockerFixture

from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    PlanStatus,
)
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import PlanningStatus
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_model_config
from dimos.robot.manipulators.openyam.config import make_openyam_model_config


def _model(
    *,
    groups: tuple[PlanningGroupDefinition, ...] = (
        PlanningGroupDefinition("tool", ("j0",), "base", "tcp"),
    ),
    home: list[float] | None = None,
) -> RobotModelConfig:
    joint_names = list(dict.fromkeys(name for group in groups for name in group.joint_names))
    return RobotModelConfig(
        model=RobotModel.from_file(Path("/robot.urdf")),
        joint_names=joint_names,
        base_link="base",
        home_joints=home,
        planning_groups=list(groups),
    )


def _plan() -> GeneratedPlan:
    names = ["j0"]
    return GeneratedPlan(
        group_ids=("tool",),
        status=PlanningStatus.SUCCESS,
        trajectory=JointTrajectory(
            joint_names=names,
            points=[
                TrajectoryPoint(positions=[0.0], time_from_start=0.0),
                TrajectoryPoint(positions=[0.1], time_from_start=1.0),
            ],
        ),
    )


def _set_groups(module, model: RobotModelConfig) -> None:
    module.config.model = model
    module._world_monitor = MagicMock()
    module._world_monitor.planning_groups = PlanningGroupRegistry(model.planning_groups)


def test_move_linear_uses_world_relative_target_and_default_speed(
    module_factory,
    mocker: MockerFixture,
) -> None:
    module = module_factory()
    _set_groups(module, _model())
    generated = _plan()
    generate = mocker.patch.object(module, "generate_cartesian_plan", return_value=generated)
    execute = mocker.patch.object(
        module,
        "execute",
        return_value=ExecutionResult(ExecutionStatus.ACCEPTED),
    )

    result = module.move_linear(dx=0.02, dz=-0.01, blocking=False)

    assert result.succeeded
    targets, config = generate.call_args.args
    start, relative = targets["tool"]
    assert start == Transform.identity()
    assert relative.translation.x == pytest.approx(0.02)
    assert relative.translation.y == pytest.approx(0.0)
    assert relative.translation.z == pytest.approx(-0.01)
    assert generate.call_args.kwargs["check_collision"] is True
    assert generate.call_args.kwargs["speed_scale"] == pytest.approx(0.5)
    execute.assert_called_once_with(blocking=False, timeout=None, plan_id=generated.plan_id)


def _linear_move_ending_at(module_factory, mocker: MockerFixture, end: float):
    """move_linear on a module whose j0 keeps out of (-0.1, 0.1), the path ending at ``end``."""
    module = module_factory()
    _set_groups(module, _model())
    module.config.kinematics = PinkKinematicsConfig(joint_keep_out={"j0": (-0.1, 0.1)})
    module._backend = MagicMock()
    plan = _plan()
    plan.trajectory.points[-1] = TrajectoryPoint(positions=[end], time_from_start=1.0)
    module._backend.plan_cartesian.return_value = plan
    mocker.patch.object(
        module,
        "_resolve_group_plan_start",
        return_value=(MagicMock(), JointState(name=["j0"], position=[0.3])),
    )
    execute = mocker.patch.object(
        module, "execute", return_value=ExecutionResult(ExecutionStatus.ACCEPTED)
    )
    return module.move_linear(dz=-0.05, blocking=False), execute


def test_move_linear_refuses_a_path_ending_in_a_keep_out_band(
    module_factory, mocker: MockerFixture
) -> None:
    result, execute = _linear_move_ending_at(module_factory, mocker, end=0.02)

    assert not result.succeeded
    assert "keep-out" in result.plan.message
    execute.assert_not_called()


def test_move_linear_runs_a_path_ending_outside_the_keep_out_bands(
    module_factory, mocker: MockerFixture
) -> None:
    result, execute = _linear_move_ending_at(module_factory, mocker, end=-0.15)

    assert result.succeeded
    execute.assert_called_once()


def test_get_state_returns_every_group_with_presets(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model(home=[0.3]))
    module.config.gripper_tasks = {"tool": "arm_gripper"}
    module._init_joints = JointState(name=["j0"], position=[-0.2])
    module._world_monitor.current_group_joint_state.return_value = JointState(
        name=["j0"], position=[0.1]
    )
    module._world_monitor.get_group_ee_pose.return_value = None
    module._control_coordinator.task_invoke.return_value = [0.04]

    snapshot = module.get_state()

    group = snapshot.groups["tool"]
    assert group.joints == JointState(name=["j0"], position=[0.1])
    assert group.gripper_position == pytest.approx(0.04)
    assert group.joint_presets["home"].position == [0.3]
    assert group.joint_presets["init"].position == [-0.2]
    module._control_coordinator.task_invoke.assert_called_once_with(
        "arm_gripper", "get_normalized", {}
    )


def test_get_state_skips_gripper_telemetry_without_control_hardware(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module._world_monitor.current_group_joint_state.return_value = JointState(
        name=["j0"], position=[0.1]
    )
    module._world_monitor.get_group_ee_pose.return_value = None

    snapshot = module.get_state()

    assert snapshot.groups["tool"].gripper_position is None
    module._control_coordinator.task_invoke.assert_not_called()


def test_set_gripper_position_routes_normalized_command(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module.config.gripper_tasks = {"tool": "arm_gripper"}
    module._control_coordinator.task_invoke.return_value = True

    result = module.set_gripper_position(0.4, "tool")

    assert result.succeeded
    module._control_coordinator.task_invoke.assert_called_once_with(
        "arm_gripper", "set_normalized", {"values": [0.4]}
    )


def _stopped_arm(module_factory, at: float):
    """A module that waits for joint1 to reach 1.0 rad, with the arm at rest at ``at``."""
    module = module_factory()
    module.config.arrival_tolerance = 0.01
    module.config.arrival_timeout = 5.0
    module.config.arrival_stall_s = 0.2
    module._world_monitor = MagicMock()
    module._world_monitor.get_current_joint_state.return_value = JointState(
        name=["joint1"], position=[at]
    )
    module._dispatched_goal = {"joint1": 1.0}
    return module


def test_an_arm_stopped_far_from_the_trajectory_end_is_reported_at_once(module_factory) -> None:
    module = _stopped_arm(module_factory, at=0.8)
    done = ExecutionResult(ExecutionStatus.COMPLETED, "Trajectory completed")

    result = module._wait_for_arrival(done)

    assert result.status is ExecutionStatus.COMPLETED
    assert result.message == (
        "Trajectory completed. The arm stopped 0.200 short of the trajectory end "
        "and is not moving: something may be in its way"
    )


def test_an_arm_stopped_close_to_the_trajectory_end_has_arrived(module_factory) -> None:
    module = _stopped_arm(module_factory, at=0.97)
    done = ExecutionResult(ExecutionStatus.COMPLETED, "Trajectory completed")

    assert module._wait_for_arrival(done) == done


def test_set_gripper_position_waits_for_the_gripper_and_says_where_it_stopped(
    module_factory,
) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module.config.gripper_tasks = {"tool": "arm_gripper"}
    module.config.gripper_settle_timeout = 2.0
    module.config.gripper_settle_poll = 0.01
    # The fingers close from open and stop on an object, 23% open.
    readings = iter([1.0, 0.8, 0.5, 0.3])

    def invoke(task: str, method: str, args: dict[str, object]) -> object:
        return True if method == "set_normalized" else [next(readings, 0.23)]

    module._control_coordinator.task_invoke.side_effect = invoke

    result = module.set_gripper_position(0.0, "tool")

    assert result.succeeded
    assert result.message == "Gripper set to 0% open; it stopped 23% open"


def test_set_gripper_position_says_when_the_gripper_did_not_move(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module.config.gripper_tasks = {"tool": "arm_gripper"}
    module.config.gripper_settle_timeout = 0.3
    module.config.gripper_settle_poll = 0.01
    # The fingers are pressed on a surface and stay open.
    module._control_coordinator.task_invoke.side_effect = lambda task, method, args: (
        True if method == "set_normalized" else [1.0]
    )

    result = module.set_gripper_position(0.0, "tool")

    assert result.succeeded
    assert result.message == (
        "Gripper set to 0% open; but it did not move and is still 100% open: "
        "something may be blocking the fingers"
    )


def test_openyam_gripper_commands_and_feedback_use_registered_task(module_factory) -> None:
    module = module_factory()
    model = make_openyam_model_config()
    _set_groups(module, model)
    module.config.gripper_tasks = {"manipulator": "openyam_gripper"}
    coordinator = module._control_coordinator
    coordinator.task_invoke.return_value = True

    result = module.set_gripper_position(0.4, "manipulator")

    assert result.succeeded
    coordinator.task_invoke.assert_called_once_with(
        "openyam_gripper", "set_normalized", {"values": [0.4]}
    )
    coordinator.task_invoke.reset_mock()
    coordinator.task_invoke.return_value = [0.4]
    module._world_monitor.current_group_joint_state.return_value = None
    module._world_monitor.get_group_ee_pose.return_value = None

    assert module.get_state().groups["manipulator"].gripper_position == pytest.approx(0.4)
    coordinator.task_invoke.assert_called_once_with("openyam_gripper", "get_normalized", {})


def test_multiple_grippers_route_commands_and_feedback_by_group(module_factory) -> None:
    module = module_factory()
    model = dual_openyam_model_config()
    model.planning_groups.append(PlanningGroupDefinition("both", tuple(model.joint_names), "base"))
    _set_groups(module, model)
    module.config.gripper_tasks = {"left_manipulator": "clamp_a", "right_manipulator": "clamp_b"}
    invoke = module._control_coordinator.task_invoke
    invoke.return_value = True

    assert {info.id: info.has_gripper for info in module.list_planning_groups()} == {
        "left_manipulator": True,
        "right_manipulator": True,
        "both": False,
    }
    assert module.set_gripper_position(0.2, "left_manipulator").succeeded
    assert module.set_gripper_position(0.8, "right_manipulator").succeeded
    assert module.set_gripper_position(0.5).status is CommandStatus.REJECTED
    assert module.set_gripper_position(0.5, "both").status is CommandStatus.REJECTED
    assert invoke.call_args_list == [
        call("clamp_a", "set_normalized", {"values": [0.2]}),
        call("clamp_b", "set_normalized", {"values": [0.8]}),
    ]
    invoke.reset_mock()
    invoke.side_effect = [[0.2], [0.8]]
    module._world_monitor.current_group_joint_state.return_value = None
    module._world_monitor.get_group_ee_pose.return_value = None

    snapshot = module.get_state()

    assert {name: state.gripper_position for name, state in snapshot.groups.items()} == {
        "left_manipulator": 0.2,
        "right_manipulator": 0.8,
        "both": None,
    }
    assert invoke.call_args_list == [
        call("clamp_a", "get_normalized", {}),
        call("clamp_b", "get_normalized", {}),
    ]


def test_unbound_group_does_not_infer_a_gripper_from_registered_tasks(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module._control_coordinator.list_tasks.return_value = ["arm_gripper"]
    module._world_monitor.current_group_joint_state.return_value = None
    module._world_monitor.get_group_ee_pose.return_value = None

    result = module.set_gripper_position(0.4, "tool")

    assert result.status is CommandStatus.REJECTED
    assert not module.list_planning_groups()[0].has_gripper
    assert module.get_state().groups["tool"].gripper_position is None
    module._control_coordinator.task_invoke.assert_not_called()


def test_move_linear_rejects_ambiguous_default_group(module_factory) -> None:
    module = module_factory()
    _set_groups(
        module,
        _model(
            groups=(
                PlanningGroupDefinition("left", ("j0",), "base", "left_tcp"),
                PlanningGroupDefinition("right", ("j1",), "base", "right_tcp"),
            )
        ),
    )

    result = module.move_linear(dx=0.01)

    assert result.plan.status is PlanStatus.AMBIGUOUS_GROUP
    assert result.execution is None


def test_explicit_group_must_support_requested_capability(module_factory) -> None:
    module = module_factory()
    _set_groups(
        module,
        _model(groups=(PlanningGroupDefinition("tool", ("j0",), "base"),)),
    )

    pose_result = module._resolve_pose_group("tool")
    gripper_result = module._resolve_gripper_group("tool")

    assert isinstance(pose_result, CommandResult)
    assert pose_result.message == "Planning group 'tool' is not pose-capable"
    assert isinstance(gripper_result, CommandResult)
    assert gripper_result.message == "Planning group 'tool' is not gripper-capable"


def test_omitted_group_selects_unique_capable_group(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    module.config.gripper_tasks = {"tool": "arm_gripper"}

    result = module._resolve_gripper_group(None)

    assert not isinstance(result, CommandResult)
    assert result.id == "tool"
