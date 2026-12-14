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

"""Behavior tests for the primitive manipulation RPCs and skill adapter."""

from collections.abc import Iterator
from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, call

import pytest
from pytest_mock import MockerFixture

from dimos.control.tasks.trajectory_task.trajectory_task import GuardStop, StopReason
from dimos.manipulation.grasp_verification import GraspVerificationConfig
from dimos.manipulation.manipulation_module import HELD, TARGET
from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    CommandStatus,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSpec,
    MoveResult,
    ObjectBox,
    PlanningGroupInfo,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import PlanningStatus
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_model_config
from dimos.robot.manipulators.openyam.config import make_openyam_model_config
from dimos.robot.manipulators.xarm.config import make_xarm7_model_config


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


def test_move_linear_is_a_line_move_to_the_moved_tip_pose(
    module_factory,
    mocker: MockerFixture,
) -> None:
    module = module_factory()
    _set_groups(module, _model())
    start = PoseStamped(
        frame_id="world",
        position=Vector3(0.3, 0.1, 0.5),
        orientation=Quaternion(0.0, 0.0, 0.6, 0.8),
    )
    module._world_monitor.get_group_ee_pose.return_value = start
    moved = MoveResult(
        PlanResult(PlanStatus.SUCCEEDED, "", _plan()),
        ExecutionResult(ExecutionStatus.ACCEPTED),
        (0.0199999, 0.0, -0.0100001),
        True,
        path="line",
    )
    move = mocker.patch.object(module, "move_to_pose", return_value=moved)

    result = module.move_linear(dx=0.02, dz=-0.01, blocking=False)

    assert result.succeeded
    assert result.delta == (0.02, 0.0, -0.01)
    (target, group), kwargs = move.call_args
    assert group == "tool"
    position = [target.position.x, target.position.y, target.position.z]
    assert position == pytest.approx([0.32, 0.1, 0.49])
    assert target.orientation == start.orientation
    assert kwargs == {
        "path": "line",
        "speed_scale": pytest.approx(0.5),
        "check_collision": True,
        "blocking": False,
        "timeout": None,
    }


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


def test_attach_at_a_group_tip_allows_that_groups_hand(module_factory) -> None:
    module = module_factory()
    model = make_xarm7_model_config(add_gripper=True)
    model.planning_groups = [
        replace(group, joint_names=group.joint_names[::-1]) for group in model.planning_groups
    ]
    _set_groups(module, model)
    module._world_monitor.get_prepared_model.return_value = prepare_robot_model(model)

    module.attach_obstacle("held", "link_tcp")
    module.attach_obstacle("held", "link7")
    module.attach_obstacle("held", "link_tcp", [])

    hand, not_a_tip, explicit = (
        call.args[2] for call in module._world_monitor.attach_obstacle.call_args_list
    )
    assert {"link_tcp", "left_finger", "right_finger"} <= set(hand)
    assert not {"link7", "link_base"} & set(hand)
    assert not_a_tip == [] and explicit == []


BLOCK = ObjectBox((0.5, 0.1, 0.14), (0.04, 0.04, 0.04), surface_top=0.12)


def _gripping(module_factory, attached: object = True):
    """A module with both voxel map filters and the tool tip 2 cm over BLOCK's centre,
    pointing down: turned half round x."""
    module = module_factory()
    _set_groups(module, make_xarm7_model_config(add_gripper=True))
    module.config.gripper_tasks = {"manipulator": "arm_gripper"}
    module._box_filter, module._riding = MagicMock(), MagicMock()
    module._world_monitor.get_link_pose.return_value = PoseStamped(
        position=Vector3(0.5, 0.1, 0.16), orientation=Quaternion(1.0, 0.0, 0.0, 0.0)
    )
    module._world_monitor.add_obstacle.return_value = HELD
    module._world_monitor.attach_obstacle.side_effect = [attached]
    return module


def test_ignore_object_cuts_one_box_round_the_object(module_factory) -> None:
    module = _gripping(module_factory)

    assert module.ignore_object(BLOCK).startswith("object left out of the planner's map")
    name, pose, size = module._box_filter.set_box.call_args.args
    assert name == TARGET
    assert size.to_tuple() == pytest.approx((0.08, 0.08, 0.06))
    assert pose.position.z == pytest.approx(0.15)

    module.ignore_object(ObjectBox(BLOCK.center, BLOCK.size))
    assert module._box_filter.set_box.call_args.args[2].to_tuple() == pytest.approx((0.08,) * 3)


def test_hold_object_rides_the_object_on_the_tool_tip(module_factory) -> None:
    module = _gripping(module_factory)

    answer = module.hold_object(BLOCK)

    assert answer == (
        "holding the object: it rides on link_tcp, out of the map; "
        "the planner keeps it clear of obstacles"
    )
    held = module._world_monitor.add_obstacle.call_args.args[0]
    assert (held.name, held.pose.position.z) == (HELD, pytest.approx(0.145))
    assert held.dimensions == pytest.approx((0.04, 0.04, 0.03))
    assert module._world_monitor.attach_obstacle.call_args.args[:2] == (HELD, "link_tcp")
    name, pose, size, frame = module._riding.ride_box.call_args.args
    assert (name, frame) == (HELD, "link_tcp")
    assert size.to_tuple() == pytest.approx((0.10, 0.10, 0.07))
    assert [pose.position.x, pose.position.y, pose.position.z] == pytest.approx(
        [0.0, 0.0, 0.005], abs=1e-6
    )
    assert module._box_filter.set_box.call_args.args[0] == TARGET


def test_hold_object_without_a_surface_says_only_the_top_is_checked(module_factory) -> None:
    module = _gripping(module_factory)

    answer = module.hold_object(ObjectBox(BLOCK.center, BLOCK.size))

    assert answer.endswith("no surface under it, so the planner checks only its top")


@pytest.mark.parametrize("attached", [False, RuntimeError("No live joint state yet")])
def test_an_object_the_planner_cannot_attach_is_not_left_as_a_static_box(
    module_factory, attached: object
) -> None:
    module = _gripping(module_factory, attached)

    answer = module.hold_object(BLOCK)

    assert answer.endswith("the planner does not check it, so lift it clear before moving sideways")
    assert module._world_monitor.remove_obstacle.call_args_list == [call(HELD), call(HELD)]
    module._riding.ride_box.assert_called_once()


def test_release_object_lets_the_held_and_ignored_boxes_go(module_factory) -> None:
    module = _gripping(module_factory)
    module._world_monitor.remove_obstacle.return_value = False
    module._riding.drop_box.return_value = False
    module._box_filter.clear_box.return_value = False

    assert module.release_object() == "nothing held or ignored"
    module._world_monitor.remove_obstacle.return_value = True
    assert module.release_object() == "released"
    module._riding.drop_box.assert_called_with(HELD)
    module._world_monitor.remove_obstacle.assert_called_with(HELD)
    module._box_filter.clear_box.assert_called_with(TARGET)


def test_holding_needs_the_planner_and_a_gripper_arm(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    assert "exactly one arm with a gripper, not 0" in module.hold_object(BLOCK)
    assert "no arm 'manipulator' with a gripper" in module.hold_object(BLOCK, "manipulator")
    module._world_monitor = None
    assert "needs a motion planner" in module.hold_object(BLOCK)


def test_without_a_voxel_map_the_planner_alone_carries_the_object(module_factory) -> None:
    module = _gripping(module_factory)
    module._box_filter = module._riding = None

    answer = module.hold_object(BLOCK)

    assert answer == "holding the object: the planner keeps it clear of obstacles"
    assert module._world_monitor.attach_obstacle.call_args.args[:2] == (HELD, "link_tcp")
    module._world_monitor.remove_obstacle.reset_mock()
    module._world_monitor.remove_obstacle.return_value = True
    assert module.release_object() == "released"
    module._world_monitor.remove_obstacle.assert_called_with(HELD)


def test_a_turned_object_is_carried_and_cut_turned(module_factory) -> None:
    module = _gripping(module_factory)

    module.hold_object(replace(BLOCK, yaw_deg=90.0))

    held = module._world_monitor.add_obstacle.call_args.args[0]
    assert held.pose.orientation.to_euler().z == pytest.approx(math.pi / 2)
    _, cut, _ = module._box_filter.set_box.call_args.args
    assert cut.orientation.to_euler().z == pytest.approx(math.pi / 2)


def _two_grippers(module_factory):
    """Both arms of the dual OpenYAM have a gripper; each tip is over BLOCK."""
    module = module_factory()
    _set_groups(module, dual_openyam_model_config())
    module.config.gripper_tasks = {"left_manipulator": "clamp_a", "right_manipulator": "clamp_b"}
    module._box_filter, module._riding = MagicMock(), MagicMock()
    module._world_monitor.get_link_pose.return_value = PoseStamped(
        position=Vector3(0.5, 0.1, 0.16), orientation=Quaternion(1.0, 0.0, 0.0, 0.0)
    )
    module._world_monitor.add_obstacle.side_effect = lambda obstacle: obstacle.name
    module._world_monitor.attach_obstacle.return_value = True
    return module


def test_with_two_grippers_each_arm_holds_its_own_object(module_factory) -> None:
    module = _two_grippers(module_factory)
    left, right = "left_manipulator", "right_manipulator"

    assert "name the planning_group" in module.hold_object(BLOCK)
    assert module.hold_object(BLOCK, left).startswith(f"holding the object in {left}: ")
    module.hold_object(BLOCK, right)

    assert [c.args[0] for c in module._riding.ride_box.call_args_list] == [
        f"{HELD}/{left}",
        f"{HELD}/{right}",
    ]
    assert [c.args[0] for c in module._box_filter.set_box.call_args_list] == [
        f"{TARGET}/{left}",
        f"{TARGET}/{right}",
    ]
    module._riding.drop_box.reset_mock()
    module._box_filter.clear_box.reset_mock()
    module._riding.drop_box.return_value = True

    assert module.release_object(left) == "released"
    module._riding.drop_box.assert_called_once_with(f"{HELD}/{left}")
    module._box_filter.clear_box.assert_called_once_with(f"{TARGET}/{left}")
    assert module.release_object(left) == "nothing held or ignored"

    module._box_filter.clear_box.reset_mock()
    assert module.release_object() == "released"
    assert [c.args[0] for c in module._box_filter.clear_box.call_args_list] == [
        f"{TARGET}/{right}",
        TARGET,
    ]


def test_holding_what_was_ignored_moves_its_cut_to_the_arm(module_factory) -> None:
    module = _two_grippers(module_factory)
    left = "left_manipulator"
    module.ignore_object(BLOCK)

    module.hold_object(BLOCK, left)

    module._box_filter.clear_box.assert_called_once_with(TARGET)
    assert module._box_filter.set_box.call_args.args[0] == f"{TARGET}/{left}"


def test_a_dropped_object_leaves_the_planner_and_the_map(module_factory) -> None:
    module = _gripping(module_factory)
    module._set_holding("manipulator", True, 0.3)
    module.hold_object(BLOCK)
    module._drop_watched = {"gripper": "manipulator"}
    module._world_monitor.remove_obstacle.reset_mock()

    stop = GuardStop(StopReason.WATCH, False, {}, ("gripper",))

    assert module._stop_reason(stop) is StopReason.DROPPED
    module._world_monitor.remove_obstacle.assert_called_once_with(HELD)
    module._riding.drop_box.assert_called_once_with(HELD)
    module._box_filter.clear_box.assert_called_once_with(TARGET)
    assert module._held == {}


def test_letting_go_keeps_the_boxes_until_release(module_factory) -> None:
    module = _gripping(module_factory)
    module._set_holding("manipulator", True, 0.3)
    module.hold_object(BLOCK)

    module._set_holding("manipulator", False, 0.9)

    record = module._held["manipulator"]
    assert (record.holding, record.width, record.carried) == (False, None, HELD)
    module.release_object("manipulator")
    assert module._held == {}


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


@pytest.fixture
def skills() -> Iterator[ManipulationSkills]:
    adapter = ManipulationSkills()
    yield adapter
    adapter.stop()


def test_legacy_skill_adapter_delegates_to_primitive_rpcs(
    skills: ManipulationSkills,
    mocker: MockerFixture,
) -> None:
    manipulation = mocker.Mock(spec=ManipulationSpec)
    manipulation.list_planning_groups.return_value = (
        PlanningGroupInfo("tool", ("j0",), "base", "tcp", False),
    )
    manipulation.move_to_joints.return_value = MoveResult(
        PlanResult(PlanStatus.SUCCEEDED, plan=_plan()),
        ExecutionResult(ExecutionStatus.COMPLETED),
        (0.0, 0.0, 0.0),
        True,
        path="joints",
    )
    skills.manipulation = manipulation

    result = skills.move_to_joints("0.25")

    assert "COMPLETED" in result.message
    target, group = manipulation.move_to_joints.call_args.args
    assert group == "tool"
    assert target.name == ["j0"]
    assert target.position == [0.25]
    manipulation.plan_to_joints.assert_not_called()
    manipulation.execute.assert_not_called()


def test_the_pose_skill_moves_in_one_call(
    skills: ManipulationSkills, mocker: MockerFixture
) -> None:
    manipulation = mocker.Mock(spec=ManipulationSpec)
    manipulation.list_planning_groups.return_value = (
        PlanningGroupInfo("tool", ("j0",), "base", "tcp", False),
    )
    manipulation.get_state.return_value = SimpleNamespace(
        groups={"tool": SimpleNamespace(end_effector_pose=PoseStamped(frame_id="world"))}
    )
    manipulation.move_to_pose.return_value = MoveResult(
        PlanResult(PlanStatus.FAILED, "unreachable"), None, (0.0, 0.0, 0.0), True
    )
    skills.manipulation = manipulation

    result = skills.move_to_pose(0.3, 0.0, 0.2)

    assert result.message == "No plan; planner returned FAILED: unreachable"
    (target, group), kwargs = manipulation.move_to_pose.call_args
    assert group == "tool" and kwargs == {"path": "free"}
    assert [target.position.x, target.position.y, target.position.z] == [0.3, 0.0, 0.2]
    manipulation.plan_to_poses.assert_not_called()
    manipulation.execute.assert_not_called()


@pytest.mark.parametrize(
    ("method", "args", "position"),
    [("set_gripper", (0.4,), 0.4), ("open_gripper", (), 1.0), ("close_gripper", (), 0.0)],
)
def test_gripper_skills_wait_until_the_gripper_settles(
    skills: ManipulationSkills,
    mocker: MockerFixture,
    method: str,
    args: tuple[float, ...],
    position: float,
) -> None:
    manipulation = mocker.Mock(spec=ManipulationSpec)
    manipulation.set_gripper_position.return_value = CommandResult(
        CommandStatus.SUCCEEDED, "Gripper settled at 40% open, holding"
    )
    skills.manipulation = manipulation

    result = getattr(skills, method)(*args)

    assert result.message == "Gripper settled at 40% open, holding"
    manipulation.set_gripper_position.assert_called_once_with(position, None, settle=True)


def test_a_group_without_a_tip_moves_to_joints(module_factory, mocker: MockerFixture) -> None:
    module = module_factory()
    _set_groups(
        module,
        _model(
            groups=(
                PlanningGroupDefinition("tool", ("j0",), "base", "tcp"),
                PlanningGroupDefinition("lift", ("j1",), "base"),
            )
        ),
    )
    plan = PlanResult(PlanStatus.SUCCEEDED, plan=_plan())
    mocker.patch.object(module, "plan_to_joints", return_value=plan)
    execute = mocker.patch.object(
        module, "execute", return_value=ExecutionResult(ExecutionStatus.COMPLETED)
    )

    result = module.move_to_joints(JointState(name=["j1"], position=[0.2]), "lift")

    assert result.succeeded and result.path == "joints"
    assert result.end_pose is None and result.position_error is None
    execute.assert_called_once_with(
        blocking=True, timeout=None, plan_id=plan.plan.plan_id, guards=None
    )
    module._world_monitor.get_group_ee_pose.assert_not_called()


def _polled_gripper(module, readback: float | None) -> None:
    """A gripper task without its own settle tracking whose readback stays at ``readback``."""
    module.config.gripper_tasks = {"tool": "arm_gripper"}
    module.config.grasp_verification = GraspVerificationConfig(timeout=0.3, poll_interval=0.01)

    def invoke(task: str, method: str, args: dict | None = None) -> object:
        if method == "set_normalized":
            return True
        if method == "get_normalized":
            return None if readback is None else [readback]
        return None  # no "settled": the readback is polled

    module._control_coordinator.task_invoke.side_effect = invoke


def test_an_open_that_rests_short_of_the_stop_has_settled(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    _polled_gripper(module, 0.9)  # within open_tolerance of fully open

    result = module.set_gripper_position(1.0, "tool", settle=True)

    assert result.succeeded and result.settle is not None
    assert result.settle.settled and result.settle.position == pytest.approx(0.9)
    assert not result.holding


def test_a_gripper_without_readback_is_commanded_but_reports_no_settle(module_factory) -> None:
    module = module_factory()
    _set_groups(module, _model())
    _polled_gripper(module, None)

    result = module.set_gripper_position(0.0, "tool", settle=True)

    assert result.succeeded and "no position readback" in result.message
    assert result.settle is not None and result.settle.position is None
    assert not result.settle.settled and not result.holding
