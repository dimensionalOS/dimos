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

"""
Integration tests for ManipulationModule.

These tests verify the full planning stack on Drake + RRT-Connect and on the
RoboPlan defaults. Each stack is skipped when its library is not installed.
"""

from __future__ import annotations

import importlib.util
from unittest.mock import DEFAULT, MagicMock

import pytest

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.manipulation.manipulation_module import (
    ManipulationModule,
)
from dimos.manipulation.manipulation_spec import ExecutionStatus, OperationStatus
from dimos.manipulation.planning.planners.config import RRTConnectPlannerConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState, TrajectoryStatus
from dimos.robot.manipulators.xarm.config import make_xarm7_model_config

pytestmark = pytest.mark.self_hosted


def _drake_available() -> bool:
    return importlib.util.find_spec("pydrake") is not None


def _roboplan_available() -> bool:
    return importlib.util.find_spec("roboplan") is not None


# Drake + RRT-Connect, and the RoboPlan defaults that shipped blueprints use.
_STACKS = {
    "drake": {"world_backend": "drake", "planner": RRTConnectPlannerConfig()},
    "roboplan": {},
}


def _get_xarm7_config() -> RobotModelConfig:
    return make_xarm7_model_config(add_gripper=False)


@pytest.fixture
def xarm7_config():
    return _get_xarm7_config()


@pytest.fixture
def joint_state_zeros():
    """Create a JointState message with zeros for XArm7."""
    return JointState(
        name=[
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "joint7",
        ],
        position=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        velocity=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        effort=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )


@pytest.fixture(
    params=[
        pytest.param(
            "drake",
            marks=pytest.mark.skipif(not _drake_available(), reason="Drake not installed"),
        ),
        pytest.param(
            "roboplan",
            marks=pytest.mark.skipif(not _roboplan_available(), reason="RoboPlan not installed"),
        ),
    ],
    ids=["drake", "roboplan"],
)
def module(request, xarm7_config):
    """Create a started ManipulationModule with ports disabled."""
    coordinator = MagicMock(spec=ControlCoordinator)
    coordinator.get_joint_positions.return_value = {}
    coordinator.execute_result = TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    def invoke(task: str, method: str, args: dict | None = None):
        if method == "execute":
            return coordinator.execute_result
        if method == "cancel":
            return TrajectoryCancellationResult(TrajectoryCancellationStatus.ALREADY_STOPPED)
        return DEFAULT

    coordinator.task_invoke.return_value = TrajectoryStatus(state=TrajectoryState.COMPLETED)
    coordinator.task_invoke.side_effect = invoke
    mod = ManipulationModule(
        model=xarm7_config,
        planning_timeout=10.0,
        **_STACKS[request.param],
        visualization={"backend": "none"},
    )
    mod._control_coordinator = coordinator
    mod.coordinator_joint_state = None
    mod.voxel_map = None
    mod.objects = None
    try:
        mod.start()
        yield mod
    finally:
        mod.stop()


class TestManipulationModuleIntegration:
    """Integration tests for ManipulationModule on each planning stack."""

    def test_module_initialization(self, module):
        """Test module initializes with a real world."""
        assert module._state == OperationStatus.IDLE
        assert module._world_monitor is not None
        assert module.get_model_config() == module.config.model

    def test_joint_state_sync(self, module, joint_state_zeros):
        """Test joint state synchronization to the world."""
        module._on_joint_state(joint_state_zeros)

        joints = module.get_current_joints()
        assert joints is not None
        assert len(joints) == 7
        assert all(abs(j) < 0.01 for j in joints)

    def test_collision_check(self, module, joint_state_zeros):
        """Test collision checking at a configuration."""
        module._on_joint_state(joint_state_zeros)

        is_free = module.is_collision_free([0.0] * 7)
        assert is_free is True

    def test_plan_to_joints(self, module, joint_state_zeros):
        """Test planning to a joint configuration."""
        module._on_joint_state(joint_state_zeros)

        target = JointState(position=[0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        result = module.plan_to_joints({"manipulator": target})

        assert result.succeeded, result.message
        assert module._state == OperationStatus.HAS_PLAN
        assert module.has_planned_path() is True

        assert module._pending_plan is not None
        assert len(module._pending_plan.trajectory.points) > 1
        assert module._pending_plan.trajectory.duration > 0
        assert module._pending_plan.group_ids == ("manipulator",)

    def test_plan_to_explicit_joint_target(self, module, joint_state_zeros):
        """Test planning to an explicit planning-group joint target."""
        module._on_joint_state(joint_state_zeros)

        result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})

        assert result.succeeded, result.message
        assert module._state == OperationStatus.HAS_PLAN
        assert module._pending_plan is not None
        assert module._pending_plan.group_ids == ("manipulator",)
        assert module.has_planned_path() is True
        assert module._pending_plan.trajectory.points

    def test_add_and_remove_obstacle(self, module, joint_state_zeros):
        """Test adding and removing obstacles."""
        module._on_joint_state(joint_state_zeros)

        pose = Pose(
            position=Vector3(0.5, 0.0, 0.3),
            orientation=Quaternion(),  # default is identity (w=1)
        )
        obstacle_id = module.add_obstacle("test_box", pose, "box", [0.1, 0.1, 0.1])

        assert obstacle_id != ""
        assert obstacle_id is not None

        removed = module.remove_obstacle(obstacle_id)
        assert removed is True

    def test_model_info(self, module):
        """Test getting model information."""
        info = module.get_model_info()

        assert len(info["joint_names"]) == 7
        groups = info["planning_groups"]
        assert len(groups) == 1
        assert groups[0].id == "manipulator"
        assert groups[0].tip_frame == "link7"

        all_groups = module.list_planning_groups()
        assert [group.id for group in all_groups] == ["manipulator"]

    def test_ee_pose(self, module, joint_state_zeros):
        """Test getting end-effector pose."""
        module._on_joint_state(joint_state_zeros)

        pose = module.get_ee_pose()

        assert pose is not None
        assert pose == module.get_state().groups["manipulator"].end_effector_pose

    def test_trajectory_uses_canonical_names(self, module, joint_state_zeros):
        """Test that execution preserves canonical model joint names."""
        module._on_joint_state(joint_state_zeros)

        result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})
        assert result.succeeded, result.message

        assert module._pending_plan is not None
        assert module.execute().status is ExecutionStatus.COMPLETED
        trajectory = _executed(module._control_coordinator)

        assert trajectory.joint_names == module.config.model.joint_names


class TestCoordinatorIntegration:
    """Test coordinator integration with mocked RPC client."""

    def test_execute_with_mock_coordinator(self, module, joint_state_zeros):
        """Test execute sends trajectory to coordinator."""
        module._on_joint_state(joint_state_zeros)

        result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})
        assert result.succeeded, result.message

        result = module.execute()

        assert result.status is ExecutionStatus.COMPLETED
        assert module._state == OperationStatus.IDLE

        # Verify coordinator was called
        trajectory = _executed(module._control_coordinator)
        assert trajectory is not None

        assert len(trajectory.points) > 1
        assert trajectory.joint_names == module.config.model.joint_names

    def test_execute_rejected_by_coordinator(self, module, joint_state_zeros):
        """Test handling of coordinator rejection."""
        module._on_joint_state(joint_state_zeros)

        plan_result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})
        assert plan_result.succeeded, plan_result.message

        module._control_coordinator.execute_result = TrajectoryExecutionResult(
            TrajectoryExecutionStatus.INVALID_TRAJECTORY
        )

        result = module.execute()

        assert result.status is ExecutionStatus.REJECTED
        assert module._state == OperationStatus.IDLE
        assert "rejected" in module._error_message.lower()

    def test_state_transitions_during_execution(self, module, joint_state_zeros):
        """Test state transitions during plan and execute."""
        assert module._state == OperationStatus.IDLE

        module._on_joint_state(joint_state_zeros)

        # Plan - should go through PLANNING -> HAS_PLAN
        result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})
        assert result.succeeded, result.message
        assert module._state == OperationStatus.HAS_PLAN

        assert module.clear_planned_path().succeeded
        assert not module.has_planned_path()
        assert module.execute().status is ExecutionStatus.NO_PLAN

        # Plan again
        result = module.plan_to_joints({"manipulator": JointState(position=[0.05] * 7)})
        assert result.succeeded, result.message

        # Execute - should go to EXECUTING then IDLE
        assert module.execute(blocking=False).status is ExecutionStatus.ACCEPTED
        assert module._state == OperationStatus.EXECUTING
        assert module.wait_for_execution().status is ExecutionStatus.COMPLETED
        assert module._state == OperationStatus.IDLE


def _executed(coordinator):
    """The trajectory the joint trajectory task was asked to execute, or None."""
    for invocation in coordinator.task_invoke.call_args_list:
        if invocation.args[1] == "execute":
            return invocation.args[2]["trajectory"]
    return None
