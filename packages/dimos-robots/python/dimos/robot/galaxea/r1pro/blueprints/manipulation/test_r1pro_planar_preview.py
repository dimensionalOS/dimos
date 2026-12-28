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

"""R1 Pro real-hardware and planar-preview blueprint contracts."""

import os
import platform

import pytest

from dimos.control.connection.mock_base_connection import MockBaseConnection
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import ControlCoordinator, ControlCoordinatorConfig
from dimos.control.tasks.planar_base_trajectory_task.planar_base_trajectory_task import (
    PlanarBaseTrajectoryTaskConfig,
)
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.manipulation.execution_manager import PlanExecutionManager
from dimos.manipulation.manipulation_module import ManipulationModule, ManipulationModuleConfig
from dimos.manipulation.manipulation_spec import ExecutionStatus
from dimos.manipulation.planning.spec.enums import PlanningStatus
from dimos.manipulation.planning.spec.models import GeneratedPlan
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_coordinator import r1pro_control
from dimos.robot.galaxea.r1pro.blueprints.r1pro import r1pro
from dimos.robot.galaxea.r1pro.config import R1PRO_PLANAR_BASE
from dimos.robot.galaxea.r1pro.connection import R1PRO_BASE_JOINTS, R1PRO_UPPER_BODY_JOINTS
from dimos.robot.manipulators.damiao._damiao_native_test_helpers import LocalTransport


def _coordinator_config(blueprint) -> ControlCoordinatorConfig:
    parsed = BlueprintConfigParser(blueprint).parse(environ={})
    atom = next(
        atom for atom in blueprint.active_blueprints if issubclass(atom.module, ControlCoordinator)
    )
    return ControlCoordinatorConfig.model_validate(parsed.module_kwargs(atom.name))


def _manipulation_config(blueprint) -> ManipulationModuleConfig:
    parsed = BlueprintConfigParser(blueprint).parse(environ={})
    atom = next(
        atom for atom in blueprint.active_blueprints if issubclass(atom.module, ManipulationModule)
    )
    return ManipulationModuleConfig.model_validate(parsed.module_kwargs(atom.name))


def _forward(distance: float, duration: float) -> JointTrajectory:
    velocity = [distance / duration, 0.0, 0.0]
    return JointTrajectory(
        joint_names=list(R1PRO_PLANAR_BASE.joint_names),
        points=[
            TrajectoryPoint(time_from_start=0.0, positions=[0.0, 0.0, 0.0], velocities=velocity),
            TrajectoryPoint(
                time_from_start=duration, positions=[distance, 0.0, 0.0], velocities=velocity
            ),
        ],
    )


def test_planar_preview_plans_on_the_planar_base_limits() -> None:
    manipulation = _manipulation_config(r1pro.solidify(choices={"R1ProMode": "planar-preview"}))

    assert manipulation.visualization.backend == "viser"
    assert manipulation.trajectory_parametrization is None
    prepared = prepare_robot_model(manipulation.model)
    assert prepared.joint_space.velocity_limits[:3] == R1PRO_PLANAR_BASE.velocity_limits
    assert prepared.joint_space.acceleration_limits[:3] == R1PRO_PLANAR_BASE.acceleration_limits


@pytest.mark.skipif(
    platform.system() == "Darwin" and bool(os.environ.get("CI")),
    reason="fails because Mac runner oversleeps by a large margin (10ms -> 30-80ms)",
)
def test_planar_preview_drives_its_mock_base_from_a_base_plan(mocker) -> None:
    """A base plan sent the way ManipulationModule sends it moves this blueprint's mock chassis."""
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.start")
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.serve_module_rpc")
    blueprint = r1pro.solidify(choices={"R1ProMode": "planar-preview"})
    config = _coordinator_config(blueprint)
    mock_kwargs = BlueprintConfigParser(blueprint).parse(environ={}).module_kwargs("r1pro")
    coordinator_cls = next(
        atom.module for atom in blueprint.active_blueprints if atom.name == "ControlCoordinator"
    )
    coordinator = coordinator_cls(
        publish_joint_state=False,
        tick_rate=config.tick_rate,
        connections=config.connections,
        tasks=config.tasks,
    )
    mock = MockBaseConnection(**mock_kwargs)
    duration = 0.5
    manipulation = _manipulation_config(blueprint)
    manager = PlanExecutionManager(
        joint_names=manipulation.model.joint_names,
        coordinator=coordinator,
        # How long each wait() below polls before handing back TIMED_OUT.
        default_timeout=duration + PlanarBaseTrajectoryTaskConfig.settle_timeout,
        bindings=manipulation.trajectory_tasks,
    )
    wires = {
        "r1pro_position_command": "position_command",
        "r1pro_velocity_command": "velocity_command",
        "r1pro_joint_state": "joint_state",
        "odometry": "odometry",
    }
    transports = {port: LocalTransport() for port in wires}
    for coordinator_port, mock_port in wires.items():
        coordinator.set_transport(coordinator_port, transports[coordinator_port])
        mock.set_transport(mock_port, transports[coordinator_port])
    mock.start()
    coordinator.start()
    try:
        plan = GeneratedPlan(
            group_ids=("base",),
            trajectory=_forward(0.2, duration=duration),
            status=PlanningStatus.SUCCESS,
        )
        # No limit: the task ends every run itself, failing a base that hasn't arrived by the trajectory's
        # end plus its settle_timeout.
        result = manager.execute(plan)
        while result.status is ExecutionStatus.TIMED_OUT:
            result = manager.wait()
        assert result.status is ExecutionStatus.COMPLETED, result.message
        assert transports["odometry"].sent[-1].x == pytest.approx(
            0.2, abs=PlanarBaseTrajectoryTaskConfig.position_goal_tolerance
        )
    finally:
        manager.close()
        coordinator.stop()
        mock.stop()


def test_real_control_declares_body_velocity_joints_without_position_commands() -> None:
    """The chassis body axes are velocity-only joints on the connection."""
    coordinator = _coordinator_config(r1pro_control().solidify())

    claimed = {joint for task in coordinator.tasks for joint in task.joint_names}
    assert claimed == {*R1PRO_UPPER_BODY_JOINTS, *R1PRO_BASE_JOINTS}

    (declaration,) = coordinator.connections
    assert all(
        declaration.joint_commands[joint] == (Interface.VELOCITY,) for joint in R1PRO_BASE_JOINTS
    )
