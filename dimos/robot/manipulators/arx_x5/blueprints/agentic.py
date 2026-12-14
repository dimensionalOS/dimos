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

"""Two ARX X5 arms with the robot-use API: RoboDojo's rig, or a mock robot.

Both are the standard X5 stack (``basic.py``: the coordinator's joint-trajectory and
gripper tasks, and ManipulationModule) with a connection and the robot-use module
(``X5RobotUseModule``: the robot API with the rig's arms, cameras and description):

* :func:`robodojo_stack`: RoboDojo's Isaac Sim rig. The connection is RoboDojo's policy
  server; the coordinator ticks in lockstep with the simulator's steps. It has no agent:
  ``arx-x5-robodojo-harness`` (``harness.py``) adds the TypeScript agent harness.
* ``arx-x5-mock-mcp``: a mock X5 pair that reports each command back, on the wall clock, with
  McpServer for ``dimos mcp call`` (ManipulationSkills: ``get_robot_state``, ``move_to_pose``,
  ``set_gripper``, ``go_home`` and the rest, each arm a planning group) and the robot API in
  standby. It has no agent. A real X5 driver takes the mock's place.

The robot-use module serves the agent's robot API, segmenting with the SAM 3 module
(``Sam3Segmentation``, in its own environment) and moving through ManipulationModule. SAM 3
needs its checkpoint: ``--sam3segmentation.model-path <folder or hub id>`` on the command
line, or ``SAM3SEGMENTATION__MODEL_PATH`` in the environment.
"""

from __future__ import annotations

from typing import Any

from dimos.agents.mcp.mcp_server import McpServer
from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.core.coordination.blueprints import autoconnect
from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.models.segmentation.sam3 import Sam3Segmentation
from dimos.robot.manipulators.arx_x5.blueprints.basic import X5_ROBOT, x5_coordinator, x5_planner
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_ARM_JOINTS,
    X5_GRIPPER_JOINT,
    opening_to_finger,
    x5_connection_model,
    x5_joint_commands,
)
from dimos.robot.manipulators.arx_x5.localize import x5_localize
from dimos.robot.manipulators.arx_x5.robot_use import X5RobotUseModule
from dimos.simulation.robodojo.connection import RoboDojoConnection
from dimos.simulation.robodojo.rig import CLOCK_START_S

_robot_use_ports = [(X5RobotUseModule, "joint_state", f"{X5_ROBOT}_joint_state")]


def robodojo_stack(
    segmentation: Any = None,
    connection: type[RoboDojoConnection] = RoboDojoConnection,
    **connection_config: Any,
) -> Any:
    """RoboDojo's rig without an agent: connection, coordinator, manipulation, perception, robot API.

    Args:
        segmentation: The segmentation module; default SAM 3, whose ``model_path`` the
            command line or environment sets. Tests swap in ``FakeSam3Segmentation``.
        connection: The connection module; tests swap in ``FakeRoboDojoConnection``.
        connection_config: Its settings.
    """
    return autoconnect(
        x5_coordinator(lockstep=True),
        connection.blueprint(**connection_config).remappings(
            [
                (connection, "position_command", f"{X5_ROBOT}_position_command"),
                (connection, "joint_state", f"{X5_ROBOT}_joint_state"),
            ]
        ),
        x5_planner(lockstep=True),
        Sam3Segmentation.blueprint() if segmentation is None else segmentation,
        x5_localize(),
        X5RobotUseModule.blueprint(step_origin="zero", clock_start_s=CLOCK_START_S).remappings(
            _robot_use_ports
        ),
    )


arx_x5_mock_mcp = autoconnect(
    x5_coordinator(lockstep=False),
    MockJointConnection.blueprint(
        source=X5_ROBOT,
        model=x5_connection_model(),
        joint_commands=x5_joint_commands(),
        initial_positions={
            **{f"{side}_{joint}": 0.0 for side in SIDES for joint in X5_ARM_JOINTS},
            **{f"{side}_{X5_GRIPPER_JOINT}": opening_to_finger(1.0) for side in SIDES},
        },
    ).remappings(
        [
            (MockJointConnection, "position_command", f"{X5_ROBOT}_position_command"),
            (MockJointConnection, "joint_state", f"{X5_ROBOT}_joint_state"),
        ]
    ),
    x5_planner(lockstep=False),
    X5RobotUseModule.blueprint(cameras=[], standby=True).remappings(_robot_use_ports),
    ManipulationSkills.blueprint(),
    McpServer.blueprint(),
)
