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

"""Run a LeRobot checkpoint on dual OpenYAM with the three collection cameras.

The arms run on the same connection, gains and mass model as the Quest
collection. The operator console page moves each arm to the home saved while
recording, without the planner, and stops the robot. Move home before starting
the policy and stop the policy before moving home: both use the one trajectory
task, and the later command replaces the earlier.
"""

from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoCoordinator,
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    DUAL_OPENYAM_CAMERAS,
    DUAL_OPENYAM_COLLECTION_JOINTS,
    dual_openyam_collection_camera,
)
from dimos.robot.manipulators.dual_openyam.blueprints.learning_home import dual_openyam_arm_home
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_model_config
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.dual_openyam.policy import DualOpenYamLeRobotPolicyModule

_FPS = 30.0

# The policy commands all 14 joints as one trajectory, jaws included, in the
# order and units the collection profiles record. The planner is here because
# the home module asks it for each arm's joints.
dual_openyam_lerobot_rollout = autoconnect(
    DualOpenYamLeRobotPolicyModule.blueprint(
        instance_name="policy",
        joint_names=list(DUAL_OPENYAM_COLLECTION_JOINTS),
        fps=_FPS,
        robot_type="dual_openyam",
        image_width=640,
        image_height=480,
    ),
    autoconnect(
        DamiaoCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[arm_declaration(DualOpenYamConnection)],
            tasks=[joint_trajectory_task(DUAL_OPENYAM_COLLECTION_JOINTS)],
            zero_stiffness_joints=[],
        ),
        arm_connection(DualOpenYamConnection),
    ).remappings(arm_remaps(DualOpenYamConnection, DamiaoCoordinator)),
    ManipulationModule.blueprint(
        model=dual_openyam_model_config(robot="arm"),
        visualization=ViserVisualizationConfig(host="0.0.0.0"),
    ),
    dual_openyam_arm_home(quest_buttons=False),
    *[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS],
)
