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

"""Run a LeRobot checkpoint on dual OpenYAM with the three collection cameras."""

from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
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
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.dual_openyam.policy import DualOpenYamLeRobotPolicyModule

_FPS = 30.0

# The policy commands all 14 joints as one trajectory, jaws included, in the
# order and units the collection profiles record.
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
    *[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS],
)
