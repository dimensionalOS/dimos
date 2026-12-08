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

"""Dual OpenYAM LeRobot checkpoint blended with keyboard EEF teleoperation.

The recipe of ``xarm/blueprints/policy_teleop_sim.py`` on the dual OpenYAM
rollout stack: the keyboard twist task is the operator source, the joint
trajectory task the checkpoint commands is the policy source, and
``policy_teleop`` blends them. The keyboard moves the left arm's grasp frame;
the right arm and both jaws have no operator source, so the policy alone
commands them.
"""

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.robot.manipulators.common.blueprints import policy_teleop_task
from dimos.robot.manipulators.common.topics import EEF_TWIST_TASK_NAME
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoTwistCoordinator,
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
from dimos.robot.manipulators.dual_openyam.config import (
    dual_openyam_arm_joints,
    dual_openyam_model_config,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.dual_openyam.policy import DualOpenYamLeRobotPolicyModule
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule

_FPS = 30.0
_OPERATOR_SIDE = "left"


def _make_dual_openyam_policy_teleop(alpha: float) -> MetaBlueprint:
    model = dual_openyam_model_config(robot="arm")
    operator = TaskConfig(
        name=EEF_TWIST_TASK_NAME,
        type="eef_twist",
        joint_names=[f"arm/{name}" for name in dual_openyam_arm_joints(_OPERATOR_SIDE)],
        priority=10,
        params={"robot_model": model, "target_frame": f"{_OPERATOR_SIDE}_grasp_frame"},
    )
    policy = joint_trajectory_task(DUAL_OPENYAM_COLLECTION_JOINTS)
    return autoconnect(
        DualOpenYamLeRobotPolicyModule.blueprint(
            instance_name="policy",
            joint_names=list(DUAL_OPENYAM_COLLECTION_JOINTS),
            fps=_FPS,
            robot_type="dual_openyam",
            image_width=640,
            image_height=480,
        ),
        autoconnect(
            DamiaoTwistCoordinator.blueprint(
                instance_name="ControlCoordinator",
                connections=[arm_declaration(DualOpenYamConnection)],
                tasks=[
                    operator,
                    policy,
                    policy_teleop_task(
                        DUAL_OPENYAM_COLLECTION_JOINTS,
                        operator_tasks=[operator.name],
                        policy_tasks=[policy.name],
                        alpha=alpha,
                    ),
                ],
                zero_stiffness_joints=[],
            ),
            arm_connection(DualOpenYamConnection),
        ).remappings(arm_remaps(DualOpenYamConnection, DamiaoTwistCoordinator)),
        KeyboardTeleopModule.blueprint(),
        ManipulationModule.blueprint(
            model=model,
            visualization=ViserVisualizationConfig(host="0.0.0.0"),
        ),
        dual_openyam_arm_home(quest_buttons=False),
        *[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS],
    )


dual_openyam_policy_teleop = autoconnect(_make_dual_openyam_policy_teleop(0.5))
dual_openyam_policy_teleop_human = autoconnect(_make_dual_openyam_policy_teleop(0.0))
dual_openyam_policy_teleop_policy = autoconnect(_make_dual_openyam_policy_teleop(1.0))
