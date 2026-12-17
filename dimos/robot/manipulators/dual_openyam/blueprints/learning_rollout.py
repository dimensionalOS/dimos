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

"""Dual OpenYAM rollout of a LeRobot policy trained on the collection's three D405s."""

from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoCoordinator,
    arm_connection,
    arm_declaration,
    arm_remaps,
    robot_cameras,
)
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    DUAL_OPENYAM_CAMERAS,
    DUAL_OPENYAM_COLLECTION_JOINTS,
    dual_openyam_collection_camera,
)
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_model_config
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.urdf_manager import UrdfManager

DUAL_OPENYAM_ROLLOUT_FPS = 30.0
DUAL_OPENYAM_ROLLOUT_ACTION_HORIZON = 25


def dual_openyam_rollout_control() -> MetaBlueprint:
    """One trajectory task over both arms and both jaws, in the collection's joint order."""
    return autoconnect(
        DamiaoCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[arm_declaration(DualOpenYamConnection)],
            tasks=[joint_trajectory_task(DUAL_OPENYAM_COLLECTION_JOINTS)],
            zero_stiffness_joints=[],
        ),
        arm_connection(DualOpenYamConnection),
    ).remappings(arm_remaps(DualOpenYamConnection, DamiaoCoordinator))


def build_dual_openyam_rollout(
    *,
    checkpoint: str | None = None,
    task: str | None = None,
    device: str | None = None,
    action_horizon: int = DUAL_OPENYAM_ROLLOUT_ACTION_HORIZON,
) -> MetaBlueprint:
    """The policy sees ``<camera>_color_image`` as ``observation.images.<camera>``."""
    return autoconnect(
        LeRobotPolicyModule.blueprint(
            instance_name="policy",
            **({"policy_path": checkpoint} if checkpoint is not None else {}),
            **({"task": task} if task is not None else {}),
            device=device,
            joint_names=list(DUAL_OPENYAM_COLLECTION_JOINTS),
            fps=DUAL_OPENYAM_ROLLOUT_FPS,
            robot_type="dual_openyam",
            image_width=640,
            image_height=480,
            action_horizon=action_horizon,
        ),
        dual_openyam_rollout_control(),
        UrdfManager.blueprint(model=dual_openyam_model_config(robot="arm").model),
        robot_cameras(
            autoconnect(*[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS])
        ),
    )


dual_openyam_lerobot_rollout = autoconnect(build_dual_openyam_rollout())
