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

"""Dual OpenYAM coordinator and planner through one connection."""

from typing import Any

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import JOINT_TRAJECTORY_TASK_NAME
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoCoordinator,
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.dual_openyam.config import (
    dual_openyam_model_config,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.urdf_manager import UrdfManager

_dual_openyam = dual_openyam_model_config(robot="arm")


def dual_openyam_trajectory_task(*, priority: int = 20) -> TaskConfig:
    return TaskConfig(
        name=JOINT_TRAJECTORY_TASK_NAME,
        type="trajectory",
        joint_names=list(_dual_openyam.joint_names),
        priority=priority,
        params={"start_position_tolerance": 0.05},
    )


def _gripper_tasks() -> list[TaskConfig]:
    return [
        TaskConfig(
            name=f"{side}_arm_gripper",
            type="gripper",
            joint_names=[f"arm/{side}_gripper"],
            priority=20,
        )
        for side in ("left", "right")
    ]


def dual_openyam_control() -> MetaBlueprint:
    """Trajectories and both jaws over the two-bus connection."""
    return autoconnect(
        DamiaoCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[arm_declaration(DualOpenYamConnection)],
            tasks=[dual_openyam_trajectory_task(), *_gripper_tasks()],
            zero_stiffness_joints=[],
        ),
        arm_connection(DualOpenYamConnection),
    ).remappings(arm_remaps(DualOpenYamConnection, DamiaoCoordinator))


def dual_openyam_planner(**kwargs: Any) -> MetaBlueprint:
    """The planner for both arms, with their URDF served to web 3D views.

    The planner puts every link on tf, so UrdfManager leaves joint tf off: a
    link must have one tf parent.

    Args:
        kwargs: More ManipulationModule settings, e.g. ``visualization``.
    """
    return autoconnect(
        ManipulationModule.blueprint(
            model=_dual_openyam,
            gripper_tasks={
                "left_manipulator": "left_arm_gripper",
                "right_manipulator": "right_arm_gripper",
            },
            **kwargs,
        ),
        UrdfManager.blueprint(model=_dual_openyam.model, publish_joint_tf=False),
    )


# No planner here, so UrdfManager puts the joints on tf itself.
coordinator_dual_openyam = autoconnect(
    dual_openyam_control(), UrdfManager.blueprint(model=_dual_openyam.model)
)
dual_openyam_planner_coordinator = autoconnect(dual_openyam_planner(), dual_openyam_control())
