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

"""A simulated OpenYAM on a table, run by the same coordinator as coordinator-openyam: trajectories and the jaw, over the streams the real arm's connection has."""

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.packages.openyam_sim.dual import DualOpenYamArmSim
from dimos.packages.openyam_sim.environment import ARM_TABLE, DUAL_ARM_TABLE
from dimos.packages.openyam_sim.module import OPENYAM_SIM_JOINTS, OPENYAM_SOURCE, OpenYamSim
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.protocol.tf.static_tf_publisher import StaticTfPublisher
from dimos.robot.manipulators.damiao.damiao_blueprint import DamiaoCoordinator, arm_declaration
from dimos.robot.manipulators.dual_openyam.blueprints.basic import dual_openyam_trajectory_task
from dimos.robot.manipulators.dual_openyam.config import (
    DUAL_OPENYAM_SIDES,
    dual_openyam_model_config,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.openyam.config import make_openyam_model_config
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
from dimos.robot.urdf_manager import UrdfManager

_OPENYAM_URDF = make_openyam_model_config(robot="arm").model


class OpenYamUrdfOnSim(StaticTfPublisher):
    """Puts the URDF's base on the simulated arm's base (the same link), so a renderer drawing the URDF draws it where the sim has it."""

    def transforms(self) -> list[Transform]:
        return [
            Transform(
                frame_id=f"{OPENYAM_SOURCE}/base_link",
                child_frame_id=_OPENYAM_URDF.load().root_link,
            )
        ]


openyam_sim = autoconnect(
    MujocoSim.blueprint(env=ARM_TABLE),
    on_mount(
        OpenYamSim.blueprint(attached_to=ARM_TABLE.mounts.arm.name).remappings(
            [(OpenYamSim, "position_command", "arm_position_command")]
        ),
        ARM_TABLE.mounts.arm,
        # Where the real arm's connection has them, so what drives or reads one drives or reads this.
        shared={"arm_position_command", "joint_state"},
    ),
    # coordinator-openyam's, declared against the real connection, which the sim stands in for.
    OpenYamCoordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[arm_declaration(OpenYamConnection)],
        tasks=[
            joint_trajectory_task(list(OPENYAM_SIM_JOINTS)),
            # joint7 is open at its lower end.
            TaskConfig(
                name="arm_gripper",
                type="gripper",
                joint_names=[OPENYAM_GRIPPER_JOINT],
                priority=20,
                params={"open_at": "lower"},
            ),
        ],
    ),
    # The arm's URDF posed from the coordinator's joint state, served to renderers, as openarm-connection-control does.
    UrdfManager.blueprint(model=_OPENYAM_URDF),
    OpenYamUrdfOnSim.blueprint(),
).remappings([(OpenYamCoordinator, "arm_joint_state", "joint_state")])


_DUAL_OPENYAM_URDF = dual_openyam_model_config(robot="arm").model


class DualOpenYamUrdfOnSim(StaticTfPublisher):
    """Puts the dual URDF's base where the simulated left arm's base has it: the URDF mounts that arm 0.31 m to its +y, as the table's spawn points are apart."""

    def transforms(self) -> list[Transform]:
        left_mount = next(
            joint for joint in _DUAL_OPENYAM_URDF.load().joints if joint.child_link == "left_base"
        )
        x, y, z = left_mount.origin_xyz
        return [
            Transform(
                translation=Vector3(-x, -y, -z),
                frame_id="left/base_link",
                child_frame_id=_DUAL_OPENYAM_URDF.load().root_link,
            )
        ]


# coordinator-dual-openyam on two simulated arms, one per spawn point of the dual table; the pair answers its one position_command and reports on its one joint_state, as the real dual connection does.
dual_openyam_sim = autoconnect(
    MujocoSim.blueprint(env=DUAL_ARM_TABLE),
    *(
        on_mount(
            DualOpenYamArmSim.blueprint(
                attached_to=getattr(DUAL_ARM_TABLE.mounts, side).name, side=side
            ).remappings([(DualOpenYamArmSim, "position_command", "arm_position_command")]),
            getattr(DUAL_ARM_TABLE.mounts, side),
            shared={"arm_position_command", "joint_state"},
        )
        for side in DUAL_OPENYAM_SIDES
    ),
    # coordinator-dual-openyam's, declared against the real dual connection, which the pair stands in for.
    DamiaoCoordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[arm_declaration(DualOpenYamConnection)],
        tasks=[
            dual_openyam_trajectory_task(),
            *[
                TaskConfig(
                    name=f"{side}_arm_gripper",
                    type="gripper",
                    joint_names=[f"arm/{side}_gripper"],
                    priority=20,
                )
                for side in DUAL_OPENYAM_SIDES
            ],
        ],
        zero_stiffness_joints=[],
    ),
    UrdfManager.blueprint(model=_DUAL_OPENYAM_URDF),
    DualOpenYamUrdfOnSim.blueprint(),
).remappings([(DamiaoCoordinator, "arm_joint_state", "joint_state")])
