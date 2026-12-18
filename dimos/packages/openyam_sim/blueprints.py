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
from dimos.packages.openyam_sim.environment import ARM_TABLE
from dimos.packages.openyam_sim.module import OPENYAM_SIM_JOINTS, OpenYamSim
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.robot.manipulators.damiao.damiao_blueprint import arm_declaration
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT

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
).remappings([(OpenYamCoordinator, "arm_joint_state", "joint_state")])
