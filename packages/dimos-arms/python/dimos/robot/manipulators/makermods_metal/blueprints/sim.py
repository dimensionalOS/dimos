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

"""One Metal on a bench in MuJoCo, with its wrist camera, the objects' true poses
and a voxel map of the bench that the planner avoids and a viewer draws."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.common.blueprints import manipulation_mapping
from dimos.robot.manipulators.damiao.damiao_blueprint import DamiaoCoordinator
from dimos.robot.manipulators.makermods_metal.blueprints.basic import metal_coordinator
from dimos.robot.manipulators.makermods_metal.config import (
    METAL,
    METAL_FINGER_JOINTS,
    METAL_SIM_HOME,
    METAL_SIM_MAP_GRACE,
    METAL_SIM_SELF_FILTER_PADDING,
    METAL_SIM_VOXEL_SIZE,
    METAL_TF_LINKS,
    make_metal_model_config,
)
from dimos.robot.manipulators.makermods_metal.mjcf import make_metal_sim_module_kwargs
from dimos.simulation.engines.mujoco_arm_connection import MujocoArmConnection
from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule

# Every link on tf, so a viewer can draw the arm at its pose.
_MODEL = make_metal_model_config(
    robot="arm", home_joints=METAL_SIM_HOME, tf_extra_links=METAL_TF_LINKS
)

# Trajectories, the jaw (joint7 is open at its lower end), the planner and the
# bench map, on the simulated arm. The map's self filter is the UrdfManager
# that serves the URDF to viewers.
metal_sim = autoconnect(
    MujocoSimModule.blueprint(**make_metal_sim_module_kwargs()),
    metal_coordinator(),
    MujocoArmConnection.blueprint(model=METAL.model, gripper_joint=METAL_FINGER_JOINTS[0]),
    ManipulationModule.blueprint(
        model=_MODEL,
        gripper_tasks={"arm": "metal_gripper"},
        voxel_map_resolution=METAL_SIM_VOXEL_SIZE,
    ),
    manipulation_mapping(
        self_filter_model=_MODEL.model,
        voxel_size=METAL_SIM_VOXEL_SIZE,
        grace_depth=METAL_SIM_MAP_GRACE,
        self_filter_padding=METAL_SIM_SELF_FILTER_PADDING,
    ),
).remappings(
    [
        (MujocoArmConnection, "position_command", "arm_position_command"),
        (DamiaoCoordinator, "arm_joint_state", "joint_state"),
    ]
)
