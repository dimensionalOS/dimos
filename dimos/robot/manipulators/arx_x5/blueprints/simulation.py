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

"""RoboDojo's two ARX X5 arms, simulated by RoboDojo in Isaac Sim.

RoboDojo runs the scene and the robot; start its eval of one task with the dimos policy
first (see dimos/simulation/robodojo/README.md), then:

    dimos --simulation robodojo run dual-x5-robodojo-sim

The runner's zenoh endpoint defaults to tcp/127.0.0.1:7449, or ROBODOJO_ENDPOINT; when it
runs elsewhere, set both ``--robodojoconnection.address`` and
``--robodojosimmodule.address``.
"""

from __future__ import annotations

from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.module import ModuleBase
from dimos.core.stream import In, Out
from dimos.manipulation.grasping.grasp_gen_x.module import GraspGenXModule
from dimos.manipulation.grasping.heuristic_grasp import HeuristicGraspModule
from dimos.manipulation.manipulation_localize import ManipulationLocalize
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.localize.types import LocalizeParams
from dimos.robot.manipulators.arx_x5.config import (
    DUAL_X5_ARM_JOINTS,
    DUAL_X5_GRIPPER_TASKS,
    DUAL_X5_SIDES,
    X5_GRASP_FRAME_TO_TCP,
    X5_GRIPPER_SWEEP_VOLUME,
    X5_JOINT_SPEED_RAD_S,
    dual_x5_coordinator_connection,
    dual_x5_model_config,
)
from dimos.simulation.robodojo.robodojo_connection import RoboDojoConnection
from dimos.simulation.robodojo.robodojo_sim_module import RoboDojoSimModule
from dimos.visualization.rerun.bridge import RerunBridgeModule


class DualX5Coordinator(ControlCoordinator):
    """Joint targets out to RoboDojo's robot named "arm", and its joints in, through
    ``RoboDojoConnection``."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


# The connection module's ports, onto the coordinator's ports for the robot named "arm".
DUAL_X5_REMAPS: list[tuple[type[ModuleBase], str, str]] = [
    (RoboDojoConnection, "position_command", "arm_position_command"),
    (RoboDojoConnection, "joint_state", "arm_joint_state"),
]


def dual_x5_coordinator() -> MetaBlueprint:
    """Run planned joint trajectories on RoboDojo's two arms and open and close their
    grippers, through ``RoboDojoConnection``.

    The coordinator names the joints ``arm/left_joint1`` ... ``arm/right_joint6`` and
    ``arm/left_gripper``, ``arm/right_gripper``; a planner driving it uses
    ``dual_x5_model_config(robot="arm")`` and ``gripper_tasks=DUAL_X5_GRIPPER_TASKS``.
    """
    return autoconnect(
        DualX5Coordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[dual_x5_coordinator_connection()],
            # RoboDojo sends its state every 0.2 s while it waits for a target, and Isaac
            # can step slower than that; only a longer gap is a stall.
            reading_timeout_s=5.0,
            tasks=[
                joint_trajectory_task(
                    [f"arm/{joint}" for joint in DUAL_X5_ARM_JOINTS],
                    # The task holds a joint to 1 rad/s unless told the arm's limit: a
                    # trajectory planned faster would play back slower than planned.
                    velocity_limits=dict.fromkeys(
                        [f"arm/{joint}" for joint in DUAL_X5_ARM_JOINTS], X5_JOINT_SPEED_RAD_S
                    ),
                ),
                *[
                    TaskConfig(
                        name=DUAL_X5_GRIPPER_TASKS[f"{side}_manipulator"],
                        type="gripper",
                        # 0 closed, 1 open.
                        joint_names=[f"arm/{side}_gripper"],
                        priority=20,
                    )
                    for side in DUAL_X5_SIDES
                ],
            ],
        ),
        RoboDojoConnection.blueprint(),
    ).remappings(DUAL_X5_REMAPS)


dual_x5_robodojo_sim = autoconnect(
    ManipulationModule.blueprint(
        gripper_tasks=dict(DUAL_X5_GRIPPER_TASKS),
        model=dual_x5_model_config(robot="arm"),
        planning_timeout=10.0,
        visualization={"backend": "viser"},
        # Straight-line moves at the arm's limits too, unless the caller asks for less.
        linear_speed_scale=1.0,
        # Isaac runs slower than the wall clock: execute returns once the arms are there.
        arrival_tolerance=0.01,
        arrival_timeout=60.0,
        # RoboDojo stops stepping once the arms are at rest, and then sends the same
        # reading again and again.
        arrival_stall_s=5.0,
    ),
    # Grasps from an object's point cloud, e.g. ManipulationLocalize.get_pointcloud.
    HeuristicGraspModule.blueprint(),
    # The same, from a learned model: grasps from any direction, for either arm's gripper.
    GraspGenXModule.blueprint(
        gripper=X5_GRIPPER_SWEEP_VOLUME, grasp_frame_to_tcp=X5_GRASP_FRAME_TO_TCP
    ),
    RoboDojoSimModule.blueprint(),
    # RoboDojo's head camera is fixed, so every sighting comes from one view.
    ManipulationLocalize.blueprint(world_frame="world", params=LocalizeParams(min_views=1)),
    dual_x5_coordinator(),
    RerunBridgeModule.blueprint(),
)
