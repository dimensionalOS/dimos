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

"""RoboLab's DROID robot, simulated by NVIDIA RoboLab in Isaac Sim.

RoboLab runs the scene and the robot; start its runner first
(dimos/simulation/robolab/runner/run.py), then:

    dimos --simulation robolab run droid-robolab-sim

The runner's zenoh endpoint defaults to tcp/127.0.0.1:7448, or ROBOLAB_ENDPOINT; when it
runs elsewhere, set both ``--robolabconnection.address`` and
``--robolabsimmodule.address``.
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
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.localize.types import LocalizeParams
from dimos.robot.manipulators.droid.config import (
    DROID_GRASP_FLOOR,
    DROID_GRASP_FRAME_TO_TCP,
    DROID_GRIPPER_OPENING,
    DROID_GRIPPER_SWEEP_VOLUME,
    DROID_GRIPPER_TASK,
    DROID_HOME_TOOL_ORIENTATION,
    DROID_JOINTS,
    DROID_PAD_WIDTH,
    DROID_PALM_BEHIND_TCP,
    DROID_SHOULDER_KEEP_OUT,
    droid_coordinator_connection,
    make_droid_model_config,
)
from dimos.simulation.robolab.robolab_connection import RoboLabConnection
from dimos.simulation.robolab.robolab_sim_module import RoboLabSimModule
from dimos.visualization.rerun.bridge import RerunBridgeModule

# RoboLab's camera (fx = 500 px) looks down at about 25 degrees from a metre away. One
# pixel is then 6 mm of an object's top, front to back, and the far edge of the top is
# all that shows where the object ends: each pixel eroded there moves a grasp 3 mm
# toward the camera. The depth is exact, so the least erosion is enough.
_MASK_ERODE_MAX_PX = 1.0


class DroidCoordinator(ControlCoordinator):
    """Joint targets out to RoboLab's DROID robot named "arm", and its joints in,
    through ``RoboLabConnection``."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


# The connection module's ports, onto the coordinator's ports for the robot named "arm".
DROID_REMAPS: list[tuple[type[ModuleBase], str, str]] = [
    (RoboLabConnection, "position_command", "arm_position_command"),
    (RoboLabConnection, "joint_state", "arm_joint_state"),
]


def droid_coordinator() -> MetaBlueprint:
    """Run planned joint trajectories on RoboLab's DROID robot and open and close its
    gripper, through ``RoboLabConnection``.

    The coordinator names the joints ``arm/panda_joint1`` ... and ``arm/finger_joint``; a
    planner driving it uses ``make_droid_model_config(robot="arm")`` and
    ``gripper_tasks={"manipulator": "arm_gripper"}``.
    """
    joints = [f"arm/{joint}" for joint in DROID_JOINTS]
    return autoconnect(
        DroidCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[droid_coordinator_connection()],
            # RoboLab sends its state every 0.2 s while it waits for a target, and Isaac
            # can step slower than that; only a longer gap is a stall.
            reading_timeout_s=5.0,
            tasks=[
                joint_trajectory_task(joints),
                TaskConfig(
                    name=DROID_GRIPPER_TASK,
                    type="gripper",
                    joint_names=[joints[-1]],
                    priority=20,
                    # finger_joint is 0 open, pi/4 closed.
                    params={"open_at": "lower"},
                ),
            ],
        ),
        RoboLabConnection.blueprint(),
    ).remappings(DROID_REMAPS)


droid_robolab_sim = autoconnect(
    ManipulationModule.blueprint(
        gripper_tasks={"manipulator": DROID_GRIPPER_TASK},
        model=make_droid_model_config(robot="arm"),
        kinematics=PinkKinematicsConfig(joint_keep_out=DROID_SHOULDER_KEEP_OUT),
        planning_timeout=10.0,
        visualization={"backend": "viser"},
        # Isaac runs slower than the wall clock: execute returns once the arm is there.
        arrival_tolerance=0.01,
        arrival_timeout=30.0,
        # An arm stopped short of its target is held there (RoboLabConnection), and
        # RoboLab then sends the same reading again and again.
        arrival_stall_s=5.0,
        # The gripper takes about half a second of sim time to close, and Isaac can take
        # a few hundred ms of wall time for a step: read it slower than Isaac steps.
        gripper_settle_timeout=15.0,
        gripper_settle_poll=0.4,
    ),
    # Grasps from an object's point cloud, e.g. ManipulationLocalize.get_pointcloud.
    HeuristicGraspModule.blueprint(
        floor=DROID_GRASP_FLOOR,
        palm_behind_tcp=DROID_PALM_BEHIND_TCP,
        max_opening=DROID_GRIPPER_OPENING,
        pad_width=DROID_PAD_WIDTH,
        preferred_orientation=DROID_HOME_TOOL_ORIENTATION,
    ),
    RoboLabSimModule.blueprint(),
    # RoboLab's camera is fixed, so every sighting comes from one view.
    ManipulationLocalize.blueprint(
        world_frame="world",
        params=LocalizeParams(min_views=1, mask_erode_max_px=_MASK_ERODE_MAX_PX),
    ),
    droid_coordinator(),
    RerunBridgeModule.blueprint(),
)

# Learned grasps for the Robotiq 2F-85, beside the heuristic ones. Needs a GPU.
droid_robolab_graspgenx = GraspGenXModule.blueprint(
    gripper=DROID_GRIPPER_SWEEP_VOLUME,
    grasp_frame_to_tcp=DROID_GRASP_FRAME_TO_TCP,
    floor=DROID_GRASP_FLOOR,
    preferred_orientation=DROID_HOME_TOOL_ORIENTATION,
    # Return every sample: the best-scored ones often all come in from one side.
    max_candidates=500,
)
