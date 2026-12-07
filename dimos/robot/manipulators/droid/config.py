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

"""RoboLab's DROID robot: a Franka Panda with a Robotiq 2F-85, as NVIDIA's RoboLab simulates it."""

from __future__ import annotations

import math

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import movable_joints
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.manipulators._modeling import named_for_robot
from dimos.simulation.robolab.protocol import GRIPPER_CLOSED_RAD
from dimos.utils.data import LfsPath

DROID_ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
# RoboLab's driven Robotiq joint: 0 open, pi/4 closed.
DROID_GRIPPER_JOINT = "finger_joint"
DROID_JOINTS = [*DROID_ARM_JOINTS, DROID_GRIPPER_JOINT]
# RoboLab's start pose for every task.
DROID_HOME_JOINTS = [0.0, -math.pi / 5, 0.0, -4 * math.pi / 5, 0.0, 3 * math.pi / 5, 0.0]
# data/robolab_droid: built from upstream Franka and Robotiq descriptions, matched to
# RoboLab's USD (see its SOURCE.md). The fingers are fixed open; grasp_frame is midway
# between the open pads, z along the approach and y along which the pads close.
DROID_MODEL_PATH = LfsPath("robolab_droid") / "droid.urdf"
# rad/s^2, the lowest of the Panda's seven joint acceleration limits (joint 2). RoboLab
# ends an episode after a fixed sim time, so a slow plan costs a task its attempts.
DROID_JOINT_ACCELERATION = 7.5
DROID_GRIPPER_TASK = "arm_gripper"

# The Robotiq's pads in GraspGenX's convention (approach +Z, jaws closing along X), the
# origin at RoboLab's gripper base_link: pads 0.1111-0.1491 m out, 85 mm apart open,
# 22 mm wide, 38 mm deep.
# The gap between the open pads, metres.
DROID_GRIPPER_OPENING = 0.085
DROID_GRIPPER_SWEEP_VOLUME = {
    "extents_open": (DROID_GRIPPER_OPENING, 0.022, 0.038),
    "offset_open": (0.0, 0.0, 0.1301),
    "extents_half_open": (0.0425, 0.022, 0.038),
    "offset_half_open": (0.0, 0.0, 0.1301),
    "fingertip_depth": 0.1491,
}
# RoboLab's table top is at the robot base's height. The open pads end 19 mm past
# grasp_frame, and the Robotiq's linkage carries them up to 14 mm further out as they close.
DROID_GRASP_FLOOR = {"z": 0.0, "fingertip_reach": 0.033, "half_opening": 0.0425}
# grasp_frame at RoboLab's start pose (x, y, z, w): straight down, half a turn about
# the world's y. A grasp taken this way round leaves panda_joint7 near the middle of its range.
DROID_HOME_TOOL_ORIENTATION = (0.0, 1.0, 0.0, 0.0)
# With panda_joint2 near zero the upper arm stands on the base's axis, and joints 1
# and 3 turn about one line. In RoboLab joint 1 then does not hold its target: within
# 0.05 rad of zero it ended over 0.05 rad off in 11 of 21 motions, against 9 of 331
# elsewhere, and coasted up to 1.5 rad past. No motion should end in this band (rad).
DROID_SHOULDER_KEEP_OUT = {"panda_joint2": (-0.1, 0.1)}
# A Robotiq 2F-85 finger pad is 22 mm wide.
DROID_PAD_WIDTH = 0.022
# The gripper body's front face is 0.090 m out from that origin, so 0.040 m behind
# grasp_frame: a top-down grasp deeper than that on a tall object rests the body on it.
DROID_PALM_BEHIND_TCP = 0.040
# That origin -> grasp_frame, the planning tip: out the 0.1301 m to the pad midpoint, and
# the quarter turn from GraspGenX's X onto grasp_frame's y.
DROID_GRASP_FRAME_TO_TCP = (
    (0.0, 1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.1301),
    (0.0, 0.0, 0.0, 1.0),
)


def droid_model(*, robot: str | None = None) -> RobotModel:
    """The DROID robot's URDF, as its connection module and coordinator drive it.

    The URDF's fingers are fixed open, so the gripper is added as the joint
    ``finger_joint``: 0 rad open, pi/4 closed, as RoboLab drives it.

    Args:
        robot: Name the moving joints under this robot, as the coordinator wants
            them, e.g. "arm" gives "arm/panda_joint1". Links keep their names.
    """
    model = RobotModel.from_file(DROID_MODEL_PATH).with_added_joints(
        JointDescription(
            name=DROID_GRIPPER_JOINT,
            type="revolute",
            parent_link="robotiq_85_base_link",
            child_link="finger_joint_target",
            lower=0.0,
            upper=GRIPPER_CLOSED_RAD,
            velocity=0.0,
            effort=0.0,
        )
    )
    if not robot:
        return model
    return model.with_renamed_joints({joint: f"{robot}/{joint}" for joint in DROID_JOINTS})


def droid_coordinator_connection(source: str = "arm") -> ConnectionConfig:
    """What a coordinator needs to know about the DROID connection named ``source``:
    its model, with every joint (finger_joint too) taking positions."""
    model = droid_model(robot=source)
    return ConnectionConfig(
        source=source,
        model=model,
        joint_commands={joint.name: (Interface.POSITION,) for joint in movable_joints(model)},
    )


def make_droid_model_config(robot: str | None = None) -> RobotModelConfig:
    """Planning model for the DROID robot, its base at the RoboLab world's origin.

    Args:
        robot: Name the arm joints under this robot, e.g. "arm" gives
            "arm/panda_joint1", as a coordinator driving ``RoboLabConnection`` names them.
    """
    config = RobotModelConfig(
        model=RobotModel.from_file(DROID_MODEL_PATH).with_default_joint_acceleration_limit(
            DROID_JOINT_ACCELERATION
        ),
        base_pose=PoseStamped(frame_id="world", position=Vector3(0.0, 0.0, 0.0)),
        joint_names=list(DROID_ARM_JOINTS),
        base_link="panda_link0",
        planning_groups=[
            PlanningGroupDefinition(
                name="manipulator",
                joint_names=tuple(DROID_ARM_JOINTS),
                base_link="panda_link0",
                tip_link="grasp_frame",
            )
        ],
        auto_convert_meshes=True,
        home_joints=list(DROID_HOME_JOINTS),
        pre_grasp_offset=0.05,
    )
    return named_for_robot(config, robot)
