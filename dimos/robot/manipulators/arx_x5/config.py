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

"""Two ARX X5 arms as RoboDojo's ``dual_x5`` setup places them, for planning and control.

RoboDojo runs the arms in Isaac Sim; dimos plans with the same arm model (data/robodojo_x5,
from RoboDojo's own URDF) at the same two mounts.
"""

from __future__ import annotations

import math

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import movable_joints
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.manipulators._modeling import named_for_robot
from dimos.utils.data import LfsPath

# data/robodojo_x5: RoboDojo's X5A.urdf with the fingers fixed open (see its SOURCE.md).
X5_MODEL_PATH = LfsPath("robodojo_x5") / "x5.urdf"
X5_ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
# RoboDojo's URDF gives joint1 to joint5 +-10 rad; one turn keeps plans off wound-up poses.
X5_JOINT_LIMIT_RAD = math.pi
# The URDF's 1000 rad/s is no limit. These are RoboDojo's own for the arm: the speed
# limit of its joint actuators (env/robot_manager/robot_config/x5.py) and the
# acceleration its planner uses (the x5 curobo.yml). A caller that wants less asks for
# it with ``speed_scale``.
X5_JOINT_SPEED_RAD_S = 5.0
X5_JOINT_ACCELERATION_RAD_S2 = 10.0
# Midway between the open fingers, RoboDojo's ``gripper_bias`` out from link6 along its x:
# z along the approach, y the direction the fingers close along.
X5_GRASP_FRAME_OFFSET_M = 0.145
# The gripper for GraspGenX, in its convention (approach along +z, jaws closing along x),
# with the origin on link6. Measured off RoboDojo's finger meshes (link7, link8): the gap
# between the open fingers, 0.0888 m wide and 0.030 m thick, from link6's front face
# (0.084 m) to the fingertips (0.1576 m). Each finger travels 0.044 m, so half open is
# 0.0448 m. Not yet checked with the model on a RoboDojo scene.
X5_GRIPPER_SWEEP_VOLUME = {
    "extents_open": (0.0888, 0.030, 0.0736),
    "offset_open": (0.0, 0.0, 0.1208),
    "extents_half_open": (0.0448, 0.030, 0.0736),
    "offset_half_open": (0.0, 0.0, 0.1208),
    "fingertip_depth": 0.1576,
}
# GraspGenX's frame -> ``grasp_frame``: out along the approach, plus the quarter turn that
# takes GraspGenX's x, the closing axis, onto grasp_frame's y.
X5_GRASP_FRAME_TO_TCP = (
    (0.0, 1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, X5_GRASP_FRAME_OFFSET_M),
    (0.0, 0.0, 0.0, 1.0),
)

DUAL_X5_SIDES = ("left", "right")
# RoboDojo's env_cfg/robot/dual_x5.yml: each arm's root in its world, both turned a quarter
# turn about z (root_rot 0.707, 0, 0, 0.707 as w, x, y, z).
DUAL_X5_MOUNTS = {"left": (-0.3, -0.45, 0.765), "right": (0.3, -0.45, 0.765)}
DUAL_X5_MOUNT_YAW = math.pi / 2
DUAL_X5_BASE_LINK = "dual_x5_base"
DUAL_X5_ARM_JOINTS = [f"{side}_{joint}" for side in DUAL_X5_SIDES for joint in X5_ARM_JOINTS]
# One joint for each gripper, as RoboDojo takes it: 0 closed, 1 open.
DUAL_X5_GRIPPER_JOINTS = [f"{side}_gripper" for side in DUAL_X5_SIDES]
DUAL_X5_JOINTS = [*DUAL_X5_ARM_JOINTS, *DUAL_X5_GRIPPER_JOINTS]
DUAL_X5_HOME_JOINTS = [0.0] * len(DUAL_X5_ARM_JOINTS)
DUAL_X5_GRIPPER_TASKS = {f"{side}_manipulator": f"{side}_arm_gripper" for side in DUAL_X5_SIDES}


def x5_model() -> RobotModel:
    """One ARX X5 arm, its fingers fixed open, with the frame grasps are planned to."""
    model = RobotModel.from_file(X5_MODEL_PATH).with_fixed_frame(
        "grasp_frame",
        "link6",
        xyz=(X5_GRASP_FRAME_OFFSET_M, 0.0, 0.0),
        rpy=(0.0, math.pi / 2, 0.0),
    )
    for joint in X5_ARM_JOINTS[:5]:
        model = model.with_joint_position_limits(
            joint, lower=-X5_JOINT_LIMIT_RAD, upper=X5_JOINT_LIMIT_RAD
        )
    return model.with_joint_velocity_limits(dict.fromkeys(X5_ARM_JOINTS, X5_JOINT_SPEED_RAD_S))


def dual_x5_model() -> RobotModel:
    """Both arms on one root at RoboDojo's world origin: ``left_joint1`` ... ``right_joint6``."""
    model = RobotModel.from_root_link(DUAL_X5_BASE_LINK, name="dual_x5")
    arm = x5_model()
    for side in DUAL_X5_SIDES:
        model = model.with_attached_model(
            arm,
            parent_link=DUAL_X5_BASE_LINK,
            joint_name=f"{side}_mount",
            prefix=f"{side}_",
            xyz=DUAL_X5_MOUNTS[side],
            rpy=(0.0, 0.0, DUAL_X5_MOUNT_YAW),
        )
    return model


def dual_x5_control_model(*, robot: str | None = None) -> RobotModel:
    """The model the connection and coordinator use: the arms plus one joint for each gripper.

    The fingers are fixed in the planning model, so each gripper is a made-up joint,
    ``left_gripper`` or ``right_gripper``, from 0 (closed) to 1 (open).

    Args:
        robot: Name the moving joints under this robot, e.g. "arm" gives
            "arm/left_joint1" and "arm/left_gripper".
    """
    model = dual_x5_model().with_added_joints(
        *[
            JointDescription(
                name=name,
                type="revolute",
                parent_link=DUAL_X5_BASE_LINK,
                child_link=f"{name}_control_link",
                lower=0.0,
                upper=1.0,
                velocity=0.0,
                effort=0.0,
            )
            for name in DUAL_X5_GRIPPER_JOINTS
        ]
    )
    if robot is None:
        return model
    return model.with_renamed_joints({name: f"{robot}/{name}" for name in DUAL_X5_JOINTS})


def dual_x5_coordinator_connection(source: str = "arm") -> ConnectionConfig:
    """What a coordinator needs to know about the dual X5 connection named ``source``:
    its model, with every joint (the grippers too) taking positions."""
    model = dual_x5_control_model(robot=source)
    return ConnectionConfig(
        source=source,
        model=model,
        joint_commands={joint.name: (Interface.POSITION,) for joint in movable_joints(model)},
    )


def dual_x5_model_config(*, robot: str | None = None) -> RobotModelConfig:
    """Planning model for both arms, one planning group for each.

    Args:
        robot: Name the arm joints under this robot, e.g. "arm" gives
            "arm/left_joint1", as a coordinator driving ``RoboDojoConnection`` names them.
    """
    return named_for_robot(
        RobotModelConfig(
            model=dual_x5_model().with_default_joint_acceleration_limit(
                X5_JOINT_ACCELERATION_RAD_S2
            ),
            joint_names=list(DUAL_X5_ARM_JOINTS),
            base_link=DUAL_X5_BASE_LINK,
            planning_groups=[
                PlanningGroupDefinition(
                    name=f"{side}_manipulator",
                    joint_names=tuple(f"{side}_{joint}" for joint in X5_ARM_JOINTS),
                    base_link=DUAL_X5_BASE_LINK,
                    tip_link=f"{side}_grasp_frame",
                )
                for side in DUAL_X5_SIDES
            ],
            auto_convert_meshes=True,
            home_joints=list(DUAL_X5_HOME_JOINTS),
            tf_extra_links=[],
            pre_grasp_offset=0.05,
        ),
        robot,
    )
