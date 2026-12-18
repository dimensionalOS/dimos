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

"""Piper planning model configuration helpers."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

from dimos.control.mit.robot import MitJoint
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import RobotModel
from dimos.robot.assets.source import RobotDescriptionSource
from dimos.robot.manipulators._modeling import (
    joint_names,
)
from dimos.utils.data import LfsPath

PIPER_GRIPPER_COLLISION_EXCLUSIONS: list[tuple[str, str]] = [
    ("gripper_base", "gripper_link1"),
    ("gripper_base", "gripper_link2"),
    ("gripper_link1", "gripper_link2"),
    ("link6", "gripper_base"),
]
PIPER_DESCRIPTION_REPO = "https://github.com/agilexrobotics/agx_arm_urdf"
PIPER_DESCRIPTION_REF = "f6642ce0d7872c686f29c99e9e10cd23d1d49313"

_PIPER_REPO = RobotDescriptionSource(
    url=PIPER_DESCRIPTION_REPO,
    ref=PIPER_DESCRIPTION_REF,
)

PIPER_MODEL_PATH = _PIPER_REPO / "piper" / "urdf" / "piper_with_gripper_description.xacro"

PIPER_PACKAGE_PATHS: dict[str, Path] = {
    # Upstream URIs are package://agx_arm_description/agx_arm_urdf/...
    # so the package root is the parent of the preserved agx_arm_urdf checkout.
    "agx_arm_description": _PIPER_REPO.parent,
}

PIPER_FK_MODEL = _PIPER_REPO / "piper" / "urdf" / "piper_description.urdf"

PIPER_DOF = 6
#: How far the standard Piper gripper opens, in metres. The URDF lets its
#: gripper joint go to 0.1 m, the large gripper's stroke.
PIPER_GRIPPER_STROKE_M = 0.07
# The gripper joints that move: the one driven, then the two fingers that copy it.
_GRIPPER_JOINTS = ("gripper", "gripper_joint1", "gripper_joint2")


def piper_model(gripper: bool = False, *, robot: str | None = None) -> RobotModel:
    """The Piper's URDF, from AgileX's agx_arm_urdf description.

    Args:
        gripper: With its gripper: the joint ``gripper``, the gap between the
            fingers, from 0 m (closed) to 0.07 m (open).
        robot: Name the moving joints under this robot, as the coordinator
            wants them, e.g. "arm" gives "arm/joint1". Links keep their names.
    """
    if gripper:
        model = RobotModel.from_file(
            PIPER_MODEL_PATH, package_paths=PIPER_PACKAGE_PATHS
        ).with_joint_position_limits("gripper", lower=0.0, upper=PIPER_GRIPPER_STROKE_M)
    else:
        model = RobotModel.from_file(PIPER_FK_MODEL, package_paths=PIPER_PACKAGE_PATHS)
    # The Desktop viewer turns COLLADA (.dae) meshes that say Z is up by 90°; the
    # same shapes as .stl, one folder up, draw right.
    model = model.with_mesh_paths_replaced("/meshes/dae/", "/meshes/").with_mesh_paths_replaced(
        ".dae", ".stl"
    )
    if not robot:
        return model
    moving = [*joint_names(PIPER_DOF), *(_GRIPPER_JOINTS if gripper else ())]
    return model.with_renamed_joints({joint: f"{robot}/{joint}" for joint in moving})


PIPER_SIM_PATH = LfsPath("c2de07119ba33de9b5c1a2fdc02fee8c/piper/scene.xml")
PIPER_HOME_JOINTS = [
    0.793,
    1.568186214614724,
    -1.0290351975897356,
    0.0008456548489068756,
    0.9771515619106422,
    -0.13286819850920156,
]


def make_piper_model_config(
    *,
    home_joints: list[float] | None = None,
    robot: str | None = None,
) -> RobotModelConfig:
    """The Piper's planning model, with its gripper.

    Args:
        home_joints: The arm's home joint angles, in rad, one per joint.
        robot: Name the moving joints under this robot, as the coordinator
            wants them, e.g. "arm" gives "arm/joint1"; see ``piper_model``.
    """
    model_joint_names = joint_names(PIPER_DOF, prefix=f"{robot}/joint" if robot else "joint")
    model_home_joints = list(home_joints) if home_joints is not None else list(PIPER_HOME_JOINTS)
    return RobotModelConfig(
        model=piper_model(gripper=True, robot=robot).with_default_joint_acceleration_limit(2.0),
        joint_names=model_joint_names,
        base_link="base_link",
        planning_groups=[
            PlanningGroupDefinition(
                name="manipulator",
                joint_names=tuple(model_joint_names),
                base_link="base_link",
                tip_link="gripper_base",
            )
        ],
        auto_convert_meshes=True,
        collision_exclusion_pairs=PIPER_GRIPPER_COLLISION_EXCLUSIONS,
        home_joints=model_home_joints,
    )


#: JointMitCtrl as piper_sdk 0.6.1 encodes it: position +-12.5 rad, velocity +-45 rad/s, torque
#: +-8 N m in 8 bits (not the +-18 N m its docstring says), and nothing is clamped.
PIPER_MIT_P_MAX = 12.5
PIPER_MIT_V_MAX = 45.0
PIPER_MIT_T_MAX = 8.0
_PIPER_MIT_T_BITS = 8
#: What each joint's motor may hold, N m; not measured on the arm.
PIPER_MIT_RATED_NM = (6.0, 6.0, 6.0, 3.0, 3.0, 3.0)
PIPER_MIT_KP = (20.0, 20.0, 20.0, 10.0, 10.0, 10.0)
PIPER_MIT_KD = (1.0, 1.0, 1.0, 0.8, 0.8, 0.8)
#: -1 where the firmware (S-V1.5-8) reads a JointMitCtrl frame negated; joint 4's is inferred.
PIPER_MIT_SIGNS = (-1.0, -1.0, 1.0, -1.0, 1.0, -1.0)

#: The wrist roll motor's wire only reaches about +-120 deg.
PIPER_MIT_JOINT6_LIMIT_RAD = math.pi / 2
#: Folded at rest, joints 2 and 3 sit on stops a few degrees past their URDF limits of 0.
PIPER_MIT_JOINT2_LOWER_RAD = math.radians(-3.5)
PIPER_MIT_JOINT3_UPPER_RAD = math.radians(6.0)


def _piper_mit_model(gripper: bool) -> RobotModel:
    return (
        piper_model(gripper)
        .with_joint_position_limits("joint2", lower=PIPER_MIT_JOINT2_LOWER_RAD, upper=3.1415926)
        .with_joint_position_limits("joint3", lower=-2.9670597, upper=PIPER_MIT_JOINT3_UPPER_RAD)
        .with_joint_position_limits(
            "joint6", lower=-PIPER_MIT_JOINT6_LIMIT_RAD, upper=PIPER_MIT_JOINT6_LIMIT_RAD
        )
    )


@dataclass(frozen=True, slots=True)
class PiperRobot:
    """The Piper in MIT mode, as a :class:`~dimos.control.mit.robot.MitRobot`: one arm of six
    joints. Its gravity model carries the gripper's mass; the gripper is not driven."""

    model: RobotModel
    gravity_model: RobotModel
    name: str = "piper"
    base_link: str = "base_link"
    gravity: bool = True
    teach_kd: list[float] | None = None
    home_joints: list[float] | None = None

    @property
    def joint_names(self) -> list[str]:
        return joint_names(PIPER_DOF)

    @property
    def arm_joint_names(self) -> list[str]:
        return joint_names(PIPER_DOF)

    @property
    def arm_joints(self) -> dict[str, list[str]]:
        return {"arm": joint_names(PIPER_DOF)}

    @property
    def gripper_joints(self) -> dict[str, str]:
        return {}

    def arm_ids(self) -> list[str]:
        return [self.name] if self.name else []

    def mit_joints(self) -> list[MitJoint]:
        resolution = 2.0 * PIPER_MIT_T_MAX / (2**_PIPER_MIT_T_BITS - 1)
        return [
            MitJoint(
                name=name,
                kp=kp,
                kd=kd,
                torque_limit_nm=PIPER_MIT_T_MAX,
                torque_resolution_nm=resolution,
                rated_torque_nm=rated,
                continuous_torque_nm=rated,
            )
            for name, kp, kd, rated in zip(
                joint_names(PIPER_DOF), PIPER_MIT_KP, PIPER_MIT_KD, PIPER_MIT_RATED_NM, strict=True
            )
        ]


PIPER_MIT = PiperRobot(
    model=_piper_mit_model(gripper=False),
    gravity_model=_piper_mit_model(gripper=True),
    home_joints=[0.0] * PIPER_DOF,
)
