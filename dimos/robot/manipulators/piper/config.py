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

from pathlib import Path
from typing import Literal, TypeAlias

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
PIPER_H_MODEL_PATH = _PIPER_REPO / "piper_h" / "urdf" / "piper_h_with_gripper_description.xacro"

PIPER_PACKAGE_PATHS: dict[str, Path] = {
    # Upstream URIs are package://agx_arm_description/agx_arm_urdf/...
    # so the package root is the parent of the preserved agx_arm_urdf checkout.
    "agx_arm_description": _PIPER_REPO.parent,
}

PIPER_FK_MODEL = _PIPER_REPO / "piper" / "urdf" / "piper_description.urdf"
PIPER_H_FK_MODEL = _PIPER_REPO / "piper_h" / "urdf" / "piper_h_description.urdf"

PiperVariant: TypeAlias = Literal["piper", "piper_h"]

PIPER_DOF = 6
#: How far the standard Piper gripper opens, in metres. The URDF lets its
#: gripper joint go to 0.1 m, the large gripper's stroke.
PIPER_GRIPPER_STROKE_M = 0.07
# The gripper joints that move: the one driven, then the two fingers that copy it.
_GRIPPER_JOINTS = ("gripper", "gripper_joint1", "gripper_joint2")


def piper_model(
    gripper: bool = False,
    *,
    robot: str | None = None,
    variant: PiperVariant = "piper",
) -> RobotModel:
    """The Piper or Piper-H URDF, from AgileX's agx_arm_urdf description.

    Args:
        gripper: With its gripper: the joint ``gripper``, the gap between the
            fingers, from 0 m (closed) to 0.07 m (open).
        robot: Name the moving joints under this robot, as the coordinator
            wants them, e.g. "arm" gives "arm/joint1". Links keep their names.
        variant: Hardware variant in ``agx_arm_urdf`` (``"piper"`` or ``"piper_h"``).
    """
    gripper_path = PIPER_H_MODEL_PATH if variant == "piper_h" else PIPER_MODEL_PATH
    fk_path = PIPER_H_FK_MODEL if variant == "piper_h" else PIPER_FK_MODEL
    if gripper:
        model = RobotModel.from_file(
            gripper_path, package_paths=PIPER_PACKAGE_PATHS
        ).with_joint_position_limits("gripper", lower=0.0, upper=PIPER_GRIPPER_STROKE_M)
    else:
        model = RobotModel.from_file(fk_path, package_paths=PIPER_PACKAGE_PATHS)
    # The Desktop viewer turns COLLADA (.dae) meshes that say Z is up by 90°; the
    # same shapes as .stl, one folder up, draw right.
    model = model.with_mesh_paths_replaced("/meshes/dae/", "/meshes/").with_mesh_paths_replaced(
        ".dae", ".stl"
    )
    if not robot:
        return model
    moving = [*joint_names(PIPER_DOF), *(_GRIPPER_JOINTS if gripper else ())]
    return model.with_renamed_joints({joint: f"{robot}/{joint}" for joint in moving})


PIPER_SIM_PATH = LfsPath("piper/scene.xml")
PIPER_HOME_JOINTS = [
    0.793,
    1.568186214614724,
    -1.0290351975897356,
    0.0008456548489068756,
    0.9771515619106422,
    -0.13286819850920156,
]
PIPER_H_DATASET_HOME_JOINTS: tuple[float, ...] = (
    0.13058554,
    1.0785437,
    -1.0765889,
    -0.05326745,
    1.2567593,
    0.13599606,
)
PIPER_H_DATASET_HOME_GRIPPER_M = 0.06762


def make_piper_model_config(
    *,
    home_joints: list[float] | None = None,
    robot: str | None = None,
    variant: PiperVariant = "piper",
) -> RobotModelConfig:
    """The Piper's planning model, with its gripper.

    Args:
        home_joints: The arm's home joint angles, in rad, one per joint.
        robot: Name the moving joints under this robot, as the coordinator
            wants them, e.g. "arm" gives "arm/joint1"; see ``piper_model``.
        variant: Hardware variant in ``agx_arm_urdf`` (``"piper"`` or ``"piper_h"``).
    """
    model_joint_names = joint_names(PIPER_DOF, prefix=f"{robot}/joint" if robot else "joint")
    default_home = PIPER_H_DATASET_HOME_JOINTS if variant == "piper_h" else PIPER_HOME_JOINTS
    model_home_joints = list(home_joints) if home_joints is not None else list(default_home)
    return RobotModelConfig(
        model=piper_model(
            gripper=True, robot=robot, variant=variant
        ).with_default_joint_acceleration_limit(2.0),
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
