# Copyright 2025-2026 Dimensional Inc.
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


"""Galaxea R1 Pro planning model (hardware wiring lives in ``connection.py``)."""

from __future__ import annotations

from typing import Any

from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import JointDescription, PlanarBaseDefinition, RobotModel
from dimos.robot.assets.source import RobotDescriptionSource
from dimos.robot.galaxea.r1pro.joints import (
    CONTROL_PASSIVE_JOINTS,
    GRIPPER_JOINT_RENAMES,
    LEFT_ARM_JOINTS,
    PASSIVE_JOINTS,
    RIGHT_ARM_JOINTS,
    TORSO_JOINTS,
    UPPER_BODY_JOINTS,
    coordinator_name,
)

# Chassis Mid-360 and host NIC addresses from the vendor's livox_ros_driver2 config.
R1PRO_CHASSIS_LIDAR_IP = "192.168.2.100"
R1PRO_CHASSIS_LIDAR_HOST_IP = "192.168.2.150"

# First-pass chassis clearances for navigation; tune on the robot.
R1PRO_CHASSIS_WIDTH_M = 0.65
R1PRO_ROTATION_DIAMETER_M = 0.9
R1PRO_OVERHEAD_CLEARANCE_M = 1.9
R1PRO_MAX_STEP_HEIGHT_M = 0.03


R1PRO_DESCRIPTION_SOURCE = RobotDescriptionSource(
    url="https://github.com/userguide-galaxea/URDF",
    ref="2e5d31e1784481a34d178006c0d0e18e0a84a82a",
)
R1PRO_PACKAGE_ROOT = R1PRO_DESCRIPTION_SOURCE / "R1Pro" / "urdf_r1pro_g1z_2026"
R1PRO_MODEL_PATH = R1PRO_PACKAGE_ROOT / "urdf" / "r1pro_2026.urdf"

R1PRO_PLANAR_BASE = PlanarBaseDefinition(
    velocity_limits=(1.0, 1.0, 2.0),
    acceleration_limits=(2.0, 2.0, 4.0),
    root_link="r1pro_planar_base_root",
    joint_names=("r1pro/base_x", "r1pro/base_y", "r1pro/base_yaw"),
)

# Structural mesh overlaps in the full-body URDF plus the gripper parallel
# linkages, which legitimately intersect. Wrist camera links follow the
# upstream naming (d405 + gmsl), not the vendor build's single realsense link.
R1PRO_COLLISION_EXCLUSIONS = (
    ("base_link", "wheel_motor_link1"),
    ("base_link", "wheel_motor_link2"),
    ("base_link", "wheel_motor_link3"),
    ("base_link", "steer_motor_link1"),
    ("base_link", "steer_motor_link2"),
    ("base_link", "steer_motor_link3"),
    ("torso_link4", "left_arm_link1"),
    ("torso_link4", "right_arm_link1"),
    ("torso_link4", "left_arm_base_link"),
    ("torso_link4", "right_arm_base_link"),
    ("left_arm_link5", "left_arm_link7"),
    ("right_arm_link5", "right_arm_link7"),
    ("left_arm_link7", "left_gripper_link"),
    ("left_gripper_link", "left_gripper_finger_link1"),
    ("left_gripper_link", "left_gripper_finger_link2"),
    ("left_gripper_finger_link1", "left_gripper_finger_link2"),
    ("left_gripper_link", "left_d405_link"),
    ("left_arm_link7", "left_d405_link"),
    ("left_gripper_link", "left_gmsl_link"),
    ("left_arm_link7", "left_gmsl_link"),
    ("right_arm_link7", "right_gripper_link"),
    ("right_gripper_link", "right_gripper_finger_link1"),
    ("right_gripper_link", "right_gripper_finger_link2"),
    ("right_gripper_finger_link1", "right_gripper_finger_link2"),
    ("right_gripper_link", "right_d405_link"),
    ("right_arm_link7", "right_d405_link"),
    ("right_gripper_link", "right_gmsl_link"),
    ("right_arm_link7", "right_gmsl_link"),
)


#: The vendor jaw controller's opening range, in metres on the contract: the
#: gripper topics speak millimetres, 0-100 mm fully closed to fully open (the
#: URDF finger joints are welded at zero with empty limits and carry no
#: range of their own).
R1PRO_GRIPPER_OPENING_RANGE = (0.0, 0.1)


def _with_contract_grippers(model: RobotModel, *, prefix: str) -> RobotModel:
    """Give the model real gripper drive joints: the vendor's opening range in
    metres, renamed to their contract names (``prefix``-prefixed)."""
    for urdf_joint in GRIPPER_JOINT_RENAMES:
        model = model.with_joint_position_limits(
            urdf_joint,
            lower=R1PRO_GRIPPER_OPENING_RANGE[0],
            upper=R1PRO_GRIPPER_OPENING_RANGE[1],
        )
    return model.with_renamed_joints(
        {urdf: f"{prefix}{name}" for urdf, name in GRIPPER_JOINT_RENAMES.items()}
    )


R1PRO_MODEL = (
    RobotModel.from_file(
        R1PRO_MODEL_PATH,
        package_paths={"r1pro_urdf": R1PRO_PACKAGE_ROOT},
    )
    .with_default_joint_acceleration_limit(2.0)
    .with_fixed_joints(*PASSIVE_JOINTS)
    .with_renamed_joints({joint: coordinator_name(joint) for joint in UPPER_BODY_JOINTS})
)
# Velocity-only actuator resources, not generalized planar coordinates.
R1PRO_BODY_AXES = ("r1pro/base_forward", "r1pro/base_lateral", "r1pro/base_turn")
R1PRO_CONTROL_MODEL = _with_contract_grippers(
    RobotModel.from_file(R1PRO_MODEL_PATH, package_paths={"r1pro_urdf": R1PRO_PACKAGE_ROOT})
    .with_default_joint_acceleration_limit(2.0)
    .with_fixed_joints(*CONTROL_PASSIVE_JOINTS)
    .with_renamed_joints({joint: coordinator_name(joint) for joint in UPPER_BODY_JOINTS}),
    prefix="r1pro/",
).with_added_joints(
    *(
        JointDescription(
            name=name,
            type="continuous" if i == 2 else "prismatic",
            parent_link="base_link",
            child_link=f"r1pro_body_control_{i}",
            axis=axis,
            velocity=velocity,
            acceleration=acceleration,
        )
        for i, (name, axis, velocity, acceleration) in enumerate(
            zip(
                R1PRO_BODY_AXES,
                ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                R1PRO_PLANAR_BASE.velocity_limits,
                R1PRO_PLANAR_BASE.acceleration_limits,
                strict=True,
            )
        )
    )
)
R1PRO_PLANAR_MODEL = R1PRO_MODEL.with_planar_base(R1PRO_PLANAR_BASE)

R1PRO_URDF_MANAGER_CONFIG: dict[str, Any] = {
    "model": R1PRO_MODEL,
    # Replaying a 10-14 recording, self-hits per scan rose from 13 at 1 cm to 20 at 5 cm and stayed 20 at 10 cm.
    "padding_m": 0.05,
    "state_tolerance_s": 0.1,
}
R1PRO_UPPER_BODY_PLANNING_JOINTS = tuple(coordinator_name(joint) for joint in UPPER_BODY_JOINTS)
R1PRO_PLANNING_JOINTS = (
    *R1PRO_PLANAR_BASE.joint_names,
    *R1PRO_UPPER_BODY_PLANNING_JOINTS,
)
_R1PRO_UPPER_BODY_PLANNING_GROUPS = (
    PlanningGroupDefinition(
        name="left_arm",
        joint_names=tuple(coordinator_name(joint) for joint in LEFT_ARM_JOINTS),
        base_link="left_arm_base_link",
        tip_link="left_gripper_link",
    ),
    PlanningGroupDefinition(
        name="right_arm",
        joint_names=tuple(coordinator_name(joint) for joint in RIGHT_ARM_JOINTS),
        base_link="right_arm_base_link",
        tip_link="right_gripper_link",
    ),
    PlanningGroupDefinition(
        name="torso",
        joint_names=tuple(coordinator_name(joint) for joint in TORSO_JOINTS),
        base_link="base_link",
    ),
)


#: The manipulation-API gripper binding: each arm's planning group drives its
#: own jaw through a dedicated gripper task; the torso declares none. Task
#: names match the ``TaskConfig`` names in the manipulation blueprint.
R1PRO_GRIPPER_TASKS = {
    "left_arm": "r1pro_left_gripper",
    "right_arm": "r1pro_right_gripper",
}


#: The pose the waist and both arms are meant to start from: hands out in
#: front where the operator can hand over the controllers, elbows bent, and the
#: wrists clear of their hard stops. It is the model's ``home_joints`` (the
#: ``Home`` preset in the manipulation panel, and the planning seed) and the
#: simulation's initial state, so fake and real share one target instead of two
#: copies of the numbers. Solved by forward kinematics on the vendor URDF:
#: gripper links at roughly x=0.44 m, z=1.07 m, smallest joint-limit margin
#: about 0.2 rad. It is a joint-space target, not a collision-checked path —
#: planning still has to succeed before hardware may move.
R1PRO_HOME_POSE: dict[str, float] = {
    "torso_joint1": 0.0,
    "torso_joint2": 0.0,
    "torso_joint3": 0.0,
    "torso_joint4": 0.0,
    "left_arm_joint1": -0.852,
    "left_arm_joint2": 0.418,
    "left_arm_joint3": -0.888,
    "left_arm_joint4": -0.728,
    "left_arm_joint5": 1.254,
    "left_arm_joint6": 0.815,
    "left_arm_joint7": -0.244,
    "right_arm_joint1": -0.852,
    "right_arm_joint2": -0.413,
    "right_arm_joint3": 0.887,
    "right_arm_joint4": -0.727,
    "right_arm_joint5": -1.255,
    "right_arm_joint6": 0.815,
    "right_arm_joint7": 0.243,
}


def r1pro_home_joints(joint_names: tuple[str, ...] | list[str]) -> list[float]:
    """``R1PRO_HOME_POSE`` expanded to the given coordinator joint names."""
    poses: list[float] = []
    for name in joint_names:
        bare = name.split("/", 1)[-1]
        if bare not in R1PRO_HOME_POSE:
            raise KeyError(f"home pose has no value for joint {name!r}")
        poses.append(R1PRO_HOME_POSE[bare])
    return poses


def make_r1pro_model_config() -> RobotModelConfig:
    """Build the hardware-backed torso and bimanual planning model."""
    return RobotModelConfig(
        model=R1PRO_MODEL,
        joint_names=list(R1PRO_UPPER_BODY_PLANNING_JOINTS),
        base_link="base_link",
        planning_groups=list(_R1PRO_UPPER_BODY_PLANNING_GROUPS),
        auto_convert_meshes=True,
        collision_exclusion_pairs=list(R1PRO_COLLISION_EXCLUSIONS),
        home_joints=r1pro_home_joints(R1PRO_UPPER_BODY_PLANNING_JOINTS),
    )


def make_r1pro_planar_model_config() -> RobotModelConfig:
    """Build the planar-base, torso, and bimanual model."""
    return RobotModelConfig(
        model=R1PRO_PLANAR_MODEL,
        joint_names=list(R1PRO_PLANNING_JOINTS),
        base_link=R1PRO_PLANAR_BASE.root_link,
        planning_groups=[
            *_R1PRO_UPPER_BODY_PLANNING_GROUPS,
            PlanningGroupDefinition(
                name="moving_base",
                joint_names=R1PRO_PLANAR_BASE.joint_names,
                base_link=R1PRO_PLANAR_BASE.root_link,
            ),
        ],
        auto_convert_meshes=True,
        collision_exclusion_pairs=list(R1PRO_COLLISION_EXCLUSIONS),
        home_joints=[0.0] * len(R1PRO_PLANNING_JOINTS),
    )
