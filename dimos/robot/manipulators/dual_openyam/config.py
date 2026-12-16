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

"""Arm-only Dual OpenYAM canonical planning model configuration and robot data."""

from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.manipulators._modeling import named_for_robot
from dimos.robot.manipulators.damiao.robot import (
    DamiaoBus,
    DamiaoGripper,
    DamiaoMotor,
    DamiaoRobot,
)
from dimos.robot.manipulators.dual_openyam.joints import (
    DUAL_OPENYAM_ARM_JOINTS,
    DUAL_OPENYAM_GRIPPER_JOINTS,
)
from dimos.robot.manipulators.dual_openyam.model import (
    DUAL_OPENYAM_MODEL,
    DUAL_OPENYAM_MUJOCO,
)
from dimos.robot.manipulators.feetech.robot import (
    FeetechBus,
    FeetechMotor,
    FeetechRobot,
    FeetechTrigger,
)
from dimos.robot.manipulators.openyam.config import (
    OPENYAM_GRAVITY_MODEL,
    OPENYAM_HOME_JOINTS,
    OPENYAM_KD,
    OPENYAM_KP,
    OPENYAM_MAX_JOINT_SPEEDS,
)

DUAL_OPENYAM_SIDES = ("left", "right")
# Where the gravity model puts each arm base, m along y. Only the bases' tilt changes the
# gravity torques, so this does not follow the calibrated spacing.
_ARM_MOUNT_Y = {"left": 0.315, "right": -0.315}
DUAL_OPENYAM_HOME_PER_ARM = list(OPENYAM_HOME_JOINTS)
DUAL_OPENYAM_HOME_JOINTS = [*DUAL_OPENYAM_HOME_PER_ARM, *DUAL_OPENYAM_HOME_PER_ARM]
DUAL_OPENYAM_KP = list(OPENYAM_KP)
DUAL_OPENYAM_KD = list(OPENYAM_KD)
# The OpenYAM v2 position limits for joint1 to joint6, rad; both arms share them.
DUAL_OPENYAM_JOINT_LIMITS = (
    (-2.61799, 3.14159),
    (0.0, 3.66519),
    (0.0, 4.01426),
    (-1.65806, 1.65806),
    (-1.5708, 1.5708),
    (-2.35619, 1.8326),
)

# Link pairs the planner never checks against each other: link1/link3 and link2/link4
# overlap by a few mm in the folded rest pose, the wrist sits inside the gripper body
# in every pose, and the two closed fingertips touch.
DUAL_OPENYAM_COLLISION_EXCLUSIONS = [
    pair
    for side in DUAL_OPENYAM_SIDES
    for pair in (
        (f"{side}_link1", f"{side}_link3"),
        (f"{side}_link2", f"{side}_link4"),
        (f"{side}_link4", f"{side}_gripper"),
        (f"{side}_tip_left", f"{side}_tip_right"),
    )
]


# Every link of the dual URDF. The planner puts each on tf as world -> link,
# which is where web 3D views draw that link.
DUAL_OPENYAM_LINKS = [
    "dual_openyam_base",
    "workcell",
    *[
        f"{side}_{link}"
        for side in DUAL_OPENYAM_SIDES
        for link in (
            "base",
            *[f"link{index}" for index in range(1, 6)],
            "gripper",
            "tip_left",
            "tip_right",
            "grasp_frame",
        )
    ],
]


def dual_openyam_arm_joints(side: str) -> list[str]:
    if side not in DUAL_OPENYAM_SIDES:
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    return [f"{side}_joint{index}" for index in range(1, 7)]


def dual_openyam_model_config(*, robot: str | None = None) -> RobotModelConfig:
    """Build the planning model: both arms on the calibrated workcell."""
    model = DUAL_OPENYAM_MODEL
    speeds: dict[str, float] = {}
    for side in DUAL_OPENYAM_SIDES:
        for joint, (lower, upper), speed in zip(
            dual_openyam_arm_joints(side),
            DUAL_OPENYAM_JOINT_LIMITS,
            OPENYAM_MAX_JOINT_SPEEDS,
            strict=True,
        ):
            model = model.with_joint_position_limits(joint, lower=lower, upper=upper)
            speeds[joint] = speed
    model = model.with_joint_velocity_limits(speeds)
    return named_for_robot(
        RobotModelConfig(
            model=model.with_default_joint_acceleration_limit(1.0),
            joint_names=list(DUAL_OPENYAM_ARM_JOINTS),
            base_link="dual_openyam_base",
            collision_exclusion_pairs=list(DUAL_OPENYAM_COLLISION_EXCLUSIONS),
            planning_groups=[
                PlanningGroupDefinition(
                    name="left_manipulator",
                    joint_names=tuple(dual_openyam_arm_joints("left")),
                    base_link="dual_openyam_base",
                    tip_link="left_grasp_frame",
                ),
                PlanningGroupDefinition(
                    name="right_manipulator",
                    joint_names=tuple(dual_openyam_arm_joints("right")),
                    base_link="dual_openyam_base",
                    tip_link="right_grasp_frame",
                ),
            ],
            auto_convert_meshes=True,
            home_joints=list(DUAL_OPENYAM_HOME_JOINTS),
            tf_extra_links=list(DUAL_OPENYAM_LINKS),
        ),
        robot,
    )


def dual_openyam_control_model(*, robot: str | None = None) -> RobotModel:
    """The model the connection and coordinator use: the arms plus one opening joint per jaw.

    The dual URDF has its finger joints fixed, so each jaw is a made-up joint,
    "left_gripper" or "right_gripper", from 0 (closed) to 1 (open).

    Args:
        robot: Name the moving joints under this robot, e.g. "arm" gives
            "arm/left_joint1" and "arm/left_gripper".
    """
    model = dual_openyam_model_config().model.with_added_joints(
        *[
            JointDescription(
                name=name,
                type="revolute",
                parent_link="dual_openyam_base",
                child_link=f"{name}_control_link",
                lower=0.0,
                upper=1.0,
                velocity=0.0,
                effort=0.0,
            )
            for name in DUAL_OPENYAM_GRIPPER_JOINTS
        ]
    )
    if robot is None:
        return model
    return model.with_renamed_joints(
        {
            name: f"{robot}/{name}"
            for name in [*DUAL_OPENYAM_ARM_JOINTS, *DUAL_OPENYAM_GRIPPER_JOINTS]
        }
    )


def _bus(side: str) -> DamiaoBus:
    joints = dual_openyam_arm_joints(side)
    types = ["DM4340"] * 3 + ["DM4310"] * 3
    return DamiaoBus(
        arm=[
            DamiaoMotor(name, motor_type, index, index + 0x10)
            for index, (name, motor_type) in enumerate(zip(joints, types, strict=True), start=1)
        ],
        kp=list(DUAL_OPENYAM_KP),
        kd=list(DUAL_OPENYAM_KD),
        gripper=DamiaoGripper(
            name=f"{side}_gripper",
            joint=f"{side}_gripper",
            open_at="upper",
            motor=DamiaoMotor(f"{side}_gripper", "DM4310", 0x08, 0x18),
            opening="decreasing_position",
            current=0.15,
        ),
        name=f"{side}_arm",
    )


def _gravity_model() -> RobotModel:
    model = RobotModel.from_root_link("dual_openyam_base", name="dual_openyam")
    for side in DUAL_OPENYAM_SIDES:
        model = model.with_attached_model(
            OPENYAM_GRAVITY_MODEL,
            parent_link="dual_openyam_base",
            joint_name=f"{side}_arm_fixed_joint",
            prefix=f"{side}_",
            xyz=(0.0, _ARM_MOUNT_Y[side], 0.0),
        )
    return model


#: Two OpenYAM arms, each with its own jaw, on two Damiao buses.
DUAL_OPENYAM = DamiaoRobot(
    buses=[_bus(side) for side in DUAL_OPENYAM_SIDES],
    model=dual_openyam_control_model(),
    gravity_model=_gravity_model(),
    base_link="dual_openyam_base",
    joint_names=[*DUAL_OPENYAM_ARM_JOINTS, *DUAL_OPENYAM_GRIPPER_JOINTS],
    gravity=True,
    home_joints=list(DUAL_OPENYAM_HOME_JOINTS),
    name="dual_openyam",
    mujoco=DUAL_OPENYAM_MUJOCO,
)

# Trigger angle from released to fully squeezed on the Dimensional leaders.
DUAL_OPENYAM_LEADER_TRIGGER_TRAVEL_RADIANS = 1.5


def _leader_bus(side: str, *, trigger: bool = True) -> FeetechBus:
    # Leader servos joint_1 to joint_6 drive the arm joints in order; joint_7
    # is the gripper trigger.
    return FeetechBus(
        side,
        tuple(
            FeetechMotor(f"joint_{index}", joint, lower=lower, upper=upper)
            for index, (joint, (lower, upper)) in enumerate(
                zip(dual_openyam_arm_joints(side), DUAL_OPENYAM_JOINT_LIMITS, strict=True), start=1
            )
        ),
        trigger=(
            FeetechTrigger("joint_7", DUAL_OPENYAM_LEADER_TRIGGER_TRAVEL_RADIANS)
            if trigger
            else None
        ),
    )


#: The two YAM leader arms, one Feetech bus each.
DUAL_OPENYAM_LEADERS = FeetechRobot(buses=tuple(_leader_bus(side) for side in DUAL_OPENYAM_SIDES))
#: The two YAM leader arms without their trigger servos.
DUAL_OPENYAM_ARM_LEADERS = FeetechRobot(
    buses=tuple(_leader_bus(side, trigger=False) for side in DUAL_OPENYAM_SIDES)
)
