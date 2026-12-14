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

"""ARX X5 arm geometry: joints, speeds, gripper, wrist camera mount and models.

The URDF is RoboDojo's own (``Assets/Robots/x5/X5A.urdf`` in the
``RoboDojo-Benchmark/RoboDojo`` dataset), so the model matches the simulator.
RoboDojo reports ``ee_pose`` as the pose of ``link6``. The two-arm table rig the
benchmark places these arms in is ``dimos.simulation.robodojo.rig``.
"""

from functools import cache

import numpy as np

from dimos.control.contract.keys import Interface
from dimos.robot.assets.model import RobotModel
from dimos.utils.data import LfsPath, get_data

SIDES = ("left", "right")
X5_ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 7))
#: Prismatic finger joints; joint8 mirrors joint7 (a mimic joint in ``x5_model``).
X5_FINGER_JOINTS = ("joint7", "joint8")
#: The finger joint a connection reads and commands: the gripper.
X5_GRIPPER_JOINT = X5_FINGER_JOINTS[0]

#: The joint ranges the simulator enforces (rad), with a small margin.
X5_JOINT_RANGES: dict[str, tuple[float, float]] = {
    "joint1": (-3.1, 3.1),
    "joint2": (-0.2, 3.1),
    "joint3": (0.0, 3.1),
    "joint4": (-1.75, 1.75),
    "joint5": (-1.52, 1.52),
    "joint6": (-3.1, 3.1),
}
#: The URDF says 1000 rad/s. These are the speeds we plan with, not hardware limits.
X5_JOINT_VELOCITY_LIMIT = 3.0
X5_JOINT_ACCELERATION_LIMIT = 10.0
#: The speeds we plan with in RoboDojo's simulator, where every step counts against the
#: episode's limit (the scripted harness swung the joints up to 0.22 rad per 0.04 s step).
X5_SIM_JOINT_VELOCITY_LIMIT = 5.5
X5_SIM_JOINT_ACCELERATION_LIMIT = 40.0
#: Relative cost of each arm joint's travel when choosing among IK solutions: moving the
#: shoulder swings the whole arm, so it costs more.
X5_TRAVEL_WEIGHTS = (2.0, 2.0, 1.5, 1.0, 1.0, 0.5)

#: Grasp point (between the finger pads) and fingertips, along link6's x axis (m).
X5_GRASP_REACH = 0.145
X5_TIP_REACH = 0.158
#: Finger joint travel: joint7 = OPEN_AT_ZERO + PER_UNIT * gripper opening (0 closed .. 1 open).
X5_FINGER_AT_ZERO = -0.01
X5_FINGER_PER_UNIT = 0.054
#: How much wider than the jaws' travel a connection lets the finger joint go (m).
_FINGER_LIMIT_MARGIN = 0.001

#: Wrist camera optical frame (OpenCV: x right, y down, z forward) relative to link6.
X5_WRIST_CAMERA_XYZ = (0.084842, 0.0, 0.05094)
X5_WRIST_CAMERA_RPY = (-2.09443, 0.0, -1.570803)

#: The arm links that keep clear of a table under the arms; the base stands on it, and the
#: wrist, gripper and fingers go closer to grasp what lies on it.
X5_TABLE_MARGIN_LINKS = ("link3", "link4", "link5")
#: Every link of one arm; each has a visual mesh.
X5_LINKS = (
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6",
    "camera_base", "camera", "link7", "link8",
)  # fmt: skip

#: The arm's URDF and meshes: local data (``data/arx_x5_description``), not yet published
#: to the data bucket, so a checkout without them cannot load the model.
X5_DESCRIPTION = "arx_x5_description"
#: The arm's URDF, looked up on first use.
X5_URDF = LfsPath(X5_DESCRIPTION) / "X5A.urdf"


def x5_description_missing() -> str | None:
    """Why the X5's URDF and meshes cannot be loaded here, or None when they can."""
    try:
        get_data(f"{X5_DESCRIPTION}/X5A.urdf")
    except FileNotFoundError as error:
        return f"the ARX X5 description is not available: {error}"
    return None


@cache
def x5_model(
    velocity: float = X5_JOINT_VELOCITY_LIMIT, acceleration: float = X5_JOINT_ACCELERATION_LIMIT
) -> RobotModel:
    """One X5 arm with its gripper, at planning speeds and the simulator's joint ranges.

    Args:
        velocity: Every arm joint's planning speed (rad/s).
        acceleration: Every joint's planning acceleration (rad/s^2).
    """
    model = (
        RobotModel.from_file(X5_URDF)
        .with_joint_velocity_limits({joint: velocity for joint in X5_ARM_JOINTS})
        .with_default_joint_acceleration_limit(acceleration)
        .with_mimic_joint(X5_FINGER_JOINTS[1], X5_FINGER_JOINTS[0])
    )
    for joint, (lower, upper) in X5_JOINT_RANGES.items():
        model = model.with_joint_position_limits(joint, lower=lower, upper=upper)
    return model


def x5_arm_model(
    velocity: float = X5_JOINT_VELOCITY_LIMIT, acceleration: float = X5_JOINT_ACCELERATION_LIMIT
) -> RobotModel:
    """``x5_model`` with its grasp-point, fingertip and wrist-camera frames on ``link6``."""
    return (
        x5_model(velocity, acceleration)
        .with_fixed_frame("grasp_point", "link6", xyz=(X5_GRASP_REACH, 0.0, 0.0))
        .with_fixed_frame("fingertips", "link6", xyz=(X5_TIP_REACH, 0.0, 0.0))
        .with_fixed_frame(
            "wrist_camera_optical", "link6", xyz=X5_WRIST_CAMERA_XYZ, rpy=X5_WRIST_CAMERA_RPY
        )
    )


def x5_frame(side: str, name: str) -> str:
    """The name of an arm's frame in a two-arm model, e.g. ``left_grasp_point``."""
    return f"{side}_{name}"


def opening_to_finger(opening: float) -> float:
    """The finger joint's position (m) for a gripper opening (0 closed .. 1 open)."""
    return X5_FINGER_AT_ZERO + X5_FINGER_PER_UNIT * opening


def finger_to_opening(finger: float) -> float:
    """The gripper opening (0 closed .. 1 open) of a finger joint position (m)."""
    return (finger - X5_FINGER_AT_ZERO) / X5_FINGER_PER_UNIT


def x5_connection_model() -> RobotModel:
    """Two arms (``left_`` and ``right_``) with their finger joints, for a connection: its
    joints and the commands it refuses.

    The limits are a little wider than the simulator's, which enforces its own ranges; they
    only refuse commands that are clearly wrong. A connection needs no placement, so both arms
    hang at the root.
    """
    model = RobotModel.from_root_link("world", name="dual_x5")
    for side in SIDES:
        model = model.with_attached_model(
            x5_model(), parent_link="world", joint_name=f"{side}_mount", prefix=f"{side}_"
        )
    for side in SIDES:
        for joint in X5_ARM_JOINTS:
            model = model.with_joint_position_limits(f"{side}_{joint}", lower=-np.pi, upper=np.pi)
        model = model.with_joint_position_limits(
            f"{side}_{X5_GRIPPER_JOINT}",
            lower=opening_to_finger(0.0) - _FINGER_LIMIT_MARGIN,
            upper=opening_to_finger(1.0) + _FINGER_LIMIT_MARGIN,
        )
    return model


def x5_joint_commands() -> dict[str, tuple[Interface, ...]]:
    """Both arms' commanded joints (the six arm joints and the gripper), by position."""
    return {
        f"{side}_{joint}": (Interface.POSITION,)
        for side in SIDES
        for joint in (*X5_ARM_JOINTS, X5_GRIPPER_JOINT)
    }
