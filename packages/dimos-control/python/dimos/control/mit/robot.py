# Copyright 2026-2027 Dimensional Inc.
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

"""What a robot driven joint by joint in MIT mode says about itself.

An MIT frame carries a position, a velocity, a stiffness (kp), a damping (kd)
and a feedforward torque per joint. :class:`MitRobot` is all the MIT arm layer
(:mod:`dimos.control.mit.arm`) and the calibration need to know about such a
robot, whatever its motors are: its models, its arms and joints, and each arm
joint's frame (:class:`MitJoint`).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from dimos.robot.assets.model import RobotModel


@dataclass(frozen=True, slots=True)
class MitJoint:
    """One arm joint's MIT frame and the gains it is held with by default.

    Attributes:
        name: The joint, e.g. "joint1".
        kp: Its default stiffness.
        kd: Its default damping.
        torque_limit_nm: The torque range its frame encodes, +-N m; every
            command is clipped to it.
        torque_resolution_nm: The smallest torque step its frame encodes, N m.
        rated_torque_nm: The most gravity torque a calibration may need of it
            at rest, N m.
        continuous_torque_nm: The most torque a calibration pose may load it
            with, N m; ``None`` takes the joint's URDF effort.
    """

    name: str
    kp: float
    kd: float
    torque_limit_nm: float
    torque_resolution_nm: float
    rated_torque_nm: float
    continuous_torque_nm: float | None = None


class MitRobot(Protocol):
    """A robot whose arm joints are driven in MIT mode, by any motors."""

    @property
    def name(self) -> str:
        """The robot's name in its arms' calibration ids; empty if never calibrated."""
        ...

    @property
    def model(self) -> RobotModel:
        """The URDF the connection drives and reports."""
        ...

    @property
    def gravity_model(self) -> RobotModel:
        """The mass-bearing URDF, whose arm joints are ``arm_joint_names`` in order."""
        ...

    @property
    def base_link(self) -> str: ...

    @property
    def joint_names(self) -> list[str]:
        """Every commanded joint: the arm joints, then each gripper's joint."""
        ...

    @property
    def arm_joint_names(self) -> list[str]: ...

    @property
    def arm_joints(self) -> dict[str, list[str]]:
        """Each arm's joints, by the arm's group name, e.g. "left_arm"."""
        ...

    @property
    def gripper_joints(self) -> dict[str, str]:
        """Each gripper's joint, by the gripper's name."""
        ...

    @property
    def gravity(self) -> bool:
        """Whether the feedforward torque compensates gravity."""
        ...

    @property
    def teach_kd(self) -> list[float] | None:
        """Each arm joint's damping when guided by hand; ``None`` means no teaching."""
        ...

    @property
    def home_joints(self) -> list[float] | None: ...

    def arm_ids(self) -> list[str]:
        """Each arm's calibration id, in ``arm_joints`` order; none for an unnamed robot."""
        ...

    def mit_joints(self) -> list[MitJoint]:
        """Each arm joint's frame and default gains, in ``arm_joint_names`` order."""
        ...
