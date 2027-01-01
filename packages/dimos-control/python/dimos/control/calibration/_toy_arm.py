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

"""A three-joint toy arm (base yaw, two pitch joints) for the calibration tests, and robots of it."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from dimos.control.calibration.gravity_poses import ArmModel
from dimos.control.calibration.spec import WorkspaceGuard, build_arm_spec
from dimos.control.mit.robot import MitJoint
from dimos.robot.assets.model import RobotModel


def _link(name: str, mass: float, com_x: float) -> str:
    return (
        f'<link name="{name}"><inertial><origin xyz="{com_x} 0 0.01"/><mass value="{mass}"/>'
        '<inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>'
    )


def _joint(
    name: str, parent: str, child: str, axis: str, offset_x: float, roll: float = 0.0
) -> str:
    rpy = f' rpy="{roll!r} 0 0"' if roll else ""
    return (
        f'<joint name="{name}" type="revolute"><parent link="{parent}"/><child link="{child}"/>'
        f'<origin xyz="{offset_x} 0 0"{rpy}/><axis xyz="{axis}"/>'
        '<limit lower="-1.5" upper="1.5" effort="10" velocity="1"/></joint>'
    )


def _arm(tilt_rad: float = 0.0, prefix: str = "") -> str:
    """The arm's links and joints, each name with ``prefix`` in front."""
    base, turntable, upper, fore, tcp = (
        f"{prefix}{link}" for link in ("base", "turntable", "upper", "fore", "tcp")
    )
    return f"""<link name="{base}"/>
  {_link(turntable, 0.4, 0.0)}
  {_link(upper, 1.0, 0.15)}
  {_link(fore, 0.5, 0.1)}
  <link name="{tcp}"/>
  {_joint(f"{prefix}yaw", base, turntable, "0 0 1", 0.0, tilt_rad)}
  {_joint(f"{prefix}shoulder", turntable, upper, "0 1 0", 0.0)}
  {_joint(f"{prefix}elbow", upper, fore, "0 1 0", 0.3)}
  <joint name="{prefix}tcp_mount" type="fixed"><parent link="{fore}"/><child link="{tcp}"/>
    <origin xyz="0.2 0 0"/></joint>"""


def toy_urdf(tilt_rad: float = 0.0) -> str:
    """The toy URDF, its base rolled by ``tilt_rad`` (a URDF that writes pi/2 as 1.5708 tilts
    by 3.7e-6 rad)."""
    return f"""<?xml version="1.0"?>
<robot name="toy">
  {_arm(tilt_rad)}
</robot>
"""


def _two_armed_urdf() -> str:
    """Two toy arms on one stand, their bases 1 m apart."""
    mounts = "".join(
        f'<joint name="{side}_mount" type="fixed"><parent link="stand"/>'
        f'<child link="{side}_base"/><origin xyz="0 {offset_y} 0"/></joint>'
        for side, offset_y in (("left", 0.5), ("right", -0.5))
    )
    return f"""<?xml version="1.0"?>
<robot name="two_armed_toy">
  <link name="stand"/>
  {_arm(prefix="left_")}
  {_arm(prefix="right_")}
  {mounts}
</robot>
"""


def toy_arm(tilt_rad: float = 0.0, home_rad: Sequence[float] | None = None) -> ArmModel:
    """The toy arm on a bench, home at ``home_rad`` (default zeros); its yaw, tilted or not, is
    never measured."""
    guard = WorkspaceGuard.for_bench(floor_z_m=-0.45, min_x_m=-1.0)
    model = RobotModel.from_urdf_string(toy_urdf(tilt_rad))
    spec = build_arm_spec(
        "toy",
        model,
        ["yaw", "shoulder", "elbow"],
        home_joints=home_rad,
        measured_joints=["shoulder", "elbow"],
        workspace=guard,
    )
    arm = ArmModel(spec)
    arm.clearance_m = 0.02
    return arm


@dataclass(frozen=True)
class ToyRobot:
    """Toy arms without grippers, as a :class:`~dimos.control.mit.robot.MitRobot`."""

    name: str
    model: RobotModel
    base_link: str
    arm_joints: dict[str, list[str]]
    gravity: bool = True
    teach_kd: list[float] | None = None
    home_joints: list[float] | None = None

    @property
    def gravity_model(self) -> RobotModel:
        return self.model

    @property
    def arm_joint_names(self) -> list[str]:
        return [joint for joints in self.arm_joints.values() for joint in joints]

    @property
    def joint_names(self) -> list[str]:
        return self.arm_joint_names

    @property
    def gripper_joints(self) -> dict[str, str]:
        return {}

    def arm_ids(self) -> list[str]:
        if len(self.arm_joints) == 1:
            return [self.name]
        return [f"{self.name}/{arm.removesuffix('_arm')}" for arm in self.arm_joints]

    def mit_joints(self) -> list[MitJoint]:
        return [
            MitJoint(
                name=joint,
                kp=20.0,
                kd=1.0,
                torque_limit_nm=10.0,
                torque_resolution_nm=0.005,
                rated_torque_nm=10.0,
                continuous_torque_nm=3.0,
            )
            for joint in self.arm_joint_names
        ]


TOY_ROBOT = ToyRobot(
    name="toy",
    model=RobotModel.from_urdf_string(toy_urdf()),
    base_link="base",
    arm_joints={"arm": ["yaw", "shoulder", "elbow"]},
)
TWO_ARMED_TOY_ROBOT = ToyRobot(
    name="two_armed_toy",
    model=RobotModel.from_urdf_string(_two_armed_urdf()),
    base_link="stand",
    arm_joints={
        f"{side}_arm": [f"{side}_{joint}" for joint in ("yaw", "shoulder", "elbow")]
        for side in ("left", "right")
    },
)
