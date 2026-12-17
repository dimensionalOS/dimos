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

"""A plain seven-joint arm for the tests that plan or solve IK for real.

The arms that exist belong to dimos-arms, which builds on this package.
"""

from __future__ import annotations

from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import RobotModel

TEST_ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]
TEST_ARM_TIP = "link7"
# Every joint turns this far to either side, in radians.
TEST_ARM_LIMIT = 2.8

# Each joint's place on the link before it, in metres, and the axis it turns about. At zero
# the upper arm stands up, the forearm points along x and the flange points down.
_JOINTS = [
    ("0 0 0.25", "0 0 1"),
    ("0 0 0.05", "0 1 0"),
    ("0 0 0.2", "0 0 1"),
    ("0 0 0.1", "0 1 0"),
    ("0.2 0 0", "1 0 0"),
    ("0.1 0 0", "0 1 0"),
    ("0 0 -0.08", "0 0 1"),
]
# The size and the centre of each link's collision box, from the base to the flange.
_BOXES = [
    ("0.12 0.12 0.2", "0 0 0.1"),
    ("0.06 0.06 0.06", "0 0 0"),
    ("0.06 0.06 0.12", "0 0 0.1"),
    ("0.06 0.06 0.04", "0 0 0.05"),
    ("0.12 0.06 0.06", "0.1 0 0"),
    ("0.04 0.05 0.05", "0.05 0 0"),
    ("0.04 0.05 0.04", "0 0 -0.03"),
    ("0.06 0.06 0.02", "0 0 -0.03"),
]


def _urdf() -> str:
    links = "".join(
        f'<link name="link{i}"><collision><origin xyz="{centre}"/>'
        f'<geometry><box size="{size}"/></geometry></collision></link>'
        for i, (size, centre) in enumerate(_BOXES)
    )
    joints = "".join(
        f'<joint name="joint{i}" type="revolute"><parent link="link{i - 1}"/>'
        f'<child link="link{i}"/><origin xyz="{place}"/><axis xyz="{axis}"/>'
        f'<limit lower="-{TEST_ARM_LIMIT}" upper="{TEST_ARM_LIMIT}" effort="50" velocity="3"/>'
        "</joint>"
        for i, (place, axis) in enumerate(_JOINTS, start=1)
    )
    return f'<robot name="test_arm">{links}{joints}</robot>'


def plain_arm_config() -> RobotModelConfig:
    """The arm with one planning group, "manipulator", from its base to its flange."""
    return RobotModelConfig(
        model=RobotModel.from_urdf_string(_urdf()).with_default_joint_acceleration_limit(2.0),
        joint_names=TEST_ARM_JOINTS,
        base_link="link0",
        planning_groups=[
            PlanningGroupDefinition("manipulator", tuple(TEST_ARM_JOINTS), "link0", TEST_ARM_TIP)
        ],
        home_joints=[0.0] * len(TEST_ARM_JOINTS),
    )
