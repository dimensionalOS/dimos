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

"""What a planner needs to know about a gripper, read from its URDF alone."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
from pathlib import Path

from dimos.control.contract.limits import MOVABLE_JOINT_TYPES
from dimos.manipulation.planning.spec.gripper import GripperConfig
from dimos.robot.assets.model import RobotModel
from dimos.robot.assets.source import RobotDescriptionSource

_SOURCE = RobotDescriptionSource(
    url="https://github.com/dimensionalOS/dim_description",
    ref="e979caf047501879171ff78bde39e84a95079b5a",
)
PGI_140_80_URDF = _SOURCE / "pgi_140_80" / "pgi_140_80.urdf"


@dataclass(frozen=True)
class GripperDescription:
    """A gripper URDF and the names in it, with ``prefix`` already applied.

    The URDF's root link is the mounting face. A link whose name ends in "tcp"
    is the grasp point. Every joint that moves carries a finger, and a driven
    (non-mimic) one is open at its upper limit.
    """

    model: RobotModel
    prefix: str
    root_link: str
    tcp_link: str | None
    finger_links: tuple[str, ...]
    joints: tuple[str, ...]
    driven_joints: dict[str, tuple[float, float]]

    def collision_exclusions(self, parent_link: str) -> list[tuple[str, str]]:
        """The mount and the gripper's own parts, which touch as built."""
        return [
            (parent_link, self.root_link),
            *combinations((self.root_link, *self.finger_links), 2),
        ]

    def config(self, robot: str = "") -> GripperConfig:
        """
        Args:
            robot: The name the finger joints are under, e.g. "arm" for "arm/gripper_finger1_joint".
        """
        scope = f"{robot}/" if robot else ""
        return GripperConfig(
            pad_links=self.finger_links,
            finger_joints={
                scope + joint: (upper, lower)
                for joint, (lower, upper) in self.driven_joints.items()
            },
        )


def describe_gripper(urdf: Path, prefix: str = "gripper_") -> GripperDescription:
    model = RobotModel.from_file(urdf)
    loaded = model.load()
    moving = [joint for joint in loaded.joints if joint.type in MOVABLE_JOINT_TYPES]
    driven = {}
    for joint in moving:
        if joint.mimic is not None:
            continue
        if joint.lower is None or joint.upper is None:
            raise ValueError(f"{urdf}: joint {joint.name} has no position limits")
        driven[prefix + joint.name] = (joint.lower, joint.upper)
    tcp = [joint.child_link for joint in loaded.joints if joint.child_link.endswith("tcp")]
    if len(tcp) > 1:
        raise ValueError(f"{urdf}: more than one tcp link: {tcp}")
    return GripperDescription(
        model=model,
        prefix=prefix,
        root_link=prefix + loaded.root_link,
        tcp_link=prefix + tcp[0] if tcp else None,
        finger_links=tuple(prefix + joint.child_link for joint in moving),
        joints=tuple(prefix + joint.name for joint in moving),
        driven_joints=driven,
    )
