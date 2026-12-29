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

"""G1 physical description and sensor odometry offsets."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any

from dimos.control.components import make_humanoid_joints
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.assets.model import RobotModel
from dimos.utils.data import LfsPath

G1_JOINT_NAMES = make_humanoid_joints("g1")
_G1_URDF = Path(__file__).parent / "g1.urdf"
_G1_JOINT_RENAMES = {f"{name.partition('/')[2]}_joint": name for name in G1_JOINT_NAMES}
G1_JOINT_MODEL = RobotModel.from_file(_G1_URDF).with_renamed_joints(_G1_JOINT_RENAMES)
# The frame the Mid-360 reports in: it hangs upside down in the head, and the URDF's mid360_link is its mount, upright.
G1_LIDAR_FRAME = "mid360_sensor_link"
# The URDF as posed on tf and shown by renderers: its meshes, the lidar's own frame, and base_link, where navigation
# reads the pose, at the pelvis.
G1_TF_MODEL = (
    RobotModel.from_file(
        _G1_URDF,
        package_paths={"g1_description": LfsPath("c8e1ed990471461d54069876873b1fed/g1_urdf")},
    )
    .with_renamed_joints(_G1_JOINT_RENAMES)
    .with_fixed_frame(G1_LIDAR_FRAME, "mid360_link", rpy=(math.pi, 0.0, 0.0))
    .with_fixed_frame("base_link", "pelvis")
)


@dataclass(frozen=True)
class G1Config:
    """Physical metadata used by G1 navigation and sensor blueprints."""

    name: str
    height_clearance: float
    width_clearance: float
    lidar_ip: str | None = None
    lidar_host_ip: str | None = None
    internal_odom_offsets: dict[str, Any] = field(default_factory=dict)


G1 = G1Config(
    name="unitree_g1",
    height_clearance=1.2,
    width_clearance=0.6,
    # Unitree onboard subnet: MID-360 lidar and the Jetson's NIC facing it.
    lidar_ip="192.168.123.120",
    lidar_host_ip="192.168.123.164",
    internal_odom_offsets={
        # Mid-360 lidar: 1.2 m above ground.
        "mid360_link": Pose(0.0, 0.0, 1.2, *Quaternion.from_euler(Vector3(0, 0, 0))),
    },
)
