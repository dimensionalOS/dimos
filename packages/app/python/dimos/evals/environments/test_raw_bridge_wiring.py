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

"""The evals run the raw robot bridge next to more than one robot."""

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.get_all_blueprints import get_by_name
from dimos.robot.raw_robot_bridge import RawRobotBridge


@pytest.mark.parametrize(
    "robot,connected",
    [
        (
            "xarm-sim",
            {
                "color_image",
                "depth_image",
                "camera_info",
                "coordinator_joint_state",
                "tf",
                "odom",
                "ee_twist_command",
                "gripper_command",
            },
        ),
        ("unitree-go2", {"color_image", "camera_info", "lidar", "odom", "tf", "cmd_vel"}),
    ],
)
def test_one_bridge_wires_to_whatever_the_robot_provides(robot: str, connected: set[str]) -> None:
    provided = {
        (stream.name, stream.type, stream.direction)
        for atom in autoconnect(get_by_name(robot)).solidify().blueprints
        for stream in atom.streams
    }
    bridge = {
        (stream.name, stream.type, stream.direction)
        for stream in RawRobotBridge.blueprint().blueprints[0].streams
    }
    opposite = {"in": "out", "out": "in"}
    wired = {
        name
        for name, type_, direction in bridge
        if (name, type_, opposite[direction]) in provided or (name, type_, "inout") in provided
    }
    assert wired == connected
