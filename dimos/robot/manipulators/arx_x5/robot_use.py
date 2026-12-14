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

"""The robot-use API on the two-arm X5 rig: its arms, cameras, table and description.

``X5RobotUseModule`` is ``RobotUseModule`` with the rig's three cameras as inputs and its
config's defaults set for the rig (``X5RobotUseConfig``); ``robot_use.md`` beside this file
is the description the agent gets in its opening message.
"""

from __future__ import annotations

from pathlib import Path

from pydantic import Field

from dimos.agents.robot_use.robot import RobotUseArm
from dimos.agents.robot_use.robot_use_module import RobotUseConfig, RobotUseModule
from dimos.core.stream import In
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.localize.self_mask import SelfMaskConfig
from dimos.robot.manipulators.arx_x5.config import SIDES, x5_frame
from dimos.robot.manipulators.arx_x5.self_mask import x5_self_mask
from dimos.simulation.robodojo.rig import ROBODOJO_RIG, STEP_S

#: The agent's short camera names.
X5_CAMERA_ALIASES = {
    "head": "cam_head",
    "left": "cam_left_wrist",
    "right": "cam_right_wrist",
    "left_wrist": "cam_left_wrist",
    "right_wrist": "cam_right_wrist",
}
#: What the agent is told about the rig.
X5_DESCRIPTION_PATH = Path(__file__).with_name("robot_use.md")


def x5_description() -> str:
    """What the agent is told about the rig (``robot_use.md`` beside this file)."""
    return X5_DESCRIPTION_PATH.read_text()


def x5_robot_use_arms() -> dict[str, RobotUseArm]:
    """Each arm by its side: grasp point and base from the two-arm model, x out of the
    gripper and y across the jaws."""
    return {
        side: RobotUseArm(
            planning_group=f"{side}_arm",
            tip_frame=x5_frame(side, "grasp_point"),
            base_frame=x5_frame(side, "base_link"),
            approach_axis="x",
            jaw_axis="y",
        )
        for side in SIDES
    }


class X5RobotUseConfig(RobotUseConfig):
    """``RobotUseConfig`` with the rig's defaults."""

    robot: str = "x5"
    arms: dict[str, RobotUseArm] = Field(default_factory=x5_robot_use_arms)
    description: str = Field(default_factory=x5_description)
    camera_aliases: dict[str, str] = Field(default_factory=lambda: dict(X5_CAMERA_ALIASES))
    overview_camera: str | None = "cam_head"
    step_s: float = STEP_S
    table_z: float = ROBODOJO_RIG.table_z
    self_mask: SelfMaskConfig | None = Field(default_factory=x5_self_mask)


class X5RobotUseModule(RobotUseModule):
    """The robot-use API on the two-arm X5 rig, with its head and wrist cameras."""

    config: X5RobotUseConfig

    cam_head_image: In[Image]
    cam_left_wrist_image: In[Image]
    cam_right_wrist_image: In[Image]
    cam_head_camera_info: In[CameraInfo]
    cam_left_wrist_camera_info: In[CameraInfo]
    cam_right_wrist_camera_info: In[CameraInfo]
