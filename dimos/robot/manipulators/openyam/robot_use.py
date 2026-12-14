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

"""The robot-use API on one OpenYAM arm clamped to a table, with a head and a wrist camera.

``OpenYamRobotUseModule`` is ``RobotUseModule`` with the cell's two cameras as inputs and its
config's defaults set for the cell (``OpenYamRobotUseConfig``); ``robot_use.md`` beside this
file is the description the agent gets in its opening message.

The world frame is on the table top under the arm's first joint: x away from the arm
(forward), y to its left, z up, the table top at z = 0 (the harness places the arm's base
frame, at joint 1, ``BASE_HEIGHT_M`` above it). The grasp point is the planning group's tip, ``gripper_tip``, whose x
axis points out of the gripper and whose y axis runs across the jaws.
"""

from __future__ import annotations

from pathlib import Path

from pydantic import Field

from dimos.agents.robot_use.robot import RobotUseArm
from dimos.agents.robot_use.robot_use_module import RobotUseConfig, RobotUseModule
from dimos.core.stream import In
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image

#: The arm's name for the agent.
OPENYAM_ARM = "arm"
#: The agent's short camera names.
OPENYAM_CAMERA_ALIASES = {"head": "cam_head", "wrist": "cam_wrist"}
#: What the agent is told about the cell.
OPENYAM_DESCRIPTION_PATH = Path(__file__).with_name("robot_use.md")
#: One robot-API step on the wall clock. ManipulationModule publishes tf at 10 Hz, so a
#: picture's pose is looked up within half a step (0.1 s) of its stamp.
OPENYAM_STEP_S = 0.2


def openyam_description() -> str:
    """What the agent is told about the cell (``robot_use.md`` beside this file)."""
    return OPENYAM_DESCRIPTION_PATH.read_text()


#: The farthest the grasp point gets from the base frame (m), as ``robot_use.md`` tells the
#: agent; ``locate`` leaves out what lies wholly beyond it (the room the wrist camera sees).
OPENYAM_REACH_M = 0.6


def openyam_robot_use_arms() -> dict[str, RobotUseArm]:
    """The one arm: grasp point ``gripper_tip`` (x out of the gripper, y across the jaws)."""
    return {
        OPENYAM_ARM: RobotUseArm(
            planning_group="manipulator",
            tip_frame="gripper_tip",
            base_frame="base",
            approach_axis="x",
            jaw_axis="y",
            reach_m=OPENYAM_REACH_M,
        )
    }


class OpenYamRobotUseConfig(RobotUseConfig):
    """``RobotUseConfig`` with the single-arm cell's defaults."""

    robot: str = OPENYAM_ARM
    arms: dict[str, RobotUseArm] = Field(default_factory=openyam_robot_use_arms)
    description: str = Field(default_factory=openyam_description)
    camera_aliases: dict[str, str] = Field(default_factory=lambda: dict(OPENYAM_CAMERA_ALIASES))
    overview_camera: str | None = "cam_head"
    step_s: float = OPENYAM_STEP_S
    step_origin: str = "first"
    table_z: float = 0.0
    standby: bool = True
    #: The blueprint sets it to the depth it streams.
    depth_cameras: list[str] | None = Field(default_factory=list)


class OpenYamRobotUseModule(RobotUseModule):
    """The robot-use API on one OpenYAM arm, with its head and wrist cameras."""

    config: OpenYamRobotUseConfig

    cam_head_image: In[Image]
    cam_wrist_image: In[Image]
    cam_head_camera_info: In[CameraInfo]
    cam_wrist_camera_info: In[CameraInfo]
    #: The head RealSense's depth, aligned to its colour image (when the blueprint streams it);
    #: other pictures' depth comes from the depth model (``_depth_model``) on demand.
    cam_head_depth: In[Image]

    @property
    def camera_names(self) -> list[str]:
        """The cameras plugged in (``config.cameras``, which the blueprint sets to the ones it
        found), so an absent wrist camera is not waited for or asked for its calibration."""
        declared = super().camera_names
        if self.config.cameras is None:
            return declared
        return [name for name in declared if name in self.config.cameras]
