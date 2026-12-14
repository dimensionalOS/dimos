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


"""The live view of one OpenYAM arm's harness: ``LiveViewModule`` with the cell's head and
wrist cameras, the arm's model and the OpenYAM agent's gateway."""

from __future__ import annotations

from pathlib import Path

from pydantic import Field

from dimos.agents.robot_use.live_view.module import LiveViewConfig, LiveViewModule
from dimos.agents.robot_use.live_view.sources import default_gateway_socket
from dimos.core.stream import In
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.openyam.config import make_openyam_model_config

#: The gateway ``experimental/openyam_cell/agent.py`` starts (it keeps its own state folder).
OPENYAM_AGENT_SOCKET = (
    Path.home() / ".local" / "state" / "dimos" / "openyam-agent" / "runtime" / "dimos-agent.sock"
)


def openyam_view_model() -> RobotModel:
    """The arm's model, with the planner's joint names and grasp point (``gripper_tip``)."""
    return make_openyam_model_config().model


class OpenYamLiveViewConfig(LiveViewConfig):
    """``LiveViewConfig`` with the OpenYAM cell's defaults."""

    title: str = "OpenYAM live view"
    cameras: list[str] | None = Field(default_factory=lambda: ["cam_head", "cam_wrist"])
    gateway_sockets: list[Path] = Field(
        default_factory=lambda: [OPENYAM_AGENT_SOCKET, default_gateway_socket()]
    )
    model: RobotModel | None = Field(default_factory=openyam_view_model)
    tip_frame: str = "gripper_tip"


class OpenYamLiveView(LiveViewModule):
    """The live view with the cell's head and wrist cameras."""

    config: OpenYamLiveViewConfig

    cam_head_image: In[Image]
    cam_wrist_image: In[Image]
    cam_head_camera_info: In[CameraInfo]
    cam_wrist_camera_info: In[CameraInfo]
