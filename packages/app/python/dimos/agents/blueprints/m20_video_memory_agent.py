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

"""M20 vendor stack with host-side videos-only memory and agent QA.

The robot still runs through the existing M20 vendor stack, so teleop and
``dimos --robot-ip`` stay on the host. ``FrontCameraDecoder`` turns the vendor
``front_camera`` packets into ``color_image``. The memory builder, lookup, and
agent then run on that color stream only. This run does not start the live
graph, and it does not bind pose or lidar into the memory index.

``dimos run m20`` stays the navigation-only run. ``m20-graph-agent`` stays the
graph run. Host chat reaches the agent through ``Agent.human_input``
(MCP / ``dimos agent-send``).
"""

from dimos.agents.agent import Agent
from dimos.agents.graph.modules.front_camera_decode import FrontCameraDecoder
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.agents.video_memory.modules.skills import VideoMemorySkillContainer
from dimos.agents.video_memory.system_prompt import VIDEO_MEMORY_SYSTEM_PROMPT
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.deeprobotics.m20.blueprints.m20 import vendor_stack

m20_video_memory_agent = autoconnect(
    vendor_stack(),
    FrontCameraDecoder.blueprint(),
    VideoMemoryBuilder.blueprint(),
    VideoMemorySkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=VIDEO_MEMORY_SYSTEM_PROMPT),
)
