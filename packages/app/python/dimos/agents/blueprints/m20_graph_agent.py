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

"""M20 navigation stack with the live graph agent in the same coordinator.

``dimos run m20`` stays the navigation-only run. This blueprint autoconnects that
stack with the graph adapters, ``Agent``, and ``McpServer``, so one
``dimos --robot-ip`` command starts the robot, navigation, and graph together.

The M20 connection, navigation, camera, and lidar stacks stay unchanged. Graph
adapters decode ``front_camera``, project ``slam_body_points`` to
``sparse_depth``, and remap camera-info inputs to ``front_camera_info``.
This run pins the vendor M20 stack: sim and rust modes do not publish those
streams. ``--choice M20Orchestrator=off`` still leaves the patrol out.
Host chat reaches the agent through ``Agent.human_input`` (MCP / ``dimos agent-send``).
"""

from dimos.agents.agent import Agent
from dimos.agents.graph.modules.body_cloud_depth import BodyCloudDepth
from dimos.agents.graph.modules.front_camera_decode import FrontCameraDecoder
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder
from dimos.agents.graph.modules.skills import GraphSkillContainer
from dimos.agents.graph.system_prompt import GRAPH_SYSTEM_PROMPT
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.deeprobotics.m20.blueprints.m20 import vendor_stack

m20_graph_agent = autoconnect(
    vendor_stack(),
    FrontCameraDecoder.blueprint(),
    BodyCloudDepth.blueprint(),
    LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        segmenter_backend="oneformer",
        enrich=True,
        enrich_captions=True,
        enrich_rooms_backend="stream",
        pose_is_optical=False,
        sparse_stride=1,
    ).remappings(
        [
            (LiveGraphBuilder, "color_camera_info", "front_camera_info"),
            (LiveGraphBuilder, "depth_camera_info", "front_camera_info"),
        ]
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=GRAPH_SYSTEM_PROMPT),
)
