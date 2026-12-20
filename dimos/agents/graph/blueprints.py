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

"""Graph-agent overlays. The M20 connection and nav blueprints stay unchanged."""

from dimos.agents.graph.live_graph import LiveGraphBuilder
from dimos.agents.graph.replay_source import GraphReplaySource
from dimos.agents.graph.skills import GraphSkillContainer
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect

# Live path: expects color_image, odom or slam_odom, and sparse_depth from
# outside this overlay. Object names come from the offboard OneFormer pass.
# Falls back to ScanNet replay of those same three streams when they stay empty.
m20_graph_agent = autoconnect(
    LiveGraphBuilder.blueprint(
        fallback_episode="002-scannet-scene0709_00",
        live_wait_s=2.0,
        segment=True,
        use_artifact_centers=False,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
)

# Replay path: publishes RGB, pose, and sparse depth. The builder names objects
# from that RGB; artifact centers stay off unless use_artifact_centers is set.
m20_graph_agent_replay = autoconnect(
    GraphReplaySource.blueprint(use_artifact_centers=False),
    LiveGraphBuilder.blueprint(
        live_wait_s=0.0,
        sparse_stride=1,
        segment=True,
        use_artifact_centers=False,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
)
