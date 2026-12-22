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

"""Graph-agent overlays. The M20 connection and nav blueprints stay unchanged.

Live overlay assumes M20 (or another robot) already publishes ``color_image``,
pose / ``slam_odom``, ``sparse_depth``, ``CameraInfo``, and optionally camera tf.
It does not open ScanNet tars, does not SceneSync, and does not auto-replay.

Optional replay overlay may use a ScanNet adapter that publishes those same
streams, or tests may feed synthetic streams. Set ``GraphReplaySource.episode``
(+ optional ``enrich_rooms_backend=scannet`` / ``enrich_episode``) only when
using the ScanNet adapter.

Host chat reaches the agent through ``Agent.human_input`` (MCP / ``dimos agent-send``).
"""

from dimos.agents.agent import Agent
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder
from dimos.agents.graph.modules.replay_source import GraphReplaySource
from dimos.agents.graph.modules.skills import GraphSkillContainer
from dimos.agents.graph.system_prompt import GRAPH_SYSTEM_PROMPT
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect

# Live path: M20 streams in. No ScanNet fallback, no episode pin, stream rooms.
m20_graph_agent = autoconnect(
    LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        segmenter_backend="oneformer",
        use_artifact_centers=False,
        enrich=True,
        enrich_captions=True,
        enrich_rooms_backend="stream",
        pose_is_optical=False,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=GRAPH_SYSTEM_PROMPT),
).global_config(n_workers=8)

# Optional ScanNet replay adapter: publishes the same streams live consumes.
# Example:
#   dimos run m20-graph-agent-replay \
#     --GraphReplaySource.episode=003-scannet-scene0762_00 \
#     --LiveGraphBuilder.memory_scope=003-scannet-scene0762_00 \
#     --LiveGraphBuilder.enrich_rooms_backend=scannet \
#     --LiveGraphBuilder.enrich_episode=003-scannet-scene0762_00
m20_graph_agent_replay = autoconnect(
    GraphReplaySource.blueprint(use_artifact_centers=False),
    LiveGraphBuilder.blueprint(
        live_wait_s=0.0,
        sparse_stride=1,
        segment=True,
        segmenter_backend="oneformer",
        use_artifact_centers=False,
        enrich=True,
        enrich_captions=True,
        enrich_rooms_backend="stream",
        pose_is_optical=True,
        replay_memory=True,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=GRAPH_SYSTEM_PROMPT),
).global_config(n_workers=8)
