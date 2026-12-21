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

Live overlay expects ``color_image``, pose, ``sparse_depth``, and camera info from
outside this package. It does not auto-replay a ScanNet episode.

Replay overlay takes ``episode`` via module config / CLI on ``GraphReplaySource``
and matching ``enrich_episode`` / ``memory_scope`` on ``LiveGraphBuilder`` when
room enrich or a scoped memory bank is desired.
"""

from dimos.agents.agent import Agent
from dimos.agents.graph.live_graph import LiveGraphBuilder
from dimos.agents.graph.replay_source import GraphReplaySource
from dimos.agents.graph.skills import GraphSkillContainer
from dimos.agents.graph.system_prompt import GRAPH_SYSTEM_PROMPT
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.web_human_input import WebInput
from dimos.core.coordination.blueprints import autoconnect

# Live path: bring your own streams. No ScanNet fallback, no episode pin.
m20_graph_agent = autoconnect(
    LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        use_artifact_centers=False,
        enrich=True,
        enrich_captions=True,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=GRAPH_SYSTEM_PROMPT),
    WebInput.blueprint(),
).global_config(n_workers=8)

# Replay path: set episode (and optional enrich_episode / memory_scope) via config.
# Example:
#   dimos run m20-graph-agent-replay \
#     --GraphReplaySource.episode=003-scannet-scene0762_00 \
#     --LiveGraphBuilder.enrich_episode=003-scannet-scene0762_00 \
#     --LiveGraphBuilder.memory_scope=003-scannet-scene0762_00
m20_graph_agent_replay = autoconnect(
    GraphReplaySource.blueprint(use_artifact_centers=False),
    LiveGraphBuilder.blueprint(
        live_wait_s=0.0,
        sparse_stride=1,
        segment=True,
        use_artifact_centers=False,
        enrich=True,
        enrich_captions=True,
    ),
    GraphSkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=GRAPH_SYSTEM_PROMPT),
    WebInput.blueprint(),
).global_config(n_workers=8)
