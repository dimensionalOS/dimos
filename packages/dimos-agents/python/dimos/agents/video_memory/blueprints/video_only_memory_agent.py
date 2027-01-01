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

"""Videos-only memory agent. Input is a color stream; no odometry or lidar.

Usage for the public blueprints is in
``packages/dimos-agents/docs/capabilities/agents/video-memory.md``.
``video-memory-from-recording`` needs ``frames_dir`` or ``video_path``.
"""

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.agents.video_memory.modules.recording_source import VideoRecordingSource
from dimos.agents.video_memory.modules.skills import VideoMemorySkillContainer
from dimos.agents.video_memory.system_prompt import VIDEO_MEMORY_SYSTEM_PROMPT
from dimos.core.coordination.blueprints import autoconnect

video_only_memory_agent = autoconnect(
    VideoMemoryBuilder.blueprint(),
    VideoMemorySkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=VIDEO_MEMORY_SYSTEM_PROMPT),
)

video_memory_from_recording = autoconnect(
    VideoRecordingSource.blueprint(),
    VideoMemoryBuilder.blueprint(),
    VideoMemorySkillContainer.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=VIDEO_MEMORY_SYSTEM_PROMPT),
)
