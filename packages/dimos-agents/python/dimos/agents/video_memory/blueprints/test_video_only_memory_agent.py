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

from pathlib import Path

from dimos.agents.video_memory.blueprints.video_only_memory_agent import (
    video_memory_from_recording,
    video_only_memory_agent,
)
from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.core.coordination.blueprints import Blueprint


def _module_names(solid: Blueprint) -> set[str]:
    return {atom.name for atom in solid.active_blueprints}


def test_videos_only_blueprint_has_no_pose_or_lidar() -> None:
    solid = video_only_memory_agent.solidify()
    names = _module_names(solid)
    assert "videomemorybuilder" in names
    assert "videomemoryskillcontainer" in names
    assert "agent" in names
    assert "mcpserver" in names
    builder = VideoMemoryBuilder.module_info()
    assert {stream.name for stream in builder.inputs} == {"color_image"}
    stream_names = {stream.name for atom in solid.active_blueprints for stream in atom.streams}
    assert "odom" not in stream_names
    assert "lidar" not in stream_names
    assert "sparse_depth" not in stream_names
    source = (Path(__file__).resolve().parent / "video_only_memory_agent.py").read_text(
        encoding="utf-8"
    )
    assert "LiveGraphBuilder" not in source
    assert "BodyCloudDepth" not in source


def test_recording_blueprint_adds_a_frame_source() -> None:
    solid = video_memory_from_recording.solidify()
    names = _module_names(solid)
    assert "videorecordingsource" in names
    assert "videomemorybuilder" in names
