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

"""The composed M20 videos-only memory run keeps the robot stack and host memory."""

import pytest

from dimos.agents.blueprints.m20_video_memory_agent import m20_video_memory_agent
from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.core.coordination.blueprints import Blueprint, ChoiceResolutionError
from dimos.msgs.sensor_msgs.Image import Image
from dimos.orchestration.orchestrator import Orchestrator
from dimos.robot.all_blueprints import all_blueprints
from dimos.robot.deeprobotics.m20.blueprints.m20 import m20


def _stream_topic(solid: Blueprint, module_name: str, stream_name: str) -> tuple[object, type]:
    atom = next(item for item in solid.active_blueprints if item.name == module_name)
    stream = next(item for item in atom.streams if item.name == stream_name)
    topic = solid.remapping_map.get((module_name, stream_name), stream_name)
    return topic, stream.type


def test_composed_blueprint_joins_m20_camera_and_video_memory() -> None:
    solid = m20_video_memory_agent.solidify()
    vendor = m20.solidify()
    names = {atom.name for atom in solid.active_blueprints}
    vendor_names = {atom.name for atom in vendor.active_blueprints}
    assert vendor_names <= names
    assert "frontcameradecoder" in names
    assert "videomemorybuilder" in names
    assert "videomemoryskillcontainer" in names
    assert "mcpserver" in names
    assert "agent" in names
    assert "livegraphbuilder" not in names
    assert "bodyclouddepth" not in names

    decoder_topic, decoder_type = _stream_topic(solid, "frontcameradecoder", "color_image")
    memory_topic, memory_type = _stream_topic(solid, "videomemorybuilder", "color_image")
    assert decoder_topic == "color_image"
    assert decoder_type is Image
    assert memory_topic == decoder_topic
    assert memory_type is decoder_type
    assert {stream.name for stream in VideoMemoryBuilder.module_info().inputs} == {
        "color_image",
        "recording_done",
    }


def test_video_memory_preset_keeps_the_patrol_choice_and_pins_vendor() -> None:
    default = m20_video_memory_agent.solidify()
    without_patrol = m20_video_memory_agent.solidify(choices={"M20Orchestrator": "off"})
    assert any(atom.module is Orchestrator for atom in default.active_blueprints)
    assert not any(atom.module is Orchestrator for atom in without_patrol.active_blueprints)
    with pytest.raises(ChoiceResolutionError, match="inactive choices: M20Mode"):
        m20_video_memory_agent.solidify(choices={"M20Mode": "sim"})


def test_navigation_and_graph_blueprints_stay_separate() -> None:
    assert all_blueprints["m20"] == "dimos.robot.deeprobotics.m20.blueprints.m20:m20"
    assert all_blueprints["m20-graph-agent"] == (
        "dimos.agents.blueprints.m20_graph_agent:m20_graph_agent"
    )
    assert all_blueprints["m20-video-memory-agent"] == (
        "dimos.agents.blueprints.m20_video_memory_agent:m20_video_memory_agent"
    )
    names = {atom.name for atom in m20.solidify().active_blueprints}
    assert "videomemorybuilder" not in names
    assert "frontcameradecoder" not in names
