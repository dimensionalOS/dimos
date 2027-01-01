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

"""The composed M20 graph-agent run starts the robot stack and graph together."""

from __future__ import annotations

from pathlib import Path

import pytest

from dimos.agents.blueprints.m20_graph_agent import m20_graph_agent
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder, LiveGraphBuilderConfig
from dimos.core.coordination.blueprints import Blueprint, ChoiceResolutionError
from dimos.msgs.sensor_msgs.Image import Image
from dimos.orchestration.orchestrator import Orchestrator
from dimos.robot.all_blueprints import all_blueprints
from dimos.robot.deeprobotics.m20.blueprints.m20 import m20

_BLUEPRINTS_PY = Path(__file__).resolve().parent / "m20_graph_agent.py"


def _stream_topic(solid: Blueprint, module_name: str, stream_name: str) -> tuple[object, type]:
    atom = next(item for item in solid.active_blueprints if item.name == module_name)
    stream = next(item for item in atom.streams if item.name == stream_name)
    topic = solid.remapping_map.get((module_name, stream_name), stream_name)
    return topic, stream.type


def test_composed_blueprint_joins_m20_and_graph_in_one_run() -> None:
    source = _BLUEPRINTS_PY.read_text(encoding="utf-8")
    assert "m20_graph_agent_replay" not in source
    assert "GraphReplaySource" not in source
    assert "serve_coordinator_rpc" not in source
    assert "sparse_stride=1" in source

    solid = m20_graph_agent.solidify()
    vendor = m20.solidify()
    assert solid.global_config_overrides.get("domain_id") == vendor.global_config_overrides.get(
        "domain_id"
    )
    assert solid.global_config_overrides.get("n_workers") == vendor.global_config_overrides.get(
        "n_workers"
    )
    assert solid.global_config_overrides.get("serve_coordinator_rpc") is not False

    builder = "livegraphbuilder"
    assert solid.remapping_map.get((builder, "color_camera_info"), "color_camera_info") == (
        "front_camera_info"
    )
    assert solid.remapping_map.get((builder, "depth_camera_info"), "depth_camera_info") == (
        "front_camera_info"
    )
    assert (
        solid.remapping_map.get(("bodyclouddepth", "color_image"), "color_image") == "color_image"
    )
    assert solid.remapping_map.get((builder, "sparse_depth"), "sparse_depth") == "sparse_depth"
    assert (
        solid.remapping_map.get((builder, "projection_pose"), "projection_pose")
        == "projection_pose"
    )
    assert solid.remapping_map.get((builder, "color_image"), "color_image") == "color_image"
    decoder_topic, decoder_type = _stream_topic(solid, "frontcameradecoder", "color_image")
    assert decoder_topic == "color_image"
    assert decoder_type is Image
    for consumer in ("bodyclouddepth", "livegraphbuilder"):
        topic, stream_type = _stream_topic(solid, consumer, "color_image")
        assert topic == decoder_topic
        assert stream_type is decoder_type

    names = {atom.name for atom in solid.active_blueprints}
    vendor_names = {atom.name for atom in vendor.active_blueprints}
    assert vendor_names <= names
    assert "frontcameradecoder" in names
    assert "bodyclouddepth" in names
    assert "livegraphbuilder" in names
    assert "graphskillcontainer" in names
    assert "mcpserver" in names
    assert "agent" in names

    defaults = LiveGraphBuilderConfig()
    assert defaults.memory_scope is None
    assert defaults.enrich_rooms_backend == "stream"
    assert defaults.segmenter_backend == "oneformer"
    assert defaults.pose_is_optical is False
    live_atom = LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        enrich=True,
        enrich_captions=True,
        enrich_rooms_backend="stream",
    ).blueprints[0]
    assert live_atom.kwargs.get("enrich_rooms_backend") == "stream"


def test_navigation_blueprint_stays_separate() -> None:
    assert all_blueprints["m20"] == "dimos.robot.deeprobotics.m20.blueprints.m20:m20"
    assert all_blueprints["m20-graph-agent"] == (
        "dimos.agents.blueprints.m20_graph_agent:m20_graph_agent"
    )
    names = {atom.name for atom in m20.solidify().active_blueprints}
    assert "frontcameradecoder" not in names
    assert "livegraphbuilder" not in names


def test_graph_preset_keeps_the_patrol_choice_and_pins_vendor() -> None:
    default = m20_graph_agent.solidify()
    without_patrol = m20_graph_agent.solidify(choices={"M20Orchestrator": "off"})
    assert any(atom.module is Orchestrator for atom in default.active_blueprints)
    assert not any(atom.module is Orchestrator for atom in without_patrol.active_blueprints)
    with pytest.raises(ChoiceResolutionError, match="inactive choices: M20Mode"):
        m20_graph_agent.solidify(choices={"M20Mode": "sim"})
