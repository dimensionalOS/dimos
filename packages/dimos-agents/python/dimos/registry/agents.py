# Copyright 2025-2026 Dimensional Inc.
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

# This file is auto-generated. Do not edit manually.
# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "demo-agent": "dimos.agents.demo_agent:demo_agent",
    "demo-capabilities": "dimos.agents.demos.demo_capabilities:demo_capabilities",
    "demo-google-maps-skill": "dimos.agents.skills.demo_google_maps_skill:demo_google_maps_skill",
    "demo-gps-nav": "dimos.agents.skills.demo_gps_nav:demo_gps_nav",
    "demo-mcp-stress-test": "dimos.agents.blueprints.demo_mcp_stress_test:demo_mcp_stress_test",
    "demo-skill": "dimos.agents.skills.demo_skill:demo_skill",
    "m20-graph-agent": "dimos.agents.graph.blueprints.m20_graph_agent:m20_graph_agent",
    "m20-graph-agent-replay": "dimos.agents.graph.blueprints.m20_graph_agent:m20_graph_agent_replay",
}


all_modules: dict[str, str] = {
    "agent": "dimos.agents.agent.Agent",
    "b-box-navigation-module": "dimos.agents.skills.visual_servoing.bbox_navigation.BBoxNavigationModule",
    "demo-calculator-skill": "dimos.agents.skills.demo_calculator_skill.DemoCalculatorSkill",
    "demo-monitoring": "dimos.agents.demos.demo_capabilities.DemoMonitoring",
    "demo-robot": "dimos.agents.skills.demo_robot.DemoRobot",
    "demo-robot-actions": "dimos.agents.demos.demo_capabilities.DemoRobotActions",
    "demo-sensors": "dimos.agents.demos.demo_capabilities.DemoSensors",
    "google-maps-skill-container": "dimos.agents.skills.google_maps_skill_container.GoogleMapsSkillContainer",
    "gps-nav-skill-container": "dimos.agents.skills.gps_nav_skill.GpsNavSkillContainer",
    "graph-replay-source": "dimos.agents.graph.modules.replay_source.GraphReplaySource",
    "graph-skill-container": "dimos.agents.graph.modules.skills.GraphSkillContainer",
    "harness-runtime": "dimos.agents.harness.runtime.harness_runtime.HarnessRuntime",
    "live-graph-builder": "dimos.agents.graph.modules.live_graph.LiveGraphBuilder",
    "mcp-server": "dimos.agents.mcp.mcp_server.McpServer",
    "navigation-skill-container": "dimos.agents.skills.navigation.NavigationSkillContainer",
    "observe-skill": "dimos.agents.skills.observe_skill.ObserveSkill",
    "osm-skill": "dimos.agents.skills.osm.OsmSkill",
    "person-follow-skill-container": "dimos.agents.skills.person_follow.PersonFollowSkillContainer",
    "speak-skill": "dimos.agents.skills.speak_skill.SpeakSkill",
    "teleop-skills": "dimos.agents.skills.teleop_skills.TeleopSkills",
    "type-safe-agent": "dimos.agents.typesafe.agent.TypeSafeAgent",
    "type-safe-navigation-agent": "dimos.agents.typesafe.navigation.TypeSafeNavigationAgent",
    "vlm-agent": "dimos.agents.vlm_agent.VLMAgent",
    "voice-input": "dimos.agents.voice_input.VoiceInput",
}


all_commands: dict[str, str] = {
    "agent": "dimos.agents.subcommands.agent",
    "agent-send": "dimos.agents.subcommands.agent_send",
    "agentspy": "dimos.agents.subcommands.agentspy",
    "humancli": "dimos.agents.subcommands.humancli",
    "mcp": "dimos.agents.subcommands.mcp",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.control.tasks.operator_hold_task.operator_hold_spec": "dimos-control",
    "dimos.control.tasks.operator_hold_task.operator_hold_task": "dimos-control",
    "dimos.mapping.google_maps.google_maps": "dimos-mapping",
    "dimos.mapping.osm.current_location_map": "dimos-mapping",
    "dimos.models.segmentation.edge_tam": "dimos-models",
    "dimos.models.vl.create": "dimos-models",
    "dimos.models.vl.qwen": "dimos-models",
}
