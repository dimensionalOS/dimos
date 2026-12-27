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
    "drone-agentic": "dimos.robot.drone.blueprints.agentic.drone_agentic:drone_agentic",
    "drone-basic": "dimos.robot.drone.blueprints.basic.drone_basic:drone_basic",
}


all_modules: dict[str, str] = {
    "drone-camera-module": "dimos.robot.drone.camera_module.DroneCameraModule",
    "drone-connection-module": "dimos.robot.drone.connection_module.DroneConnectionModule",
    "drone-tracking-module": "dimos.robot.drone.drone_tracking_module.DroneTrackingModule",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.agents.agent": "dimos-agents",
    "dimos.agents.mcp.mcp_server": "dimos-agents",
    "dimos.agents.skills.google_maps_skill_container": "dimos-agents",
    "dimos.agents.skills.observe_skill": "dimos-agents",
    "dimos.agents.skills.osm": "dimos-agents",
    "dimos.models.qwen.video_query": "dimos-models",
}
