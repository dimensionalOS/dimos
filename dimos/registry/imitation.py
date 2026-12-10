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
# Run `pytest dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "learning-collect-webxr-piper": "dimos.imitation.collection.blueprint:learning_collect_webxr_piper",
    "learning-collect-webxr-xarm7": "dimos.imitation.collection.blueprint:learning_collect_webxr_xarm7",
}


all_modules: dict[str, str] = {
    "episode-monitor-module": "dimos.imitation.collection.episode_monitor.EpisodeMonitorModule",
    "le-robot-policy-module": "dimos.imitation.policy.lerobot.module.LeRobotPolicyModule",
    "preset-buttons-module": "dimos.imitation.collection.preset_buttons.PresetButtonsModule",
}


all_commands: dict[str, str] = {
    "imitation": "dimos.imitation.subcommands.imitation",
}
