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

"""Record dual OpenYAM Quest demonstrations with the rig's three D405 cameras."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.imitation.collection.recorder import collect
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    DUAL_OPENYAM_CAMERAS,
    dual_openyam_collection_camera,
    dual_openyam_leader_collection_profile,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import build_dual_openyam_webxr

# Same features as the leader collection, so one policy can train on both.
_profile = dual_openyam_leader_collection_profile().model_copy(
    update={"metadata": {"name": "dual-openyam-quest-d405", "robot_type": "dual_openyam"}}
)

# B starts and saves a take and Y discards it, so B must not also send the arms to zero.
dual_openyam_quest_d405_collection = autoconnect(
    collect(profile=_profile),
    EpisodeMonitorModule.blueprint(instance_name="episodes"),
    build_dual_openyam_webxr(
        visualization=ViserVisualizationConfig(host="0.0.0.0"), zero_button=None
    ),
    *[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS],
)
