#!/usr/bin/env python3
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

from dimos.agents.skills.navigation import NavigationSkillContainer
from dimos.agents.skills.observe_skill import ObserveSkill
from dimos.agents.skills.person_follow import PersonFollowSkillContainer
from dimos.agents.skills.speak_skill import SpeakSkill
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.robot.unitree.unitree_skill_container import UnitreeSkillContainer


def _camera_info() -> CameraInfo:
    """The camera of the Go2, or the one of the simulator it runs in."""
    # Imported here because a real Go2 needs neither simulator.
    if global_config.simulation == "mujoco":
        from dimos.robot.unitree.mujoco_connection import MujocoConnection

        return MujocoConnection.camera_info_static
    if global_config.simulation == "dimsim":
        from dimos.robot.unitree.dimsim_connection import DimSimConnection

        return DimSimConnection.camera_info_static
    return GO2Connection.camera_info_static


_common_agentic = autoconnect(
    NavigationSkillContainer.blueprint(),
    ObserveSkill.blueprint(),
    PersonFollowSkillContainer.blueprint(camera_info=_camera_info()),
    UnitreeSkillContainer.blueprint(),
    SpeakSkill.blueprint(),
)
