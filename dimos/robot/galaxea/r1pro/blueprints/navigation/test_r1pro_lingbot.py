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

from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_lingbot_nav import r1pro_lingbot_nav
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_lingbot_replay import (
    r1pro_lingbot_replay,
)


def test_hardware_replaces_depth_and_separates_odometry():
    blueprint = r1pro_lingbot_nav.solidify()
    atoms = {atom.name: atom for atom in blueprint.blueprints}
    assert "lingbotdepth" in atoms
    assert "r1proheaddepth" not in atoms
    mapping = blueprint.remapping_map
    assert mapping["r1prolio", "pose"] == mapping["danholonomictc", "odom"] == "pointlio_base_pose"
    assert mapping["r1proconnection", "odom"] != mapping["danholonomictc", "odom"]
    assert (
        mapping["lingbotdepth", "depth_cloud"] == mapping["urdfmanagerpointclearing", "pointcloud"]
    )
    assert (
        mapping["urdfmanagerpointclearing", "filtered_pointcloud"]
        == mapping["mappingcloudrouter", "pointcloud"]
    )
    assert mapping["lingbotdepth", "lidar_reference"] == "measured_lidar"
    assert atoms["mlsplannernative"].kwargs["surface_closing_radius"] == 0


def test_replay_isolates_all_topics_and_has_no_hardware():
    blueprint = r1pro_lingbot_replay.solidify()
    assert {atom.module.name for atom in blueprint.blueprints} == {
        "lingbotreplay",
        "lingbotdepth",
        "mappingcloudrouter",
        "raytracingvoxelmap",
        "mlsplannernative",
        "danholonomictc",
        "movementmanager",
    }
    assert all(value.startswith("lingbot_replay/") for value in blueprint.remapping_map.values())
    assert (
        blueprint.remapping_map["lingbot_replay/movementmanager", "cmd_vel"]
        == "lingbot_replay/cmd_vel"
    )
