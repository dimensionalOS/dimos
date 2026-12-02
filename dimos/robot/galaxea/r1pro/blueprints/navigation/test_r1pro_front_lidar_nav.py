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

from dimos.hardware.sensors.lidar.livox.module import Mid360
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_front_lidar_nav import (
    r1pro_front_lidar_nav,
)
from dimos.robot.galaxea.r1pro.head_depth import R1ProHeadDepth
from dimos.robot.galaxea.r1pro.lio import R1ProLio, R1ProPointLio
from dimos.robot.urdf_manager_point_clearing import UrdfManagerPointClearing


def test_front_lidar_uses_one_mount_without_inferred_depth() -> None:
    blueprint = r1pro_front_lidar_nav.solidify()
    atoms = {atom.module: atom for atom in blueprint.active_blueprints}

    assert R1ProHeadDepth not in atoms
    assert atoms[R1ProLio].kwargs["model"] == atoms[UrdfManagerPointClearing].kwargs["model"]
    assert atoms[R1ProLio].kwargs["chassis_lidar_frame"] == "lidar_front_link"
    assert atoms[Mid360].kwargs["frame_id"] == atoms[R1ProPointLio].kwargs["sensor_frame_id"]
    assert "lidar_ip" not in atoms[Mid360].kwargs  # Never silently open the factory sensor.
    mapping = blueprint.remapping_map
    assert mapping["r1propointlio", "lidar"] == mapping["urdfmanagerpointclearing", "pointcloud"]
    assert mapping["urdfmanagerpointclearing", "filtered_pointcloud"] == "lidar"
