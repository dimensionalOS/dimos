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

"""A calibrated sensor mount must not rotate or translate the reported robot pose."""

import math

import pytest

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.robot.assets.model import RobotModel
from dimos.robot.galaxea.r1pro.lio import R1ProLioConfig, base_pose, mount_transforms


def test_tilted_replacement_lidar_reports_base_pose() -> None:
    model = RobotModel.from_root_link("base_link").with_fixed_frame(
        "front_lidar", "base_link", xyz=(0.3, 0.0, 0.25), rpy=(0.0, math.pi / 2, 0.0)
    )
    config = R1ProLioConfig(model=model, chassis_lidar_frame="front_lidar")
    lidar_to_base, base_to_sensor = mount_transforms(config)
    measured = Odometry(ts=10.0, frame_id="odom")
    measured.pose.pose.position = Vector3(0.3, 0.0, 0.25)
    measured.pose.pose.orientation = Quaternion.from_euler(Vector3(0.0, math.pi / 2, 0.0))

    pose = base_pose(measured, lidar_to_base)

    assert list(pose.position) == pytest.approx([0.0, 0.0, 0.0])
    assert abs(pose.orientation.w) == pytest.approx(1.0)
    assert pose.frame_id == "odom"
    assert pose.ts == 10.0
    assert base_to_sensor.child_frame_id == "front_lidar"
