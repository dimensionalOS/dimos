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

import pytest

pytest.importorskip("pxr")

from dimos.sim2.sensors.imu.modules.imu import ImuConfig, ImuModuleConfig


def test_an_imu_without_its_own_usd_is_one_rigid_frame_under_its_root() -> None:
    config = ImuModuleConfig(sensor=ImuConfig("imu link"), root_frame="head_imu")
    assert config.usd.top_frame == "head_imu"
    # Its frame is named as USD names a prim.
    assert config.sensor.frame_id == config.usd.root_link == "head_imu/imu_link"
