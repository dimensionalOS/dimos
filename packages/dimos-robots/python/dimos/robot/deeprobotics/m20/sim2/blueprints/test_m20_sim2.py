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

"""What m20-sim2's voxel map publishes, and who reads it."""

import pytest

pytest.importorskip("onnxruntime")

from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264CamerasConfig
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2 import m20_sim2, real_encoder_bitrate_bps


def test_nothing_reads_a_global_map():
    blueprint = m20_sim2.solidify()
    atoms = blueprint.active_blueprints
    readers = [
        atom.module
        for atom in atoms
        for stream in atom.streams
        if stream.name == "global_map"
        and stream.direction == "in"
        and blueprint.remapping_map.get((atom.name, "global_map"), "global_map") == "global_map"
    ]
    assert readers == []


def test_its_planner_plans_on_the_voxel_maps_local_map():
    blueprint = m20_sim2.solidify()
    (planner,) = [atom for atom in blueprint.active_blueprints if atom.module is MLSPlannerNative]
    assert blueprint.remapping_map.get((planner.name, "local_map"), "local_map") == "local_map"


def test_the_camera_twins_send_the_real_encoders_bits_per_pixel():
    driver = RockchipH264CamerasConfig()
    assert real_encoder_bitrate_bps(driver.width, driver.height, driver.fps) == driver.bitrate_bps
    # Half the pixels a second gets half the bits.
    assert real_encoder_bitrate_bps(driver.width, driver.height, driver.fps / 2) == round(
        driver.bitrate_bps / 2
    )
