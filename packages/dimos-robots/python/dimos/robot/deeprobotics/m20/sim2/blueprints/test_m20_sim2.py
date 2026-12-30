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

from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2 import m20_sim2
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy import M20AirySimConfig


def test_its_voxel_map_sends_no_global_map_and_nothing_reads_one():
    blueprint = m20_sim2.solidify()
    atoms = blueprint.active_blueprints
    (voxel_map,) = [atom for atom in atoms if atom.module is RayTracingVoxelMap]
    assert voxel_map.kwargs["global_emit_every"] == 0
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


def test_its_local_map_reaches_85_percent_of_the_airys_scan_range():
    (voxel_map,) = [
        atom for atom in m20_sim2.solidify().active_blueprints if atom.module is RayTracingVoxelMap
    ]
    airy_range_m = M20AirySimConfig.model_validate({}).sensor.max_range
    assert voxel_map.kwargs["max_range"] == pytest.approx(0.85 * airy_range_m)
