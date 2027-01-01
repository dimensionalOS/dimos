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

"""A Mid-360 with Point-LIO that also builds a map: as plain voxels, or by ray tracing."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.mapping.voxels.module import VoxelGridMapper
from dimos.visualization.vis_module import vis_module

voxel_size = 0.05

mid360_pointlio_voxels = autoconnect(
    mid360_for_pointlio(),
    PointLio.blueprint(),
    VoxelGridMapper.blueprint(voxel_size=voxel_size, carve_columns=False),
    vis_module(
        global_config.viewer,
        rerun_config={
            "visual_override": {
                "world/lidar": None,
                "world/lidar_raw": None,
            },
        },
    ),
).global_config(n_workers=4, robot_model="mid360_pointlio_voxels")

mid360_pointlio_ray_trace = autoconnect(
    mid360_for_pointlio(),
    PointLio.blueprint(),
    RayTracingVoxelMap.blueprint(voxel_size=voxel_size),
    vis_module(
        global_config.viewer,
        rerun_config={
            "visual_override": {
                "world/lidar": None,
                "world/lidar_raw": None,
            },
        },
    ),
).global_config(n_workers=4, robot_model="mid360_pointlio_ray_trace")
