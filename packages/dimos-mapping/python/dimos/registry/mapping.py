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
# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "relocalize-mid360": "dimos.mapping.relocalization.blueprints:relocalize_mid360",
}


all_modules: dict[str, str] = {
    "cost-mapper": "dimos.mapping.costmapper.CostMapper",
    "dim-slam": "dimos.mapping.dim_slam.dim_slam.DimSlam",
    "fiducial-relocalization": "dimos.mapping.relocalization.modules.fiducial_relocalization.FiducialRelocalization",
    "lidar-relocalization": "dimos.mapping.relocalization.modules.lidar_relocalization.LidarRelocalization",
    "mesh-module": "dimos.mapping.experimental.mesh.MeshModule",
    "odometry-hist": "dimos.mapping.odometry_hist.OdometryHist",
    "point-cloud-box-filter": "dimos.mapping.pointclouds.box_filter.PointCloudBoxFilter",
    "premap-module": "dimos.mapping.relocalization.module.PremapModule",
    "ray-tracing-voxel-map": "dimos.mapping.ray_tracing.module.RayTracingVoxelMap",
    "recording-player": "dimos.mapping.relocalization.blueprints.RecordingPlayer",
    "riding-box-filter": "dimos.mapping.pointclouds.riding_box_filter.RidingBoxFilter",
    "voxel-grid-mapper": "dimos.mapping.voxels.module.VoxelGridMapper",
}


all_commands: dict[str, str] = {
    "map": "dimos.mapping.subcommands.map",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
