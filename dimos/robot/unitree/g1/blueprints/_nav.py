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

"""The G1's navigation stack: voxel map, planners and follower over Point-LIO, and relocalization against a premap."""

from __future__ import annotations

from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.mapping.relocalization.cloud_relocalizer import MID360_NAV
from dimos.mapping.relocalization.module import PremapModule
from dimos.navigation.embodiment.base import Embodiment
from dimos.navigation.embodiment.g1 import G1
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.robot.unitree.g1.config import G1_LIDAR_FRAME

# The frame the ray tracer, planners and premap work in: relocalization places the premap in it
# once and then moves world -> map (identity until a fix moves it)
WORLD_FRAME = "world"
# Point-LIO's odometry frame
MAP_FRAME = "map"
# s per Mid-360 sweep at 10 Hz
MID360_SWEEP_S = 0.1
VOXEL_SIZE_M = 0.08
WALL_CLEARANCE_M = 0.1
PLANNER_VIZ_HZ = 2.0
# Far returns cost the most to raytrace and carve the least reliable space.
MID360_MAX_RANGE_M = 15.0


def g1_nav_stack(embodiment: Embodiment = G1, odom_frame: str = "") -> MetaBlueprint:
    """Voxel map, planners and follower for a G1 whose step and body limits are `embodiment`'s.

    ``odom_frame``: when set, only that frame's transform is matched to each scan's stamp."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=VOXEL_SIZE_M,
            max_range=MID360_MAX_RANGE_M,
            global_emit_every=50,
            # the local map spans the median ray, not the 95th: with the premap loaded, 95% made it most of the building
            region_percentile=50.0,
            world_frame=WORLD_FRAME,
            odom_frame=odom_frame,
        ),
        MLSPlannerNative.blueprint(
            world_frame=WORLD_FRAME,
            voxel_size=VOXEL_SIZE_M,
            robot_height=embodiment.height,
            start_z_offset_m=embodiment.base_height,
            wall_clearance_m=WALL_CLEARANCE_M,
            step_threshold_m=embodiment.steppable,
            viz_publish_hz=PLANNER_VIZ_HZ,
        ).remappings(
            [
                (MLSPlannerNative, "global_map", "global_map_unused"),
                (MLSPlannerNative, "path", "planner_path"),
            ]
        ),
        LocalPlannerNative.blueprint(embodiment=embodiment, world_frame=WORLD_FRAME),
        TrajectoryFollowerNative.blueprint(embodiment=embodiment),
        MovementManager.blueprint(),
    )


def g1_relocalization() -> Blueprint:
    """Continuous relocalization against the premap, matching a live map built from Point-LIO's scans (each placed by tf at its stamp)."""
    return PremapModule.blueprint(
        world_frame=WORLD_FRAME,
        map_frame="premap",
        # at 0.2 m voxels a right match scores ~0.5-0.7, a wrong one ~0.25-0.35
        relocalize=MID360_NAV.model_copy(update={"fitness_threshold": 0.65, "threads": 1}),
        # scans placed in map (odometry), so a world -> map jump leaves the kept live map as it was
        live_cloud="lidar",
        lidar_live_map=True,
        relocalize_once=False,
        new_map=True,
        # an attempt every 10th sweep, about once a second
        match_interval_s=0.0,
        attempt_after_frames=[G1_LIDAR_FRAME],
        attempt_every_sweeps=10,
        min_local_points=2_000,
        live_voxel_m=0.2,
        match_radius_m=15.0,
        scan_tf_tolerance_s=2 * MID360_SWEEP_S,
        # a lost fix keeps refining by ICP and never falls back to a whole-premap search
        global_after_refusals=0,
    )
