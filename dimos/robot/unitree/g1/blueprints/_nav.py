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

"""The G1's navigation stack: voxel map, planners and follower over Point-LIO, plus its rerun config."""

from __future__ import annotations

from typing import Any

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.navigation.embodiment.base import Embodiment
from dimos.navigation.embodiment.g1 import G1
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.global_planner.viz import nav_static, nav_visual_override, render_path
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.local_planner.viz import motion_visual_override
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative

WORLD_FRAME = "world"
VOXEL_SIZE_M = 0.08
WALL_CLEARANCE_M = 0.1
PLANNER_VIZ_HZ = 2.0
# Far returns cost the most to raytrace and carve the least reliable space.
MID360_MAX_RANGE_M = 15.0


def g1_nav_stack(embodiment: Embodiment = G1) -> MetaBlueprint:
    """Voxel map, planners and follower for a G1 whose step and body limits are `embodiment`'s."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=VOXEL_SIZE_M,
            max_range=MID360_MAX_RANGE_M,
            global_emit_every=50,
            world_frame=WORLD_FRAME,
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


def g1_nav_rerun_config(embodiment: Embodiment = G1) -> dict[str, Any]:
    """The rerun bridge config for the navigation maps, paths, goal and body box."""
    return {
        "tf_axes": 0.5,
        "static": nav_static(
            embodiment.length, embodiment.width, embodiment.height, WALL_CLEARANCE_M
        ),
        "visual_override": {
            "world/lidar": None,
            "world/planner_path": render_path,
            **nav_visual_override(PLANNER_VIZ_HZ, VOXEL_SIZE_M, WALL_CLEARANCE_M),
            **motion_visual_override(embodiment=embodiment),
        },
    }
