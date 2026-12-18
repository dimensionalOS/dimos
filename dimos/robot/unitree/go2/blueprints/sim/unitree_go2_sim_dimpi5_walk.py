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

"""A simulated Go2 navigating the street dimpi5 walked (its Point-LIO map), among four pedestrians walking stretches of that same walk: send it a goal from Controller."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.navigation.embodiment.go2 import GO2
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.packages.sim2.modules.l1.module import SimL1
from dimos.packages.sim2.modules.pedestrian.module import PedestrianSim
from dimos.packages.sim2.protocols.environments import DIMPI5_WALK
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.robot.unitree.go2.blueprints.navigation.go2_nav import (
    BODY_DILATE_M,
    WALL_CLEARANCE_M,
    planner_viz_hz,
    viz_sweep_cells,
)
from dimos.robot.unitree.go2.nav_3d_config import ray_tracing_config, voxel_size
from dimos.robot.unitree.go2.webrtc_sim import Go2WebRtcSim
from dimos.visualization.vis_module import vis_module

MOUNTS = DIMPI5_WALK.mounts

# Each walker: its spawn point, its pace (people on a street walk at different ones), and its route, where the recorder walked from that spawn point on, as (x, y) in metres (map_environment.py writes them).
WALKERS = [
    (
        MOUNTS.walker_0,
        1.3,
        [
            (0.0, 0.0),
            (1.28, -0.95),
            (2.53, -1.72),
            (3.68, -2.61),
            (4.94, -3.43),
            (6.12, -4.28),
            (7.33, -5.13),
        ],
    ),
    (
        MOUNTS.walker_1,
        1.1,
        [
            (0.0, 0.0),
            (0.7, -1.36),
            (1.67, -2.48),
            (2.86, -3.43),
            (4.0, -4.36),
            (5.18, -5.2),
            (6.36, -6.16),
        ],
    ),
    (
        MOUNTS.walker_2,
        1.4,
        [(0.0, 0.0), (1.23, -0.81), (2.21, -1.55), (2.82, -2.01), (3.98, -3.01), (5.19, -3.96)],
    ),
    (
        MOUNTS.walker_3,
        1.2,
        [
            (0.0, 0.0),
            (1.19, -0.99),
            (1.86, -2.27),
            (2.43, -3.63),
            (2.96, -4.02),
            (3.19, -4.47),
            (4.37, -5.45),
        ],
    ),
]

# The sim Go2's frames on tf: its odometry frame on the robot spawn point, and its body.
ODOM_FRAME = f"{MOUNTS.robot.name}/odom"
BODY_FRAME = f"{MOUNTS.robot.name}/base_link"

# Go2 navigation as go2_nav composes it, with its world and body frames the sim Go2's.
_nav = autoconnect(
    RayTracingVoxelMap.blueprint(
        **ray_tracing_config.model_copy(
            update={"viz_sweep_cells": viz_sweep_cells, "world_frame": ODOM_FRAME}
        ).model_dump(exclude_unset=True)
    ),
    MLSPlannerNative.blueprint(
        world_frame=ODOM_FRAME,
        base_frame=BODY_FRAME,
        voxel_size=voxel_size,
        robot_height=0.4,
        surface_closing_radius=0.4,
        wall_clearance_m=WALL_CLEARANCE_M,
        wall_buffer_m=0.2,
        wall_buffer_weight=20.0,
        step_threshold_m=0.16,
        step_penalty_weight=4.0,
        viz_publish_hz=planner_viz_hz,
        viz_sweep_cells=viz_sweep_cells,
    ).remappings(
        [
            (MLSPlannerNative, "global_map", "global_map_unused"),
            (MLSPlannerNative, "path", "planner_path"),
        ]
    ),
    LocalPlannerNative.blueprint(
        embodiment=GO2, body_dilate_m=BODY_DILATE_M, world_frame=ODOM_FRAME, base_frame=BODY_FRAME
    ),
    TrajectoryFollowerNative.blueprint(embodiment=GO2, base_frame=BODY_FRAME),
    MovementManager.blueprint(),
)

unitree_go2_sim_dimpi5_walk = autoconnect(
    MujocoSim.blueprint(env=DIMPI5_WALK),
    *(PedestrianSim.attach(mount, route=route, speed=speed) for mount, speed, route in WALKERS),
    on_mount(
        autoconnect(
            Go2WebRtcSim.blueprint(attached_to=MOUNTS.robot.name),
            # Its L1's voxel map at 10 Hz, as a real Go2's GO2Connection sends it.
            on_mount(
                SimL1.blueprint(attached_to=Go2WebRtcSim.mounts.l1.name, period=0.1),
                Go2WebRtcSim.mounts.l1,
                shared={"lidar"},
            ),
        ),
        MOUNTS.robot,
        # Where a real Go2's GO2Connection has them, so the Go2 nav stack drives it as it would a real one.
        shared={"cmd_vel", "odom", "lidar", "color_image", "camera_info"},
    ),
    _nav,
    vis_module(viewer_backend=global_config.viewer),
).global_config(n_workers=9)
