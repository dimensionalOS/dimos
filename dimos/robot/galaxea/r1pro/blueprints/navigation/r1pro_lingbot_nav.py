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

"""R1 Pro navigation with LingBot camera depth and Point-LIO localization."""

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.lidar.pointlio.module import PointLioConfig
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.navigation.experimental.dannav.holonomic_tc.module import DanHolonomicTC
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.perception.lingbot.module import LingBotDepth, LingBotDepthConfig
from dimos.perception.lingbot.router import MappingCloudRouter
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_coordinator import (
    r1pro_control,
    r1pro_lidar_odometry,
)
from dimos.robot.galaxea.r1pro.config import (
    R1PRO_CHASSIS_WIDTH_M,
    R1PRO_MAX_STEP_HEIGHT_M,
    R1PRO_OVERHEAD_CLEARANCE_M,
    R1PRO_ROTATION_DIAMETER_M,
    R1PRO_URDF_MANAGER_CONFIG,
)
from dimos.robot.galaxea.r1pro.lio import R1ProLio, R1ProLioConfig, R1ProPointLio
from dimos.robot.galaxea.r1pro.rerun import r1pro_nav_rerun_config
from dimos.robot.urdf_manager_point_clearing import UrdfManagerPointClearing
from dimos.visualization.vis_module import vis_module

VOXEL_SIZE_M = 0.07
WALL_CLEARANCE_M = R1PRO_ROTATION_DIAMETER_M / 2 + VOXEL_SIZE_M / 2
TF_TOLERANCE_S = 0.5


def r1pro_lingbot_mapping() -> MetaBlueprint:
    """Shared live/replay mapper, planner and follower; consumes body-cleared clouds."""
    return autoconnect(
        LingBotDepth.blueprint().remappings(
            [
                (LingBotDepth, "image", "head_left_color"),
                (LingBotDepth, "camera_info", "head_left_info"),
                (LingBotDepth, "lidar_reference", "measured_lidar"),
                (LingBotDepth, "depth_cloud", "lidar_with_robot"),
            ]
        ),
        MappingCloudRouter.blueprint(
            measured_frame=R1ProLioConfig.model_fields["lidar_frame"].default,
        ).remappings([(MappingCloudRouter, "pointcloud", "body_cleared_cloud")]),
        RayTracingVoxelMap.blueprint(
            voxel_size=VOXEL_SIZE_M,
            max_range=25.0,
            max_cloud_age_s=1.0,
            global_emit_every=50,
            graze_recent_frames=round(
                2
                * (
                    PointLioConfig.model_fields["scan_rate"].default
                    + LingBotDepthConfig.model_fields["max_hz"].default
                )
            ),
            worker_threads=3,
            tf_match_tolerance_s=TF_TOLERANCE_S,
        ),
        MLSPlannerNative.blueprint(
            voxel_size=VOXEL_SIZE_M,
            robot_height=R1PRO_OVERHEAD_CLEARANCE_M,
            start_z_offset_m=0.0,
            # Do not synthesize surfaces across holes in the measured map.
            surface_closing_radius=0.0,
            wall_clearance_m=WALL_CLEARANCE_M,
            wall_buffer_m=R1PRO_CHASSIS_WIDTH_M,
            step_threshold_m=max(R1PRO_MAX_STEP_HEIGHT_M, 2 * VOXEL_SIZE_M),
            viz_publish_hz=0.0,
            worker_threads=2,
        ).remappings([(MLSPlannerNative, "global_map", "global_map_unused")]),
        DanHolonomicTC.blueprint(control_frequency=10.0).remappings(
            [
                (DanHolonomicTC, "odom", "pointlio_base_pose"),
            ]
        ),
        MovementManager.blueprint(),
    )


r1pro_lingbot_nav = autoconnect(
    vis_module(
        viewer_backend=global_config.viewer,
        rerun_config=r1pro_nav_rerun_config(VOXEL_SIZE_M, WALL_CLEARANCE_M, 0.0),
    ),
    r1pro_control(publish_odom_tf=False, enable_imu=False),
    r1pro_lidar_odometry().remappings(
        [
            (R1ProPointLio, "lidar", "lidar_with_robot"),
            (R1ProLio, "pose", "pointlio_base_pose"),
        ]
    ),
    UrdfManagerPointClearing.blueprint(
        **R1PRO_URDF_MANAGER_CONFIG,
        tf_tolerance_s=TF_TOLERANCE_S,
        tf_forward_tolerance_s=TF_TOLERANCE_S,
    ).remappings(
        [
            (UrdfManagerPointClearing, "pointcloud", "lidar_with_robot"),
            (UrdfManagerPointClearing, "filtered_pointcloud", "body_cleared_cloud"),
        ]
    ),
    r1pro_lingbot_mapping(),
).global_config(
    n_workers=19,
    robot_width=R1PRO_CHASSIS_WIDTH_M,
    robot_rotation_diameter=R1PRO_ROTATION_DIAMETER_M,
)
