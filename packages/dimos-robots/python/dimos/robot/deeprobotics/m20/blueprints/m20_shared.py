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


"""The M20's nav stack, relocalization and dimSLAM, reused by both the real robot blueprint (``m20.py``) and the
sim2 blueprint. Split out of ``m20.py`` so reusing these doesn't also import that file's ``sim-bench`` choice,
whose ``EpisodeDriver`` pulls in the nav bench's scorer (mujoco, scipy): seconds a blueprint that never offers
that choice shouldn't pay just to borrow these three functions.
"""

from __future__ import annotations

import math
from typing import Any

from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.mapping.dim_slam.dim_slam import (
    BodyMaskConfig,
    DeskewConfig,
    DimSlam,
    ImuConfig,
    InitialStds,
    LidarConfig,
    ProcessNoise,
)
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.mapping.relocalization.cloud_relocalizer import MID360_NAV
from dimos.mapping.relocalization.module import PremapModule
from dimos.navigation.embodiment.base import Embodiment
from dimos.navigation.embodiment.m20 import M20
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.constants import (
    MAP_FRAME,
    PLANNER_VIZ_HZ,
    PLANNER_VIZ_SWEEP_CELLS,
    VOXEL_SIZE_M,
    WALL_CLEARANCE_M,
    WORLD_FRAME,
)


def m20_nav_stack(
    embodiment: Embodiment = M20,
    lidar: str = "slam_body_points",
    pre_trace_subsample: int = 5,
    ray_subsample: int = 5,
    emit_every: int = 1,
    odom_frame: str = "",
) -> MetaBlueprint:
    """Voxel map, planners and follower for an M20 whose step and body limits are `embodiment`'s; the ray tracer traces the scans on `lidar`.

    ``odom_frame``: when set, only that frame's transform is matched to each scan's stamp, and a world -> odom_frame change
    moves the live voxels. Empty matches the whole chain."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=VOXEL_SIZE_M,
            max_range=25.0,
            # 1 keeps every point: a lidar that voxelizes its own scans needs no more thinning here
            pre_trace_subsample=pre_trace_subsample,
            ray_subsample=ray_subsample,
            emit_every=emit_every,
            global_emit_every=50,
            # the local map spans this percentile of ray lengths: 95 shows more of what changed, but makes huge clouds
            region_percentile=80.0,
            # world->map and the lidar mounts come at most a sweep or two apart: two sweeps of slack, or mid-gap clouds were skipped
            tf_match_tolerance_s=2 * constants.AIRY_SWEEP_S,
            world_frame=WORLD_FRAME,
            # world -> map moves only with corrections, published now and then: match only map down to each scan's stamp
            odom_frame=odom_frame,
            worker_threads=3,
        ).remappings([(RayTracingVoxelMap, "lidar", lidar)]),
        MLSPlannerNative.blueprint(
            world_frame=WORLD_FRAME,
            voxel_size=VOXEL_SIZE_M,
            robot_height=embodiment.height,
            start_z_offset_m=embodiment.base_height,
            wall_clearance_m=WALL_CLEARANCE_M,
            wall_buffer_m=0.85,
            step_threshold_m=embodiment.steppable,
            viz_publish_hz=PLANNER_VIZ_HZ,
            viz_sweep_cells=PLANNER_VIZ_SWEEP_CELLS,
            worker_threads=2,
        ).remappings(
            [
                (MLSPlannerNative, "global_map", "_global_map_unused"),
                (MLSPlannerNative, "path", "planner_path"),
            ]
        ),
        LocalPlannerNative.blueprint(embodiment=embodiment, world_frame=WORLD_FRAME),
        TrajectoryFollowerNative.blueprint(embodiment=embodiment),
        MovementManager.blueprint(),
    )


def m20_relocalization(
    lidar: str = "slam_body_points",
    scan_window: int | None = None,
    attempt_after_frames: list[str] | None = None,
    attempt_every_sweeps: int = 1,
) -> Blueprint:
    """Continuous relocalization against the premap from the scans on `lidar` (each placed by tf at its stamp).

    It matches a live map built from the scans, or with `scan_window` the last that many scans."""
    shared = {
        "world_frame": WORLD_FRAME,
        "map_frame": "premap",
        # body scans placed in map (odometry), so a world -> map jump leaves the kept scans as they were
        "live_cloud": "lidar",
        "relocalize_once": False,
        "new_map": True,
    }
    remappings = [(PremapModule, "lidar", lidar)]
    if scan_window is not None:
        return PremapModule.blueprint(
            **shared,
            relocalize=MID360_NAV.model_copy(
                update={
                    # between a right 7-scan match (~0.8) and the best wrong one (~0.6)
                    "fitness_threshold": 0.65,
                    "min_frames": scan_window,
                    "max_frames": scan_window,
                }
            ),
        ).remappings(remappings)
    return PremapModule.blueprint(
        **shared,
        # 0.65: at 0.2 m voxels a right match scores ~0.5-0.7, a wrong one ~0.25-0.35; one core, as all cores starved GOS's planners
        relocalize=MID360_NAV.model_copy(update={"fitness_threshold": 0.65, "threads": 1}),
        # match the kept live map of the scans, not the preset's window of them
        lidar_live_map=True,
        # attempts are paced by attempt_every_sweeps (a count), not a timer
        match_interval_s=0.0,
        # a standing robot keeps ~6-7k live voxels at 0.2 m, so the first match waits for 2k, under the 20k default
        min_local_points=2_000,
        # coarse enough that a robot that roams the office keeps ~10k points, not ~500k (a global search in seconds, not minutes)
        live_voxel_m=0.2,
        match_radius_m=15.0,
        # dimSLAM poses come about once a sweep: two sweeps of slack, so a cloud that lands before its own pose still finds the last one
        scan_tf_tolerance_s=2 * constants.AIRY_SWEEP_S,
        # a lost fix keeps refining by ICP and never falls back to a whole-premap search: that search pegged 4 GOS cores
        global_after_refusals=0,
        attempt_after_frames=attempt_after_frames or [],
        attempt_every_sweeps=attempt_every_sweeps,
    ).remappings(remappings)


# lidar-inertial only: no cameras or other odometry feed these, so they go to "_" topics, deliberately unwired
_DIM_SLAM_UNUSED_INPUTS = (
    "image",
    "camera_info",
    "depth_image",
    "depth_camera_info",
    "odom_sources",
)


def m20_dim_slam(
    lidar_frames: tuple[str, ...] = ("front_lidar", "rear_lidar"),
    imu_frames: tuple[str, ...] = ("rear_lidar",),
    # the RK3588's A76 cores (4-7): on its A55s (0-3) the filter takes ~100% of a core and falls seconds behind
    cpus: tuple[int, ...] = (4, 5, 6, 7),
    **overrides: Any,
) -> Blueprint:
    """``imu_frames``: the first drives and levels the filter. The rear Airy's IMU, its gyro bias
    ~0.006 rad/s against the front's ~0.043; both together ran under real time on the GOS RK3588."""
    return DimSlam.blueprint(
        # no cameras: lidar-inertial only
        camera_mode=None,
        odom_frame_id=MAP_FRAME,
        output_frame_id=constants.BASE_FRAME,
        # m^2: Point-LIO's 0.01 jittered 4 mm per scan at rest on the Airys; 0.05 steadied it to 1.1 mm
        lidars=[LidarConfig(frame_id=frame, point_variance=0.05) for frame in lidar_frames],
        # an Airy IMU at rest (90 s, 200 Hz): gyro variance ~5e-7 rad^2/s^2, accel ~1e-4 m^2/s^4 per axis
        imus=[
            # Point-LIO's leveling: 100 samples, no gyro gate
            ImuConfig(
                frame_id=frame,
                gyro_variance=1e-6,
                accel_variance=1e-4,
                init_samples=100,
                init_gyro_limit=0.0,
            )
            for frame in imu_frames
        ],
        # a walking dog's body changes motion far slower than Point-LIO's handheld defaults allow
        process_noise=ProcessNoise(velocity=2.0, angular_velocity=100.0, specific_force=50.0),
        # Point-LIO's starting covariance, gravity and 99% chi-squared source gate, no runaway gate: what this filter was tuned with
        initial_stds=InitialStds(
            position=math.sqrt(0.01),
            velocity=math.sqrt(0.01),
            rotation=math.sqrt(0.01),
            bias=math.sqrt(0.001),
        ),
        initial_gravity_estimate=9.81,
        outlier_rejection_allowed_variance=-1.0,
        max_position_m=0.0,
        # each sweep deskewed into its lidar's frame, body cut, one point per map voxel (full 1 MB sweeps flooded the ray tracer)
        deskew=DeskewConfig(enabled=True, frame="lidar", voxel=VOXEL_SIZE_M),
        body_mask=BodyMaskConfig(enabled=True),
        # odometry and tf at 60 Hz (Jeff), each the estimate at the wall clock's now
        publish_freq_sec=1 / 60,
        cpus=list(cpus),
        **overrides,
    ).remappings(
        [
            (DimSlam, "odometry", "slam_odom"),
            (DimSlam, "joint_state", "coordinator_joint_state"),
            *((DimSlam, unwired, f"_{unwired}") for unwired in _DIM_SLAM_UNUSED_INPUTS),
        ]
    )
