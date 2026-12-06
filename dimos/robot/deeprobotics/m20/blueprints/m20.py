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


"""The M20: one blueprint for the real robot and its simulation, picked with ``--choice M20Mode=...``.

``real`` (default) runs on the robot on its own Rust drivers with dimSLAM, the voxel map, MLS planning, local planner,
follower and continuous relocalization, with its own choices (M20Joints, M20Walker, M20BodyImu, M20Cameras). ``sim`` drives the simulated walking M20 with the same navigation stack to a clicked goal.
``sim-bench`` is ``sim`` with one nav-bench case driven against it (``dimos nav-bench`` runs it).

Real mode runs the M20 on its own Rust drivers, with no vendor DrDDS stack: dimSLAM in place of the vendor LIO.

AOS (a ``dimos host`` tagged ``board=aos``) runs the body IMU, the cameras and, with ``--choice M20Joints=controller``, the
motor-bus joint state and batteries (the M20 controller; needs rl_deploy with the ecan shim). NOS (``board=nos``) takes the Airys' multicast
on its own lidar NIC and runs one driver per Airy, dimSLAM and the dock detector beside them. Everything else runs on the machine that starts the run (GOS): the ray tracer, planners
and relocalization.

Both Airys publish their raw sweeps onto one ``lidar`` stream (their IMUs onto ``lidar_imu``), each in its own frame
(front_lidar, rear_lidar). dimSLAM tells the lidars apart by frame_id, deskews each sweep, cuts the robot's body out
of it and publishes it on ``deskewed_cloud`` in that lidar's frame: the ray tracer traces each from its own lidar's
origin and relocalization places each by tf at its stamp. dimSLAM runs on the rear lidar's IMU alone (two IMUs ran
under real time on the RK3588). ``--choice M20Cameras=off`` runs no cameras; the body IMU (``imu``) is sniffed off the vendor
yesense_node by default; ``--choice M20BodyImu=serial`` reads the UART instead, with yesense_node stopped. Nothing commands the legs
unless ``--choice M20Walker=rl_deploy|controller`` gives cmd_vel a walker.
"""

from __future__ import annotations

import math
from typing import Any

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264Cameras
from dimos.hardware.sensors.imu.yesense.module import YesenseImu
from dimos.hardware.sensors.lidar.robosense.module import Airy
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
from dimos.navigation.bench.driver import EpisodeDriver
from dimos.navigation.embodiment.base import Embodiment
from dimos.navigation.embodiment.m20 import M20
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.gsc_pgo.module import GscPGO
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.scan_context.module import ScanContext
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.body_imu_sniff.module import M20BodyImuSniff
from dimos.robot.deeprobotics.m20.cmd_vel.module import M20CmdVel
from dimos.robot.deeprobotics.m20.constants import (
    MAP_FRAME,
    NOS_SLAM_CPUS,
    PLANNER_VIZ_HZ,
    PLANNER_VIZ_SWEEP_CELLS,
    VOXEL_SIZE_M,
    WALL_CLEARANCE_M,
    WORLD_FRAME,
)
from dimos.robot.deeprobotics.m20.controller.dock_detector import M20DockDetector
from dimos.robot.deeprobotics.m20.controller.module import M20Controller
from dimos.robot.deeprobotics.m20.controller.service import M20ControllerClient
from dimos.robot.deeprobotics.m20.model import (
    M20_MODEL,
    M20StandingJointState,
)
from dimos.robot.deeprobotics.m20.rerun import m20_sim_rerun_config
from dimos.robot.urdf_manager import UrdfManager
from dimos.simulation.m20_sim.world import SIM_M20, SimM20World
from dimos.visualization.vis_module import vis_module


def m20_nav_stack(
    embodiment: Embodiment = M20,
    lidar: str = "slam_body_points",
    pre_trace_subsample: int = 5,
    ray_subsample: int = 5,
    emit_every: int = 1,
) -> MetaBlueprint:
    """Voxel map, planners and follower for an M20 whose step and body limits are `embodiment`'s; the ray tracer traces the scans on `lidar`."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=VOXEL_SIZE_M,
            max_range=25.0,
            # 1 keeps every point: a lidar that voxelizes its own scans needs no more thinning here
            pre_trace_subsample=pre_trace_subsample,
            ray_subsample=ray_subsample,
            emit_every=emit_every,
            global_emit_every=50,
            # the local map spans the median ray, not the 95th: with the premap loaded, 95% made it most of the building (16 MB a message)
            region_percentile=50.0,
            # world->map and the lidar mounts come at most a sweep or two apart: two sweeps of slack, or mid-gap clouds were skipped
            tf_match_tolerance_s=2 * constants.AIRY_SWEEP_S,
            world_frame=WORLD_FRAME,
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
    attempt_after_frames: list[str] | None = None,
    attempt_every_sweeps: int = 1,
) -> Blueprint:
    """Continuous relocalization against the premap, matching a live map built from the scans on `lidar` (each placed by tf at its stamp)."""
    return PremapModule.blueprint(
        world_frame=WORLD_FRAME,
        map_frame=constants.PREMAP_FRAME,
        # 0.65: at 0.2 m voxels a right match scores ~0.5-0.7, a wrong one ~0.25-0.35; one core, as all cores starved GOS's planners
        relocalize=MID360_NAV.model_copy(update={"fitness_threshold": 0.65, "threads": 1}),
        # body scans placed in map (odometry), so a world -> map jump leaves the kept live map as it was
        live_cloud="lidar",
        # match the kept live map of the scans, not the preset's window of them
        lidar_live_map=True,
        relocalize_once=False,
        new_map=True,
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
    ).remappings([(PremapModule, "lidar", lidar)])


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


# The `dimos host` tags of the boards: AOS has the IMU, cameras and motor bus wired to it, NOS the lidars' network.
AOS = {"board": "aos"}
NOS = {"board": "nos"}


def _airy(
    frame: str,
    group: str,
    lidar_ip: str,
    ports: tuple[int, int, int],
    mount_xyz: tuple[float, float, float],
    mount_rpy: tuple[float, float, float],
    **settings: Any,
) -> Blueprint:
    """One of the M20's Airys onto the shared `lidar` and `lidar_imu`, namespaced by its frame, its mount on the global tf."""
    msop_port, difop_port, imu_port = ports
    return (
        Airy.blueprint(
            frame_id=frame,
            # the IMU samples are rotated into the lidar's axes, so they share its frame
            imu_frame_id=frame,
            group=group,
            lidar_ip=lidar_ip,
            msop_port=msop_port,
            difop_port=difop_port,
            imu_port=imu_port,
            mount_parent_frame_id=constants.BASE_FRAME,
            mount_xyz=mount_xyz,
            mount_rpy=mount_rpy,
            # the vendor driver's config.yaml: 0.1 to 60 m, PTP-synced lidar clock (settings may narrow the range)
            **{
                "min_distance": 0.1,
                "max_distance": 60.0,
                "use_lidar_clock": True,
                "cpus": list(constants.NOS_LIDAR_CPUS),
                **settings,
            },
        )
        .remappings([(Airy, "imu", "lidar_imu")])
        .namespace(frame, shared={"lidar", "lidar_imu"})
    )


def _airys(**both: Any) -> MetaBlueprint:
    """Both Airys at their mounts, `both` settings to each."""
    c = constants
    return autoconnect(
        _airy(
            c.FRONT_LIDAR_FRAME,
            c.FRONT_LIDAR_GROUP,
            c.FRONT_LIDAR_IP,
            c.FRONT_LIDAR_PORTS,
            c.FRONT_LIDAR_XYZ_M,
            c.FRONT_LIDAR_RPY,
            **both,
        ),
        _airy(
            c.REAR_LIDAR_FRAME,
            c.REAR_LIDAR_GROUP,
            c.REAR_LIDAR_IP,
            c.REAR_LIDAR_PORTS,
            c.REAR_LIDAR_XYZ_M,
            c.REAR_LIDAR_RPY,
            **both,
        ),
    )


def _lidars(joints: str) -> MetaBlueprint:
    """Both Airys' raw sweeps on NOS (its own lidar NIC takes their multicast) and the body's joint source."""
    controller = M20ControllerClient if joints == "service" else M20Controller
    joint_source: Blueprint = (
        M20StandingJointState.blueprint()
        if joints == "standing"
        else controller.blueprint()
        .remappings([(controller, "joint_state", "coordinator_joint_state")])
        .hosted(tags=AOS)
    )
    return autoconnect(
        joint_source,
        _airys(
            # the vendor NOS driver's 0.2 m minimum: what reflective_column_node and charge_manager's obstacle check see
            min_distance=0.2,
            # rounded as the vendor driver's build rounds (fused multiply-adds): reflective_column_node's points to the bit
            fused_multiply_add=True,
        ).hosted(tags=NOS),
    )


_m20_real = autoconnect(
    # the body pose from the standing pose or the motor bus (the controller's tap mode needs rl_deploy with the ecan shim)
    ChoiceAtom(
        name="M20Joints",
        default="standing",
        choices={
            "standing": _lidars("standing"),
            "controller": _lidars("controller"),
            # the m20-controller service on AOS (rust/service), which keeps holding the robot between runs
            "service": _lidars("service"),
        },
    ),
    # who takes cmd_vel: nobody (off), rl_deploy over REAL_STEER (basic_server stopped), or the controller owning the bus (gains off until allowed)
    ChoiceAtom(
        name="M20Walker",
        default="off",
        choices={
            "off": autoconnect(),
            "rl_deploy": M20CmdVel.blueprint().hosted(tags=AOS),
            "controller": autoconnect(
                M20Controller.blueprint(
                    mode="owner",
                    policy=True,
                    # the vendor bridge's cmd_vel timeout (it resends at 10 Hz, so rl_deploy's 0.15 s never fires)
                    command_timeout_s=0.4,
                ).hosted(tags=AOS),
                # dock(): the reflector posts' pose, beside the Airy drivers on NOS so their sweeps never leave it
                M20DockDetector.blueprint().hosted(tags=NOS),
            ),
            # the controller as a board service (rust/service): a run that stops leaves the robot as it is, as rl_deploy
            "service": autoconnect(
                M20ControllerClient.blueprint().hosted(tags=AOS),
                M20DockDetector.blueprint().hosted(tags=NOS),
            ),
        },
    ),
    # sniff: yesense_node's samples copied off its DDS traffic (needs it running); serial: the UART (needs it stopped)
    ChoiceAtom(
        name="M20BodyImu",
        default="sniff",
        choices={
            "sniff": M20BodyImuSniff.blueprint().hosted(tags=AOS),
            # the Yesense on AOS's 16550 UART, at its mount on the M20
            "serial": YesenseImu.blueprint(
                device="/dev/ttyS9",
                # AOS's vendor kernel hands this UART's bytes only to syscall 0x1cb (what yesense_node calls), never read(2)
                read_syscall=0x1CB,
                # one frame per sync as yesense_node reads: a 256 B read waits to fill (5 frames, 25 ms bursts)
                frame_sync_bytes=constants.YESENSE_FRAME_BYTES,
                frame_id=constants.IMU_FRAME,
                imu_xyz=constants.IMU_XYZ_M,
                mount_rpy_rad=constants.IMU_MOUNT_RPY_RAD,
            ).hosted(tags=AOS),
            "off": autoconnect(),
        },
    ),
    ChoiceAtom(
        name="M20Cameras",
        default="relay",
        choices={
            # AOS's two cameras at full 1080p30, centers from the Deep Robotics docs; bitrate is the 720p 4 Mb/s times the pixel ratio
            "relay": RockchipH264Cameras.blueprint(
                width=1920,
                height=1080,
                bitrate_bps=9_000_000,
                front_camera_xyz=(0.37646, 0.0, 0.03738),
                rear_camera_xyz=(-0.37646, 0.0, 0.03738),
            ).hosted(tags=AOS),
            "off": autoconnect(),
        },
    ),
    # dimSLAM beside the lidar drivers on NOS (their NIC, its free A76 cores), reading the raw sweeps on lidar / lidar_imu
    m20_dim_slam(cpus=NOS_SLAM_CPUS).remappings([(DimSlam, "imu", "lidar_imu")]).hosted(tags=NOS),
    # the robot's links on tf and its model for viewers, from whichever joint state the run has, as m20
    UrdfManager.blueprint(model=M20_MODEL),
    # dimSLAM's deskewed, body-masked sweeps in each lidar's frame; a local map per cloud, so none waits for the next one
    m20_nav_stack(lidar="deskewed_cloud", emit_every=1),
    ChoiceAtom(
        name="M20Relocalization",
        default="cloud",
        choices={
            # ... and, as Jeff asked, an attempt about once a second: every 10th sweep of the Airys' 10 Hz (a count, not a timer)
            "cloud": m20_relocalization(
                lidar="deskewed_cloud",
                attempt_after_frames=[constants.FRONT_LIDAR_FRAME, constants.REAR_LIDAR_FRAME],
                attempt_every_sweeps=10,
            ),
            # GSC against the Map Editor's GSC premap (--gscpgo.premap-file): Scan Context + ICP loops into its keyframes
            "gsc": autoconnect(
                GscPGO.blueprint(
                    # live, each job lands when it is done (deterministic mode holds jobs to replay estimates)
                    mode="fast",
                    # GSC's loop-closure correction sits between world and the odometry frame dimSLAM poses base_link in
                    map_frame=constants.GSC_MAP_FRAME,
                    odom_frame=MAP_FRAME,
                    body_frame=constants.BASE_FRAME,
                    # as the cloud relocalizer: world -> premap fixed at the first placement, later corrections move world -> gsc_map
                    premap_tf_mode="relocalization_module",
                    premap_frame=constants.PREMAP_FRAME,
                    premap_world_frame=WORLD_FRAME,
                    # it wakes on the charger: one confident fit places it, but only near the Map Editor's "charging station"
                    relocalization_instant=True,
                    relocalization_start_location="charging station",
                    relocalization_start_radius_m=1.0,
                    # two of GOS's eight cores: a relocalizer on every core starved the planners
                    worker_threads=2,
                ).remappings([(GscPGO, "cloud", "deskewed_cloud")]),
                # GSC's loop and premap candidates (it runs no place recognition of its own)
                ScanContext.blueprint(),
            ),
        },
    ),
).global_config(
    n_workers=5,
    transport="zenoh",
    # zenoh shared memory off: with it, big messages (sweeps, maps, RPC replies) were dropped silently between boards
    zenoh_shm=False,
)


_m20_sim = autoconnect(
    vis_module(viewer_backend=global_config.viewer, rerun_config=m20_sim_rerun_config()),
    SimM20World.blueprint().remappings(
        [
            (SimM20World, "lidar", "slam_body_points"),
            (SimM20World, "odometry", "slam_odom"),
            # the sim's measured joint angles pose the same URDF the real robot shows
            (SimM20World, "joint_state", "coordinator_joint_state"),
        ]
    ),
    UrdfManager.blueprint(model=M20_MODEL),
    m20_nav_stack(SIM_M20),
    # gossip off: with it on, zenoh's pending-connection bug keeps native modules spawned together from linking
).global_config(zenoh_gossip=False, n_workers=9)

_m20_sim_bench = autoconnect(
    _m20_sim, SimM20World.blueprint(wait_for_scene=True), EpisodeDriver.blueprint()
).global_config(n_workers=10)

m20 = autoconnect(
    ChoiceAtom(
        name="M20Mode",
        default="real",
        choices={"real": _m20_real, "sim": _m20_sim, "sim-bench": _m20_sim_bench},
    )
)
