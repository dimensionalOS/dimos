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

``vendor`` (default) uses the vendor LIO and motion control through the bridge.
``rust`` (also accepted as ``real``) runs the M20 on our Rust stack alone, no vendor DrDDS, rl_deploy or yesense_node: dimSLAM, the
voxel map, MLS planning, local planner, follower, continuous relocalization and the patrol orchestrator
(``m20_patrol.toml``: it waits until "patrol" arrives on ``orchestrator_request``, then patrols the premap's named
locations and docks to charge; "stop" ends it; ``--choice M20Orchestrator=off`` leaves it out). ``sim`` puts the sim twin of
each hardware module in office 555 on sim2's MuJoCo, the M20 walked by its policy, with the same navigation stack to a
clicked goal; dimSLAM runs there on the Airy twins as on the robot, or SimSlam (``--choice M20Slam=simslam``) from the
body's true pose, saving dimSLAM's compute.

AOS (a ``dimos host`` tagged ``board=aos``) runs the M20 controller (the motor bus, batteries and the walking policy
that takes ``cmd_vel``; it refuses the bus while the vendor's rl_deploy runs), the Yesense body IMU on its UART, the
cameras and the body MCU. NOS (``board=nos``) takes the Airys' multicast on its own lidar NIC and runs one driver per
Airy, dimSLAM and the dock detector beside them. Everything else runs on the machine that starts the run (GOS): the
ray tracer, planners, relocalization and the orchestrator.

dimSLAM estimates the M20's body link (M20/base_link), which the controller's tree also holds under the USD's top prim
(M20), so the body link has two parents, map and M20; the nav stack and the controller's messages use it too.
Every sensor is a HardwareModule attached to one of the controller's mounts (``M20_MOUNTS``), its USD's frames under
that mount named as its sim twin there names them. Both Airys publish their raw sweeps onto one ``lidar`` stream (their IMUs onto
``lidar_imu``), each in its own frame (front_lidar/lidar_link, rear_lidar/lidar_link). dimSLAM tells the lidars apart by frame_id, deskews each sweep, cuts the robot's body out
of it and publishes it on ``deskewed_cloud`` in that lidar's frame: the ray tracer traces each from its own lidar's
origin and relocalization places each by tf at its stamp. dimSLAM runs on the rear lidar's IMU alone (two IMUs ran
under real time on the RK3588).
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import replace
import math
from pathlib import Path
from typing import Any, Literal

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.transport import ZenohTransport
from dimos.hardware.hardware_module import HardwareModule, Mount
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
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.navigation.embodiment.base import Embodiment
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.orchestration.orchestrator import Orchestrator
from dimos.packages.m20.modules.airy.module import M20Airy
from dimos.packages.m20.modules.airy.sim import M20AirySim
from dimos.packages.m20.modules.controller.dock_detector import M20DockDetector
from dimos.packages.m20.modules.controller.module import M20Controller
from dimos.packages.m20.modules.controller.sim import M20ControllerSim
from dimos.packages.m20.modules.ctrlmcu.module import M20CtrlMcu
from dimos.packages.m20.modules.ctrlmcu.sim import M20CtrlMcuSim
from dimos.packages.m20.modules.rockchip_h264.module import RockchipH264Camera
from dimos.packages.m20.modules.rockchip_h264.sim import RockchipH264CameraSim
from dimos.packages.m20.modules.vendor.camera import M20CameraRelay
from dimos.packages.m20.modules.vendor.connection import M20Connection
from dimos.packages.m20.modules.vendor.model import M20_MODEL, M20StandingJointState
from dimos.packages.m20.modules.yesense.module import M20YesenseImu
from dimos.packages.m20.modules.yesense.sim import M20YesenseImuSim
from dimos.packages.m20.utils.constants import constants
from dimos.packages.m20.utils.embodiment import M20
from dimos.packages.m20.utils.usd import (
    M20_BODY,
    M20_MOUNTS,
    airy_frame,
)
from dimos.packages.sim2.modules.camera.chase import ChaseCamera
from dimos.packages.sim2.modules.sim_slam.module import SimSlam
from dimos.packages.sim2.protocols.environments import OFFICE_555
from dimos.packages.sim2.protocols.scene import Environment
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic
from dimos.robot.urdf_manager import UrdfManager
from dimos.visualization.vis_module import vis_module


def m20_nav_stack(
    embodiment: Embodiment = M20,
    lidar: str = "slam_body_points",
    pre_trace_subsample: int = constants.pre_trace_subsample,
    ray_subsample: int = 5,
    emit_every: int = 1,
    global_emit_every: int = 50,
    odom_frame: str = "",
    base_frame: str = constants.base_frame,
    world_frame: str = constants.world_frame,
    planner_map: Literal["local", "global"] = "local",
) -> MetaBlueprint:
    """Voxel map, planners and follower for an M20 whose step and body limits are `embodiment`'s; the ray tracer traces the scans on `lidar`.

    ``odom_frame``: when set, only that frame's transform is matched to each scan's stamp. The real robot passes `constants.map_frame`
    (dimSLAM publishes map -> base_link); empty, as in the sim whose tf is only world -> base_link, matches the whole chain."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=constants.voxel_size_m,
            max_range=25.0,
            # 1 keeps every point: a lidar that voxelizes its own scans needs no more thinning here
            pre_trace_subsample=pre_trace_subsample,
            ray_subsample=ray_subsample,
            emit_every=emit_every,
            global_emit_every=global_emit_every,
            # the local map spans the median ray, not the 95th: with the premap loaded, 95% made it most of the building (16 MB a message)
            region_percentile=50.0,
            # world->map and the lidar mounts come at most a sweep or two apart: two sweeps of slack, or mid-gap clouds were skipped
            tf_match_tolerance_s=2 * constants.airy_sweep_s,
            world_frame=world_frame,
            # world -> map moves only with corrections, published now and then: match only map down to each scan's stamp
            odom_frame=odom_frame,
            worker_threads=3,
        ).remappings([(RayTracingVoxelMap, "lidar", lidar)]),
        MLSPlannerNative.blueprint(
            world_frame=world_frame,
            voxel_size=constants.voxel_size_m,
            robot_height=embodiment.height,
            start_z_offset_m=embodiment.base_height,
            wall_clearance_m=constants.wall_clearance_m,
            wall_buffer_m=0.85,
            step_threshold_m=embodiment.steppable,
            base_frame=base_frame,
            viz_publish_hz=constants.planner_viz_hz,
            viz_sweep_cells=constants.planner_viz_sweep_cells,
            worker_threads=2,
        ).remappings(
            [
                # the planner takes the local map's regions over a premap's, or with none the whole live map
                *(
                    [(MLSPlannerNative, "global_map", "_global_map_unused")]
                    if planner_map == "local"
                    else [
                        (MLSPlannerNative, "local_map", "_local_map_unused"),
                        (MLSPlannerNative, "region_bounds", "_region_bounds_unused"),
                    ]
                ),
                (MLSPlannerNative, "path", "planner_path"),
            ]
        ),
        LocalPlannerNative.blueprint(
            embodiment=embodiment, world_frame=world_frame, base_frame=base_frame
        ),
        TrajectoryFollowerNative.blueprint(embodiment=embodiment, base_frame=base_frame),
        MovementManager.blueprint(),
    )


def m20_relocalization(
    lidar: str = "slam_body_points",
    scan_window: int | None = None,
    attempt_after_frames: list[str] | None = None,
    attempt_every_sweeps: int = 1,
    map_file: str | None = None,
    world_frame: str = constants.world_frame,
    odom_frame: str | None = constants.map_frame,
) -> Blueprint:
    """Continuous relocalization against the premap from the scans on `lidar`, moving `odom_frame` under world (None: placing only the premap, as when a fixed edge holds odometry's frame)."""
    attempt_after_frames = attempt_after_frames or []
    split = odom_frame is not None
    if scan_window is not None:
        return PremapModule.blueprint(
            tf_frames_global={"world": world_frame, "premap": "premap"},
            tf_frames_local={"map": odom_frame},
            tf_edges=[("world", "map"), ("world", "premap")],
            live_cloud="lidar",
            relocalize_once=False,
            new_map=True,
            relocalize=MID360_NAV.model_copy(
                update={
                    "fitness_threshold": 0.65,
                    "min_frames": scan_window,
                    "max_frames": scan_window,
                }
            ),
        ).remappings([(PremapModule, "lidar", lidar)])
    return PremapModule.blueprint(
        map_file=map_file,
        # world -> map and world -> premap, the scans arriving in the frames attempts wait on
        # the place's frames are shared by every robot, its map and scan frames its own
        tf_frames_global={
            "world": world_frame,
            "premap": "premap",
            **({} if split else {"map": world_frame}),
        },
        tf_frames_local={
            **({"map": odom_frame} if split else {}),
            **{frame: frame for frame in attempt_after_frames},
        },
        tf_edges=[("world", "map"), ("world", "premap")] if split else [("world", "premap")],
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
        scan_tf_tolerance_s=2 * constants.airy_sweep_s,
        # a lost fix keeps refining by ICP and never falls back to a whole-premap search: that search pegged 4 GOS cores
        global_after_refusals=0,
        attempt_after_frames=attempt_after_frames,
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
    lidar_frames: Iterable[str] = (),
    imu_frames: Iterable[str] = (),
    # the RK3588's A76 cores (4-7): on its A55s (0-3) the filter takes ~100% of a core and falls seconds behind
    cpus: tuple[int, ...] = (4, 5, 6, 7),
    body_mask: bool = True,
    body_frame: str = M20_BODY,
    **overrides: Any,
) -> Blueprint:
    """``lidar_frames`` (empty: both Airys'); ``imu_frames``, the first driving and leveling the filter (empty: the rear Airy's, gyro bias ~0.006 rad/s against the front's ~0.043; both ran under real time on the GOS RK3588); it estimates ``body_frame``, the controller's body link; every frame under the module's namespace (a sim's spawn point, where the twins put the real frames)."""
    lidar_frames = list(lidar_frames) or [
        airy_frame(M20_MOUNTS.front_lidar),
        airy_frame(M20_MOUNTS.rear_lidar),
    ]
    imu_frames = list(imu_frames) or [airy_frame(M20_MOUNTS.rear_lidar)]

    return DimSlam.blueprint(
        # map -> the controller's body link; each sensor's role is its frame's name
        tf_frames_local={
            "odom": constants.map_frame,
            "body": body_frame,
            **{frame: frame for frame in (*lidar_frames, *imu_frames)},
        },
        tf_edges=[("odom", "body")],
        # no cameras: lidar-inertial only
        camera_mode=None,
        # m^2: Point-LIO's 0.01 jittered 4 mm per scan at rest on the Airys; 0.05 steadied it to 1.1 mm
        lidars=[LidarConfig(frame=frame, point_variance=0.05) for frame in lidar_frames],
        # an Airy IMU at rest (90 s, 200 Hz): gyro variance ~5e-7 rad^2/s^2, accel ~1e-4 m^2/s^4 per axis
        imus=[
            # Point-LIO's leveling: 100 samples, no gyro gate
            ImuConfig(
                frame=frame,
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
        deskew=DeskewConfig(enabled=True, frame="lidar", voxel=constants.voxel_size_m),
        # the body is its output frame, the M20 USD's root link
        body_mask=BodyMaskConfig(enabled=body_mask),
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


def _mounted(
    module: type[HardwareModule],
    mount: Mount,
    shared: Iterable[str],
    topics: Iterable[tuple[str, str]] = (),
    **config: Any,
) -> Blueprint:
    """``module`` on ``mount`` as HardwareModule.attach puts it, its streams renamed by ``topics`` (stream, topic) and its ``shared`` topics and tf_static (as the sim's on_mount shares it) left out of the mount's namespace."""
    blueprint = module.blueprint(**config, attached_to=mount.name)
    return blueprint.remappings([(module, stream, topic) for stream, topic in topics]).namespace(
        mount.name, shared={*shared, "tf_static"}
    )


def _airy(
    mount: Mount, group: str, lidar_ip: str, ports: tuple[int, int, int], **settings: Any
) -> Blueprint:
    """One of the M20's Airys on its mount, onto the shared `lidar` and `lidar_imu`."""
    msop_port, difop_port, imu_port = ports
    return _mounted(
        M20Airy,
        mount,
        {"lidar", "lidar_imu", "lidar_command"},
        [("imu", "lidar_imu")],
        group=group,
        lidar_ip=lidar_ip,
        msop_port=msop_port,
        difop_port=difop_port,
        imu_port=imu_port,
        # the vendor driver's config.yaml: 0.1 to 60 m, PTP-synced lidar clock (settings may narrow the range)
        **{
            "min_distance": 0.1,
            "max_distance": 60.0,
            "use_lidar_clock": True,
            "cpus": constants.nos_lidar_cpus,
            # reboot an Airy silent for 10 s (on 12-08 the rear one kept its IMU and DIFOP but stopped lasing)
            "no_scan_reboot_s": 10.0,
            "startup_grace_s": 60.0,
            "reboot_backoff_s": 60.0,
            "reboot_max_attempts": 3,
            # a lidar the reboots didn't bring back: its power rail off and on through the ctrlmcu (that lidar alone)
            "power_cycle_max_attempts": 2,
            "power_cycle_backoff_s": 60.0,
            **settings,
        },
    )


def _camera(mount: Mount, device: str) -> Blueprint:
    """The camera on ``device`` on its own mount at full 1080p30, onto the topics named after the mount (front_camera and front_camera_info); bitrate is the 720p 4 Mb/s times the pixel ratio."""
    topic = mount.name
    return _mounted(
        RockchipH264Camera,
        mount,
        {topic, f"{topic}_info"},
        [("video", topic), ("camera_info", f"{topic}_info")],
        device=device,
        width=1920,
        height=1080,
        bitrate_bps=9_000_000,
    )


# the Airys' sweeps' frames, which dimSLAM, the dock detector, relocalization and the ctrlmcu tell them apart by
_LIDAR_FRAMES = {
    side: airy_frame(getattr(M20_MOUNTS, f"{side}_lidar")) for side in ("front", "rear")
}


_m20_real = autoconnect(
    # the motor bus, batteries and walking policy on AOS (gains reach the motors only once an operator allows them); its USD's mounts hold every device below
    M20Controller.blueprint(
        # its messages in its USD's body link, as dimSLAM's estimate and the nav stack name the body
        header_frame_id=M20_BODY,
        policy=True,
        # the vendor bridge's cmd_vel timeout (it resends at 10 Hz, so rl_deploy's 0.15 s never fires)
        command_timeout_s=0.4,
    )
    .remappings([(M20Controller, "joint_state", "coordinator_joint_state")])
    .hosted(tags=AOS),
    # dock(): the reflector posts' pose, beside the Airy drivers on NOS so their sweeps never leave it
    M20DockDetector.blueprint(
        lidar_frame_id=_LIDAR_FRAMES["front"],
        rear_lidar_frame_id=_LIDAR_FRAMES["rear"],
        frame_id=M20_BODY,
    ).hosted(tags=NOS),
    # both Airys' raw sweeps on NOS (its own lidar NIC takes their multicast)
    autoconnect(
        *(
            _airy(
                mount,
                group,
                ip,
                ports,
                # the vendor NOS driver's 0.2 m minimum: what reflective_column_node and charge_manager's obstacle check see
                min_distance=0.2,
                # rounded as the vendor driver's build rounds (fused multiply-adds): reflective_column_node's points to the bit
                fused_multiply_add=True,
            )
            for mount, group, ip, ports in (
                (
                    M20_MOUNTS.front_lidar,
                    constants.front_lidar_group,
                    constants.front_lidar_ip,
                    constants.front_lidar_ports,
                ),
                (
                    M20_MOUNTS.rear_lidar,
                    constants.rear_lidar_group,
                    constants.rear_lidar_ip,
                    constants.rear_lidar_ports,
                ),
            )
        )
    ).hosted(tags=NOS),
    # the Yesense body IMU on AOS's 16550 UART, on the controller's imu mount
    _mounted(
        M20YesenseImu,
        M20_MOUNTS.imu,
        {"imu", "imu_rpy"},
        device="/dev/ttyS9",
        # AOS's vendor kernel hands this UART's bytes only to syscall 0x1cb (what yesense_node calls), never read(2)
        read_syscall=0x1CB,
        # one frame per sync as yesense_node reads: a 256 B read waits to fill (5 frames, 25 ms bursts)
        frame_sync_bytes=constants.yesense_frame_bytes,
        # samples rotated into the imu mount's axes (base_link's), as yesense_node does: the mount holds it unturned
        mount_rpy_rad=tuple(math.radians(degrees) for degrees in constants.imu_mount_rpy_deg),
    ).hosted(tags=AOS),
    # AOS's two cameras, each on its own controller mount
    _camera(M20_MOUNTS.front_camera, "/dev/video0").hosted(tags=AOS),
    _camera(M20_MOUNTS.rear_camera, "/dev/video2").hosted(tags=AOS),
    # the body MCU (power, fans, lights) on AOS's /dev/ttyS3 in ctrlmcu_node's place, and the Airys' power cycles
    M20CtrlMcu.blueprint(
        allow_power=True,
        # what basic_server sends on entering navigation (usage mode 1), the mode this stack always drives in
        startup_commands=[("lidar_power", 0x0001_0001)],
        lidar_frames={frame: side for side, frame in _LIDAR_FRAMES.items()},
    ).hosted(tags=AOS),
    # dimSLAM beside the lidar drivers on NOS (their NIC, its free A76 cores), reading the raw sweeps on lidar / lidar_imu
    m20_dim_slam(cpus=constants.nos_slam_cpus)
    .remappings([(DimSlam, "imu", "lidar_imu")])
    .hosted(tags=NOS),
    # dimSLAM's deskewed, body-masked sweeps in each lidar's frame; a local map per cloud, so none waits for the next one
    m20_nav_stack(
        lidar="deskewed_cloud", emit_every=1, odom_frame=constants.map_frame, base_frame=M20_BODY
    ),
    # ... and, as Jeff asked, an attempt about once a second: every 10th sweep of the Airys' 10 Hz (a count, not a timer)
    m20_relocalization(
        lidar="deskewed_cloud",
        attempt_after_frames=list(_LIDAR_FRAMES.values()),
        attempt_every_sweeps=10,
    ),
    # patrols the premap's named locations and docks to charge, idle until "patrol" arrives on orchestrator_request
    ChoiceAtom(
        name="M20Orchestrator",
        default="on",
        choices={
            "on": Orchestrator.blueprint(
                file=Path(__file__).parent / "m20_patrol.toml", aliases={"M20": M20Controller.name}
            ),
            "off": autoconnect(),
        },
    ),
).global_config(
    n_workers=5,
    transport="zenoh",
    # zenoh shared memory off: with it, big messages (sweeps, maps, RPC replies) were dropped silently between boards
    zenoh_shm=False,
)


# The sim twins of the real modules above, each on the same M20 mount, under the scene mount the M20 spawns on (office 555's main unless a blueprint names another).
_SPAWN = OFFICE_555.mounts.main


def _airy_sim(mount: Mount) -> Blueprint:
    """One Airy's twin onto the shared `lidar` and `lidar_imu`, as _airy puts the real one."""
    return on_mount(
        # casts only the points the ray tracer keeps; a cloud as late as it still matches, its IMU a sweep
        M20AirySim.blueprint(
            attached_to=mount.name,
            keep_every=constants.pre_trace_subsample,
            # the M20's own legs are left out here, as dimSLAM's body mask cuts them on the robot
            sees_own_robot=False,
            stamp_tolerance=2 * constants.airy_sweep_s,
            imu_stamp_tolerance=constants.airy_sweep_s,
        ).remappings([(M20AirySim, "imu", "lidar_imu")]),
        mount,
        shared={"lidar", "lidar_imu"},
    )


def _camera_sim(mount: Mount) -> Blueprint:
    """One camera's twin onto the topics _camera puts the real one on, at a sim's pace: two rendered 1080p30 streams would starve the physics of a laptop."""
    topic = mount.name
    return on_mount(
        RockchipH264CameraSim.blueprint(
            attached_to=mount.name, width=640, height=360, fps=10
        ).remappings(
            [
                (RockchipH264CameraSim, "video", topic),
                (RockchipH264CameraSim, "camera_info", f"{topic}_info"),
            ]
        ),
        mount,
        shared={topic, f"{topic}_info"},
    )


def _controller_sim(spawn: Mount) -> Blueprint:
    """The controller's twin on the spawn point (the M20's body and its walking policy on the Yesense twin's imu), its map frame on the mount and the SLAM module estimating map -> its body link, as dimSLAM does on the robot."""
    return M20ControllerSim.blueprint(
        attached_to=spawn.name, odom_frame=constants.map_frame, slam_frame=M20_BODY
    ).remappings([(M20ControllerSim, "joint_state", "coordinator_joint_state")])


# What estimates where the simulated M20 is (map -> its body link): dimSLAM as on the robot, or SimSlam, the body's true pose passed through with dimSLAM's frames and streams, which saves dimSLAM's compute.
_SIM_SLAM = ChoiceAtom(
    name="M20Slam",
    default="dimslam",
    choices={
        # the real dimSLAM on the Airy twins' sweeps and the rear one's IMU, in their frames under the spawn point
        "dimslam": m20_dim_slam(
            # no core to pin to on whatever runs a sim
            cpus=(),
            # the Airy twins cast no point on the M20 itself, so there is no body to cut
            body_mask=False,
            # the twin's body link, under the spawn point as everything here is
            body_frame=constants.base_frame,
        ).remappings([(DimSlam, "imu", "lidar_imu")]),
        "simslam": SimSlam.blueprint(
            tf_frames_local={"odom": constants.map_frame, "body": constants.base_frame},
            tf_edges=[("odom", "body")],
        ).remappings([(SimSlam, "odometry", "slam_odom")]),
    },
)


def m20_sim(
    env: Environment = OFFICE_555,
    spawn: Mount = _SPAWN,
    robot_cameras: bool = True,
    premap: str | None = None,
) -> Blueprint:
    """The M20's sim twins on ``spawn`` in ``env`` with the robot's navigation stack, relocalizing against ``premap`` (a recording in ``env``'s frame) when given; ``robot_cameras`` is the RobotCameras choice's default."""
    # the scene's root offered as a mount, under its own name, for the chase camera (no spawn point needed; renaming it would rename the world's tf root)
    root = spawn.frame.partition("/")[0]
    scene = env.cbor_encode()
    env = Environment(scene["path"], *scene["spawns"], **{**scene["named"], root: root})
    return autoconnect(
        vis_module(viewer_backend=global_config.viewer),
        MujocoSim.blueprint(env=env),
        on_mount(
            autoconnect(
                _controller_sim(spawn),
                _SIM_SLAM,
                _airy_sim(M20_MOUNTS.front_lidar),
                _airy_sim(M20_MOUNTS.rear_lidar),
                on_mount(
                    # on the world clock with the joint states the controller's policy balances on: a lagging world drops none
                    M20YesenseImuSim.blueprint(
                        attached_to=M20_MOUNTS.imu.name, stamp_tolerance=2 * constants.airy_sweep_s
                    ),
                    M20_MOUNTS.imu,
                    shared={"imu", "imu_rpy"},
                ),
                # --choice RobotCameras=off: no front and rear camera twins at all (nothing on the robot reads them; each renders the world)
                ChoiceAtom(
                    name="RobotCameras",
                    default="on" if robot_cameras else "off",
                    choices={
                        "on": autoconnect(
                            _camera_sim(M20_MOUNTS.front_camera),
                            _camera_sim(M20_MOUNTS.rear_camera),
                        ),
                        "off": autoconnect(),
                    },
                ),
                M20CtrlMcuSim.blueprint(),
            ),
            spawn,
            shared={"cmd_vel", "slam_odom", "deskewed_cloud", "coordinator_joint_state", "lidar"},
        ),
        m20_nav_stack(
            # Jeff: the sim walks at twice the robot's cruise (under the policy's 2.0 m/s command_max for its gait)
            embodiment=replace(
                M20, max_speed=2 * M20.max_speed, gait_band=(M20.gait_band[0], 2 * M20.gait_band[1])
            ),
            lidar="deskewed_cloud",
            # the Airy twins already cast only the points the ray tracer would keep, so it thins no further
            pre_trace_subsample=1,
            # Jeff 12-21: the planner plans on the local map, 10 Hz (every 2nd of the 20 Hz deskewed clouds); no global map, whose 0.4 Hz let people walk 3.5 m between the planner's looks
            planner_map="local",
            emit_every=2,
            global_emit_every=0,
            # the scene's root holds every spawn point, as world holds the robot's map
            world_frame=spawn.frame.partition("/")[0],
            odom_frame=f"{spawn.name}/{constants.map_frame}",
            # the controller twin's body link
            base_frame=f"{spawn.name}/{constants.base_frame}",
        ),
        # the first fix places the premap in the scene's root, which seeds the ray tracer and so the planner
        *(
            [
                m20_relocalization(
                    lidar="deskewed_cloud",
                    # the Airy twins' frames under the spawn point; an attempt about once a second, as on the robot
                    attempt_after_frames=[
                        f"{spawn.name}/{frame}" for frame in _LIDAR_FRAMES.values()
                    ],
                    attempt_every_sweeps=round(1.0 / constants.airy_sweep_s),
                    map_file=premap,
                    world_frame=spawn.frame.partition("/")[0],
                    # the spawn point holds the map frame by a fixed edge: the fix places the premap, not the map
                    odom_frame=None,
                )
            ]
            if premap
            else []
        ),
        # --choice ChaseCamera=on: a third-person camera following the robot, swinging round trees to keep it in sight (on the scene's root, which it never draws from)
        ChoiceAtom(
            name="ChaseCamera",
            default="off",
            choices={
                "on": ChaseCamera.attach(
                    getattr(env.mounts, root), target=f"{spawn.name}/{constants.base_frame}"
                ),
                "off": autoconnect(),
            },
        ),
    )


_m20_vendor = (
    autoconnect(
        M20CameraRelay.blueprint(instance_name="M20CameraRelay"),
        # velocity, posture and dock commands through basic_server and the bridge
        M20Connection.blueprint().remappings([(M20Connection, "odometry", "slam_odom")]),
        UrdfManager.blueprint(model=M20_MODEL),
        # the vendor stack reports no joint angles, so the model stands
        M20StandingJointState.blueprint(),
        # the connection gates the navigation's velocity before it reaches the robot
        m20_nav_stack().remappings([(MovementManager, "cmd_vel", "requested_cmd_vel")]),
        # 7 raw scans: a right office match scores ~0.8, the best wrong one ~0.6 (fewer find wrong places, more miss right ones)
        m20_relocalization(scan_window=7),
        ChoiceAtom(
            name="M20Orchestrator",
            default="on",
            choices={
                "on": Orchestrator.blueprint(
                    file=Path(__file__).parent / "m20_patrol.toml",
                    aliases={"M20": M20Connection.name},
                ),
                "off": autoconnect(),
            },
        ),
    )
    # 5 workers share the 11 Python modules on GOS's 8 cores; the bridge on NOS uses fixed dimos/ keys, so no namespace
    .global_config(n_workers=5, transport="zenoh", domain_id="")
    .transports(
        {
            ("front_camera", CompressedVideo): ZenohTransport.spec(
                ZenohTopic("dimos/front_camera", CompressedVideo, qos=QOS_LATEST_WINS)
            ),
            ("rear_camera", CompressedVideo): ZenohTransport.spec(
                ZenohTopic("dimos/rear_camera", CompressedVideo, qos=QOS_LATEST_WINS)
            ),
        }
    )
)

m20 = autoconnect(
    ChoiceAtom(
        name="M20Mode",
        default="vendor",
        choices={"vendor": _m20_vendor, "rust": _m20_real, "real": _m20_real, "sim": m20_sim()},
    )
)
