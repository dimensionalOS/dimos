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

"""The M20 blueprint's sim mode on sim2: each real M20 module swapped for its sim twin (same streams), on a scene's spawn point, with the robot's navigation stack; frames sit under the spawn point's name, the scene's root is the planners' world and the robot's map frame is fixed on the spawn point."""

from __future__ import annotations

from collections.abc import Iterable
from functools import partial
import math
from pathlib import Path

from pydantic import BaseModel, Field

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.hardware_module import Mount, hardware_frame_ids
from dimos.m20_sim2.battery import SimBatteryConfig
from dimos.m20_sim2.controller import M20ControllerSim, M20ControllerSimConfig
from dimos.m20_sim2.robot import M20_MOUNTS, M20_TOP, M20Body, M20BodyConfig, m20_sim_usd
from dimos.m20_sim2.scenes.aic_loop import AIC_LOOP_LOOKS, AicLoop
from dimos.m20_sim2.scenes.aic_premap import AIC_LOCATIONS, aic_premap_path
from dimos.m20_sim2.sensors.airy import M20AirySim
from dimos.m20_sim2.sensors.cameras import M20CameraSim, M20H264EncoderSim, m20_camera
from dimos.m20_sim2.sensors.yesense import M20YesenseImuSim, yesense_imu
from dimos.m20_sim2.slam import SimSlam
from dimos.mapping.dim_slam.dim_slam import (
    BodyMaskConfig,
    DeskewConfig,
    DimSlam,
    ImuConfig as SlamImu,
    InitialStds,
    LidarConfig as SlamLidar,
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
from dimos.orchestration.orchestrator import Orchestrator
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.blueprints import m20 as real
from dimos.sim2.devices import on_mount
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer
from dimos.visualization.vis_module import vis_module

# What the M20's twins take and publish under the names the real M20's modules use, outside its spawn point's namespace.
ROBOT_STREAMS = frozenset(
    {
        "cmd_vel",
        "imu",
        "imu_rpy",
        "coordinator_joint_state",
        "joint_command",
        "lidar",
        "lidar_imu",
        "slam_odom",
        "deskewed_cloud",
        "battery",
        "battery_left",
        "battery_right",
    }
)
LIDAR_MOUNTS = (M20_MOUNTS.front_lidar, M20_MOUNTS.rear_lidar)
# Each camera's topic (the real one's) and the optical frame it is mounted on.
CAMERA_MOUNTS = {
    "front_camera": M20_MOUNTS.front_camera_optical,
    "rear_camera": M20_MOUNTS.rear_camera_optical,
}


def _m20_links(spawn: Mount) -> tuple[str, ...]:
    """The tf frame of every link of the M20 on ``spawn``: what an Airy twin leaves out of its rays, as dimSLAM cuts the body out of a real sweep."""
    usd = m20_sim_usd()
    frames = hardware_frame_ids(
        usd, M20BodyConfig.model_fields["tf_frames_local"].default, spawn.name, M20Body.mounts
    )
    links = [usd.root_link, *(joint.child_link for joint in usd.joints)]
    return tuple(frames[link] for link in links)


def _airy(mount: Mount, spawn: Mount) -> Blueprint:
    return on_mount(
        M20AirySim.blueprint(
            attached_to=mount.name,
            excluded_links=_m20_links(spawn),
            # the body's pose held for each of the controller's 50 Hz steps (it moves by policy steps): 5 ray batches a sweep, not 20
            motion_hz=M20ControllerSimConfig.model_fields["rate_hz"].default,
        ).remappings(
            [
                (M20AirySim, "imu", "lidar_imu"),
                # A cloud of world truth, which the real Airy has no stream for: left unwired.
                (M20AirySim, "pointcloud", f"_{mount.name}_truth"),
            ]
        ),
        mount,
        shared={"lidar", "lidar_imu"},
    )


class M20CamerasConfig(BaseModel):
    # The camera twins: smaller and slower than the real 1080p30, as two rendered 1080p30 streams starve a laptop's physics.
    width: int = Field(default=640, gt=0)
    height: int = Field(default=360, gt=0)
    hz: float = Field(default=10.0, gt=0)
    # The image-based light a USD dome of intensity 1 lights the scene with: Filament's default indirect light (Filament ignores a dome's ambient light).
    dome_lux: float = Field(default=30_000.0, ge=0)


def m20_cameras(
    spawn: Mount, environment: str | None = None, config: M20CamerasConfig | None = None
) -> MetaBlueprint:
    """Both camera twins on ``spawn``'s M20 onto the topics the real ones use (``<mount>``, ``<mount>_info``), their renderer and encoders. The ``CameraRenderer`` choice draws them with usdcam (``environment``, the scene's textured original, in place of its own) or MuJoCo Filament (the scene as physics has it)."""
    config = config or M20CamerasConfig()
    raws = {topic: f"_{topic}_raw" for topic in CAMERA_MOUNTS}
    names = tuple(
        f"{spawn.name}/{mount.name}/{M20CameraSim.name}" for mount in CAMERA_MOUNTS.values()
    )
    cameras = autoconnect(
        *(
            on_mount(
                M20CameraSim.blueprint(
                    attached_to=mount.name,
                    sensor=m20_camera(config.width, config.height, config.hz),
                    # Its edges are rigid on the robot: published once per image, not at the 50 Hz default.
                    tf_hz=config.hz,
                ).remappings(
                    [
                        (M20CameraSim, "color_image", raws[topic]),
                        (M20CameraSim, "camera_info", f"{topic}_info"),
                    ]
                ),
                mount,
                shared={raws[topic], f"{topic}_info"},
            )
            for topic, mount in CAMERA_MOUNTS.items()
        )
    )
    return autoconnect(
        on_mount(
            cameras,
            spawn,
            shared={*raws.values(), *(f"{name}_info" for name in raws)},
        ),
        ChoiceAtom(
            name="CameraRenderer",
            default="usdcam",
            choices={
                "usdcam": CameraRenderModule.blueprint(
                    renderer=partial(UsdcamRenderer, environment=environment), cameras=names
                ),
                "mujoco": CameraRenderModule.blueprint(
                    renderer=partial(MujocoRenderer, dome_lux=config.dome_lux), cameras=names
                ),
            },
        ),
        *(
            M20H264EncoderSim.blueprint(instance_name=f"{name}_encoder").remappings(
                [(M20H264EncoderSim, "image", raw), (M20H264EncoderSim, "video", name)]
            )
            for name, raw in raws.items()
        ),
    )


def m20_sim_dim_slam(
    lidar_frames: tuple[str, ...], imu_frames: tuple[str, ...], odom_frame: str, body_frame: str
) -> Blueprint:
    """The real blueprint's dimSLAM (``m20_dim_slam``, its tuning) on a sim's frames, unpinned, with no body to cut (the Airy twins cast none on it)."""
    return DimSlam.blueprint(
        camera_mode=None,
        odom_frame_id=odom_frame,
        output_frame_id=body_frame,
        lidars=[SlamLidar(frame_id=frame, point_variance=0.05) for frame in lidar_frames],
        imus=[
            SlamImu(
                frame_id=frame,
                gyro_variance=1e-6,
                accel_variance=1e-4,
                init_samples=100,
                init_gyro_limit=0.0,
            )
            for frame in imu_frames
        ],
        process_noise=ProcessNoise(velocity=2.0, angular_velocity=100.0, specific_force=50.0),
        initial_stds=InitialStds(
            position=math.sqrt(0.01),
            velocity=math.sqrt(0.01),
            rotation=math.sqrt(0.01),
            bias=math.sqrt(0.001),
        ),
        initial_gravity_estimate=9.81,
        outlier_rejection_allowed_variance=-1.0,
        max_position_m=0.0,
        deskew=DeskewConfig(enabled=True, frame="lidar", voxel=constants.VOXEL_SIZE_M),
        body_mask=BodyMaskConfig(enabled=False),
        publish_freq_sec=1 / 60,
        cpus=[],
    ).remappings(
        [
            (DimSlam, "odometry", "slam_odom"),
            (DimSlam, "joint_state", "coordinator_joint_state"),
            *((DimSlam, unwired, f"_{unwired}") for unwired in real._DIM_SLAM_UNUSED_INPUTS),
        ]
    )


def _slam(spawn: Mount) -> ChoiceAtom:
    """What estimates map -> base_link: the body's true pose (SimSlam) or dimSLAM on the Airy twins."""
    lidar_frames = tuple(f"{spawn.name}/{m.name}/lidar/lidar_link" for m in LIDAR_MOUNTS)
    # dimslam (default): dimSLAM on the Airy twins; simslam: DimSlam's outputs from the body's true pose
    return ChoiceAtom(
        name="M20Slam",
        default="dimslam",
        choices={
            "simslam": SimSlam.blueprint(map_prim=f"{spawn.frame}/{M20_TOP}").remappings(
                [(SimSlam, "odometry", "slam_odom"), (SimSlam, "lidar", "lidar")]
            ),
            "dimslam": m20_sim_dim_slam(
                lidar_frames,
                # the rear Airy's IMU, as on the robot
                lidar_frames[1:],
                odom_frame=constants.MAP_FRAME,
                body_frame=f"{spawn.name}/{constants.BASE_FRAME}",
            ).remappings([(DimSlam, "imu", "lidar_imu")]),
        },
    )


def m20_twins(spawn: Mount, battery: SimBatteryConfig | None = None) -> MetaBlueprint:
    """The M20's twins on ``spawn``: controller (with ``battery``), Yesense, both Airys and SLAM (the cameras are m20_cameras)."""
    return on_mount(
        autoconnect(
            M20ControllerSim.blueprint(
                attached_to=spawn.name, **({"battery": battery} if battery is not None else {})
            ).remappings([(M20ControllerSim, "joint_state", "coordinator_joint_state")]),
            on_mount(
                M20YesenseImuSim.blueprint(attached_to=M20_MOUNTS.imu.name, sensor=yesense_imu()),
                M20_MOUNTS.imu,
                shared={"imu", "imu_rpy"},
            ),
            *(_airy(mount, spawn) for mount in LIDAR_MOUNTS),
            _slam(spawn),
        ),
        spawn,
        shared=ROBOT_STREAMS,
    )


def m20_walk_twins(spawn: Mount) -> MetaBlueprint:
    """The controller and Yesense twins alone on ``spawn``: enough to walk the M20 on cmd_vel."""
    return on_mount(
        autoconnect(
            M20ControllerSim.blueprint(attached_to=spawn.name).remappings(
                [(M20ControllerSim, "joint_state", "coordinator_joint_state")]
            ),
            on_mount(
                M20YesenseImuSim.blueprint(attached_to=M20_MOUNTS.imu.name, sensor=yesense_imu()),
                M20_MOUNTS.imu,
                shared={"imu", "imu_rpy"},
            ),
        ),
        spawn,
        shared={"cmd_vel", "imu", "imu_rpy", "coordinator_joint_state", "joint_command"},
    )


def m20_sim_nav_stack(
    world_frame: str,
    base_frame: str,
    odom_frame: str,
    embodiment: Embodiment = M20,
    lidar: str = "deskewed_cloud",
) -> MetaBlueprint:
    """The real blueprint's voxel map, planners and follower (``m20_nav_stack``, its values), on a sim's frames: main's helper names ``world`` and ``base_link``, a sim names its scene's root and the spawn point's body."""
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=constants.VOXEL_SIZE_M,
            max_range=25.0,
            # the Airy twins cast only what the ray tracer keeps, so it thins no further
            pre_trace_subsample=1,
            ray_subsample=5,
            emit_every=1,
            global_emit_every=50,
            region_percentile=80.0,
            tf_match_tolerance_s=2 * constants.AIRY_SWEEP_S,
            world_frame=world_frame,
            odom_frame=odom_frame,
            worker_threads=3,
        ).remappings([(RayTracingVoxelMap, "lidar", lidar)]),
        MLSPlannerNative.blueprint(
            world_frame=world_frame,
            base_frame=base_frame,
            voxel_size=constants.VOXEL_SIZE_M,
            robot_height=embodiment.height,
            start_z_offset_m=embodiment.base_height,
            wall_clearance_m=constants.WALL_CLEARANCE_M,
            wall_buffer_m=0.85,
            step_threshold_m=embodiment.steppable,
            viz_publish_hz=constants.PLANNER_VIZ_HZ,
            viz_sweep_cells=constants.PLANNER_VIZ_SWEEP_CELLS,
            worker_threads=2,
        ).remappings(
            [
                (MLSPlannerNative, "global_map", "_global_map_unused"),
                (MLSPlannerNative, "path", "planner_path"),
            ]
        ),
        LocalPlannerNative.blueprint(
            embodiment=embodiment, world_frame=world_frame, base_frame=base_frame
        ),
        TrajectoryFollowerNative.blueprint(embodiment=embodiment, base_frame=base_frame),
        MovementManager.blueprint(),
    )


def m20_sim_relocalization(
    premap: str | None, lidar_frames: Iterable[str], premap_frame: str
) -> Blueprint:
    """The real blueprint's continuous relocalization (``m20_relocalization``, its values) against ``premap``, whose frame is ``premap_frame``: the first fix places the premap in world, later ones move world -> map (the odometry frame); without a premap the world is the map."""
    return PremapModule.blueprint(
        map_file=premap,
        world_frame=constants.WORLD_FRAME,
        map_frame=premap_frame,
        relocalize=MID360_NAV.model_copy(update={"fitness_threshold": 0.65, "threads": 1}),
        live_cloud="lidar",
        lidar_live_map=True,
        relocalize_once=False,
        new_map=True,
        match_interval_s=0.0,
        min_local_points=2_000,
        live_voxel_m=0.2,
        match_radius_m=15.0,
        scan_tf_tolerance_s=2 * constants.AIRY_SWEEP_S,
        attempt_after_frames=list(lidar_frames),
        attempt_every_sweeps=round(1.0 / constants.AIRY_SWEEP_S),
    ).remappings([(PremapModule, "lidar", "deskewed_cloud")])


def sim_world(observation_hz: float = 200.0) -> Blueprint:
    """sim2's physics on MuJoCo, stepping on wall time."""
    return SimModule.blueprint(backend=MujocoBackend, observation_hz=observation_hz)


def m20_sim2_in(
    scene: Blueprint,
    spawn: Mount,
    premap: str | None = None,
    battery: SimBatteryConfig | None = None,
    cameras: bool = False,
    extra: Iterable[Blueprint] = (),
    camera_environment: str | None = None,
) -> MetaBlueprint:
    """The M20's twins on ``spawn`` in ``scene`` with the robot's navigation stack, relocalization against ``premap`` and the patrol orchestrator, on the robot's frames: world (the planners' and the premap's), map (odometry, its start at the spawn point), the body under the spawn point's name. The usdcam camera renderer draws ``camera_environment`` (the scene's textured original) in place of the scene's own."""
    lidar_frames = [f"{spawn.name}/{mount.name}/lidar/lidar_link" for mount in LIDAR_MOUNTS]
    return autoconnect(
        vis_module(viewer_backend=global_config.viewer),
        scene,
        sim_world(),
        m20_twins(spawn, battery),
        ChoiceAtom(
            name="RobotCameras",
            default="on" if cameras else "off",
            choices={"on": m20_cameras(spawn, camera_environment), "off": autoconnect()},
        ),
        m20_sim_nav_stack(
            world_frame=constants.WORLD_FRAME,
            base_frame=f"{spawn.name}/{constants.BASE_FRAME}",
            odom_frame=constants.MAP_FRAME,
        ),
        # the premap was mapped in the scene's own frame (its root), so the fix world -> premap is world -> scene root: one tf tree
        m20_sim_relocalization(premap, lidar_frames, premap_frame=spawn.frame.partition("/")[0]),
        # the real m20_patrol.toml's workflow with the twin as its M20 (m20_sim2_patrol.toml: the same but for its goals)
        ChoiceAtom(
            name="M20Orchestrator",
            default="on",
            choices={
                "on": Orchestrator.blueprint(
                    file=Path(__file__).parent / "m20_sim2_patrol.toml",
                    aliases={"M20": f"{spawn.name}/{M20ControllerSim.name}"},
                ),
                "off": autoconnect(),
            },
        ),
        *extra,
    ).global_config(n_workers=10, transport="zenoh")


def aic_battery() -> SimBatteryConfig:
    """The battery of the AIC loop patrol: 80% at start, drained fast enough that two patrol loops (about 130 m) bring it under the patrol's 50% low mark, charged on the charger in about 20 s."""
    charger = AIC_LOCATIONS["charger"]
    return SimBatteryConfig(
        initial=0.8,
        drain_per_m=0.002,
        charge_per_s=0.02,
        charger_xy=(charger.x, charger.y),
        charger_radius_m=1.0,
    )


# The M20 in the AIC loop on robot_open, relocalizing against the AIC premap (``python -m dimos.m20_sim2.scenes.aic_premap`` builds it) and patrolling its named locations.
m20_sim2 = autoconnect(
    m20_sim2_in(
        AicLoop.blueprint(instance_name="scene"),
        AicLoop.mounts.robot_open,
        premap=str(aic_premap_path()),
        battery=aic_battery(),
        camera_environment=str(AIC_LOOP_LOOKS),
    )
)

m20_sim2_walk = autoconnect(
    AicLoop.blueprint(instance_name="scene"),
    m20_walk_twins(AicLoop.mounts.robot_open),
    sim_world(),
).global_config(viewer="none", transport="zenoh", n_workers=6)
