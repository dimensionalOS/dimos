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

"""The M20 blueprint's sim mode on sim2: each real M20 module swapped for its sim twin (same streams), on a scene's spawn point, with the robot's navigation stack; frames sit under the spawn point's name, the scene's root is the planners' world and the robot's map frame is fixed on the spawn point."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field

from dimos.core.coordination.blueprints import (
    Blueprint,
    ChoiceAtom,
    MetaBlueprint,
    autoconnect,
    config_defaults,
)
from dimos.core.global_config import global_config
from dimos.core.module import ModuleBase
from dimos.hardware.hardware_module import Mount, hardware_frame_ids
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264CamerasConfig
from dimos.mapping.dim_slam.dim_slam import BodyMaskConfig, DimSlam
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.mapping.relocalization.module import PremapModule
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.orchestration.orchestrator import Orchestrator
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.blueprints import m20 as real
from dimos.robot.deeprobotics.m20.sim2.battery import SimBatteryConfig
from dimos.robot.deeprobotics.m20.sim2.blueprints.aic_patrol import PATROL_TOML, AicBatteryConfig
from dimos.robot.deeprobotics.m20.sim2.constants import AIRY_IMU_HZ, YESENSE_HZ
from dimos.robot.deeprobotics.m20.sim2.modules.controller import (
    REAL as REAL_CONTROLLER,
    M20ControllerSim,
    M20ControllerSimConfig,
)
from dimos.robot.deeprobotics.m20.sim2.modules.robot import (
    CAMERA_OPTICAL,
    M20_MOUNTS,
    M20_TOP,
    M20Body,
    M20BodyConfig,
)
from dimos.robot.deeprobotics.m20.sim2.modules.slam import SimSlam
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_premap import AIC_PREMAP, aic_premap
from dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop import (
    AIC_LOOP_V3966,
    PIM_AIC,
    PIM_AIC_UPGRADED,
    AicLoop,
    AicLoopPimUpgraded,
    AicLoopV3966,
)
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy import M20AirySim, M20AirySimConfig
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.cameras import (
    CALIBRATION_DIR,
    M20CameraSim,
    camera_mount_frame,
    m20_camera,
)
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.yesense import M20YesenseImuSim
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.devices import SIM_STREAMS, on_mount
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.modules.traffic import TrafficSim
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.modules.native_camera import (
    NativeCamera,
    dynamic_native_camera_blueprint,
)
from dimos.sim2.sensors.imu.modules.imu import ImuConfig
from dimos.sim2.sensors.lidar.modules.native import Sim2LidarNative, lidar_fields
from dimos.utils.data import get_generated_data_dir
from dimos.visualization.vis_module import vis_module

# What the M20's walking twins (controller and Yesense) take and publish under the names the real M20's modules use, outside its spawn point's namespace.
WALK_STREAMS = frozenset({"cmd_vel", "imu", "imu_rpy", "coordinator_joint_state", "joint_command"})
# The same for all its twins: with its Airys, SLAM and battery too.
ROBOT_STREAMS = WALK_STREAMS | {
    "lidar",
    "lidar_imu",
    "slam_odom",
    "deskewed_cloud",
    "battery",
    "battery_left",
    "battery_right",
}
LIDAR_MOUNTS = (M20_MOUNTS.front_lidar, M20_MOUNTS.rear_lidar)
# The body's pose is held for each of the controller's policy steps (it moves by them): the Airys cast each sweep's rays in batches at this rate, and SimSlam deskews with the same poses.
AIRY_MOTION_HZ = M20ControllerSimConfig.model_fields["rate_hz"].default
# Each camera's topic (the real one's) and the camera frame (x forward, z up) it is mounted on.
CAMERA_MOUNTS = {"front_camera": M20_MOUNTS.front_camera, "rear_camera": M20_MOUNTS.rear_camera}

# sim2's physics on MuJoCo on wall time, observed at its fastest sensors' rate, stepping each 1 ms motor command (timing.control_hz, as the vendor's MuJoCo sim).
_SIM_WORLD_STEP_NS = round(NS_PER_SECOND / REAL_CONTROLLER["timing"]["control_hz"])
_SIM_WORLD = SimModule.blueprint(
    backend=MujocoBackend,
    observation_hz=max(AIRY_IMU_HZ, YESENSE_HZ),
    dt_ns=_SIM_WORLD_STEP_NS,
)


def _configured(
    blueprint: Blueprint | MetaBlueprint, settings: Mapping[type[ModuleBase], Mapping[str, Any]]
) -> Blueprint:
    """``blueprint`` with each module in ``settings`` given those config values: the real blueprint's helpers on a sim's frames."""
    solid = blueprint.solidify() if isinstance(blueprint, MetaBlueprint) else blueprint
    return replace(
        solid,
        blueprints=tuple(
            replace(atom, kwargs={**atom.kwargs, **settings.get(atom.module, {})})
            for atom in solid.blueprints
        ),
    )


def _m20_links(spawn: Mount) -> tuple[str, ...]:
    """The tf frame of every link of the M20 on ``spawn``: what an Airy twin leaves out of its rays, as dimSLAM cuts the body out of a real sweep."""
    usd = M20BodyConfig().usd
    frames = hardware_frame_ids(
        usd, M20BodyConfig.model_fields["tf_frames_local"].default, spawn.name, M20Body.mounts
    )
    links = [usd.root_link, *(joint.child_link for joint in usd.joints)]
    return tuple(frames[link] for link in links)


def _lidar_frames(spawn: Mount) -> tuple[str, ...]:
    """The Airy twins' lidar frames on ``spawn``'s M20, front then rear."""
    airy = M20AirySimConfig.model_validate({}).sensor.frame_id
    return tuple(f"{spawn.name}/{mount.name}/{airy}" for mount in LIDAR_MOUNTS)


class M20CamerasConfig(BaseModel):
    # The camera twins' size: the real M20's streams (its Rockchip H.264 driver's size), its calibration scaled to it; None: the calibration's own 1080p. Lower it (e.g. 640 x 360) on a laptop, where two rendered streams starve the physics.
    width: int | None = Field(default_factory=lambda: RockchipH264CamerasConfig().width, gt=0)
    height: int | None = Field(default_factory=lambda: RockchipH264CamerasConfig().height, gt=0)
    # 45 Hz, smoother than the real 30 and what the usdcam renderer (0.2.19) sustains for both fisheyes at 1080p (lower it to spare a slow GPU).
    hz: float = Field(default=45.0, gt=0)
    # The cameras' calibrations, one ``<topic>.yaml`` each; point it at a newer calibration of the real cameras.
    calibration_dir: Path = CALIBRATION_DIR
    # usdcam bakes the scene's still lighting once (cached), so a frame draws only what moves lit live: fast enough for both cameras.
    usdcam_bake: bool = True
    # usdcam's cache cap, GB (None: usdcam's); the AIC loop's bake is ~3.5 GB, and a cap under it bakes again on every start.
    usdcam_cache_max_gb: float | None = Field(default=None, gt=0)
    # The bake's lamps a texel keeps (None: usdcam's 4); 2 saves about 1 GB of RAM and of GPU memory, for a machine short of either. Changing it bakes again once.
    usdcam_bake_lamps_per_texel: int | None = Field(default=None, gt=0)
    # The bake's light texels a metre (None: usdcam's 10); 7 about halves its light pages, lamp shadows a little softer. Changing it bakes again once.
    usdcam_bake_texels_per_meter: float | None = Field(default=None, gt=0)


def real_encoder_bitrate_bps(width: int, height: int, hz: float) -> int:
    """The real M20 encoder's bitrate (its driver's default at its default size and rate), scaled by pixels a second to ``width`` x ``height`` at ``hz``."""
    driver = RockchipH264CamerasConfig()
    pixel_rate = driver.width * driver.height * driver.fps
    return round(driver.bitrate_bps * width * height * hz / pixel_rate)


def _m20_camera_twin(
    spawn: Mount, topic: str, mount: Mount, environment: str | None, config: M20CamerasConfig
) -> Blueprint:
    """``topic``'s camera (``front_camera`` or ``rear_camera``) on ``mount``, on the topics the real one uses: ``M20CameraSim`` mounts the camera's own USD (its Camera prim and tf), and a native ``NativeCamera`` draws it and publishes the real streams."""
    camera = m20_camera(
        config.calibration_dir / f"{topic}.yaml",
        config.width,
        config.height,
        config.hz,
        CAMERA_OPTICAL[topic],
    )
    # The USD Camera prim's tf frame once both on_mount() calls (its mount's, then the spawn point's) have named it.
    camera = replace(camera, usd_frame_id=f"{spawn.name}/{camera_mount_frame(mount, camera)}")
    return on_mount(
        autoconnect(
            M20CameraSim.blueprint(attached_to=mount.name, sensor=camera, tf_hz=config.hz),
            dynamic_native_camera_blueprint(
                camera,
                environment=environment,
                bake=config.usdcam_bake,
                cache_max_gb=config.usdcam_cache_max_gb,
                bake_lamps_per_texel=config.usdcam_bake_lamps_per_texel,
                bake_texels_per_meter=config.usdcam_bake_texels_per_meter,
                h264_bitrate_bps=real_encoder_bitrate_bps(camera.width, camera.height, camera.hz),
            ).remappings(
                [
                    (NativeCamera, "color_image", topic),
                    (NativeCamera, "camera_info", f"{topic}_info"),
                ]
            ),
        ).solidify(),
        mount,
        shared={topic, f"{topic}_info"},
    )


def m20_cameras(
    spawn: Mount, environment: str | None = None, config: M20CamerasConfig | None = None
) -> Blueprint:
    """Both camera twins on ``spawn``'s M20 onto the topics the real ones use (``<mount>``, ``<mount>_info``), each its own dimos-sim2-camera native module drawing straight off ``observations`` with usdcam (``environment``, the scene's textured original, in place of its own), no Python in its render path."""
    config = config or M20CamerasConfig()
    cameras = autoconnect(
        *(
            _m20_camera_twin(spawn, topic, mount, environment, config)
            for topic, mount in CAMERA_MOUNTS.items()
        )
    )
    # solid (it has no choices), so on_mount() namespaces it now rather than leaving a deferred call a blueprint can't be saved with
    return on_mount(
        cameras.solidify(),
        spawn,
        shared={*CAMERA_MOUNTS, *(f"{topic}_info" for topic in CAMERA_MOUNTS)},
    )


def _slam(spawn: Mount) -> ChoiceAtom:
    """What estimates map -> base_link: dimSLAM on the Airy twins (dimslam, the default) or DimSlam's outputs from the body's true pose (simslam)."""
    lidar_frames = _lidar_frames(spawn)
    return ChoiceAtom(
        name="M20Slam",
        default="dimslam",
        choices={
            # deskewed with the poses the Airys cast their sweeps from (their motion_hz)
            "simslam": SimSlam.blueprint(
                map_prim=f"{spawn.frame}/{M20_TOP}", motion_hz=AIRY_MOTION_HZ
            ).remappings([(SimSlam, "odometry", "slam_odom")]),
            # the real blueprint's dimSLAM and its tuning (the rear Airy's IMU, as on the robot), on the sim's body frame, unpinned, with no body to cut (the Airy twins cast none on it)
            "dimslam": _configured(
                real.m20_dim_slam(lidar_frames, lidar_frames[1:], cpus=()),
                {
                    DimSlam: {
                        "output_frame_id": f"{spawn.name}/{constants.BASE_FRAME}",
                        "body_mask": BodyMaskConfig(enabled=False),
                    }
                },
            ).remappings([(DimSlam, "imu", "lidar_imu")]),
        },
    )


def m20_twins(
    spawn: Mount,
    battery: SimBatteryConfig | None = None,
    walk_only: bool = False,
    textured: bool = False,
) -> Blueprint | MetaBlueprint:
    """The M20's twins on ``spawn``: the controller (with ``battery``, its body ``textured`` for cameras) and Yesense, enough to walk it on cmd_vel, and unless ``walk_only`` both Airys (with the one renderer that casts their sweeps) and SLAM (the cameras are m20_cameras)."""
    controller = M20ControllerSim.blueprint(
        attached_to=spawn.name,
        textured=textured,
        # with no SLAM to say where the body is (walk_only), the controller puts its true pose on tf
        body_pose_on_tf=walk_only,
        **({"battery": battery} if battery is not None else {}),
    ).remappings([(M20ControllerSim, "joint_state", "coordinator_joint_state")])
    yesense = on_mount(
        M20YesenseImuSim.blueprint(
            attached_to=M20_MOUNTS.imu.name,
            sensor=ImuConfig(constants.IMU_FRAME, hz=YESENSE_HZ, orientation="ideal"),
        ),
        M20_MOUNTS.imu,
        shared={"imu", "imu_rpy"},
    )
    if walk_only:
        # solid (it has no choices), so on_mount() namespaces it now rather than leaving a deferred call a blueprint can't be saved with
        return on_mount(autoconnect(controller, yesense).solidify(), spawn, shared=WALK_STREAMS)
    return autoconnect(
        # namespaced as on_mount() would, its shared streams named, as the SLAM choice leaves on_mount() a deferred call a blueprint can't be saved with
        autoconnect(controller, yesense, _slam(spawn)).namespace(
            # No M20 module reads the sim's epoch; SLAM hears lidar as the Airy twins publish it (shared by _airys()'s namespace() below).
            spawn.name,
            shared=ROBOT_STREAMS - {"lidar_imu"} | SIM_STREAMS - {"epoch"},
        ),
        _airys(spawn),
    )


def _airys(spawn: Mount) -> Blueprint:
    """Both Airy twins on ``spawn``, each casting its own sweep with a sim2_lidar native module: no PyO3, Embree casts, the real Airy's reflectivity falloff model (its default_reflectivity is M20AirySimConfig.surface_reflectivity's default, as its sensor's response sets it)."""
    links = _m20_links(spawn)
    sensor = M20AirySimConfig.model_validate(
        {"excluded_links": links, "motion_hz": AIRY_MOTION_HZ}
    ).sensor

    def twin(mount: Mount) -> Blueprint:
        airy = M20AirySim.blueprint(
            attached_to=mount.name, excluded_links=links, motion_hz=AIRY_MOTION_HZ
        )
        # The twin keeps its body and IMU; its lidar stream is the native module's.
        caster = Sim2LidarNative.blueprint(
            lidar_frame=f"{spawn.name}/{mount.name}/{sensor.frame_id}",
            sim_step_ns=_SIM_WORLD_STEP_NS,
            # AicLoop's scene builds only colliders (its ground is a heightfield), as the real Airy's cast group matches.
            collider_cast=True,
            **lidar_fields(sensor),
        ).remappings(
            [
                (Sim2LidarNative, "world", "observations"),
                # A cloud of world truth, which the real Airy has no stream for: left unwired.
                (Sim2LidarNative, "pointcloud", f"_{mount.name}_native_truth"),
            ]
        )
        return on_mount(
            autoconnect(airy.remappings([(M20AirySim, "imu", "lidar_imu")]), caster).solidify(),
            mount,
            shared={"lidar", "lidar_imu"},
        )

    # The twins' streams the robot and the simulator share (namespace() refuses a name no twin has).
    shared = {"lidar", "lidar_imu", "observations", "tf_static"}
    return (
        autoconnect(*(twin(mount) for mount in LIDAR_MOUNTS))
        .solidify()
        .namespace(spawn.name, shared=shared)
    )


def m20_sim2_in(
    scene: Blueprint | MetaBlueprint,
    spawn: Mount,
    premap: str | None = None,
    battery: SimBatteryConfig | None = None,
    cameras: bool = False,
    camera_config: M20CamerasConfig | None = None,
    camera_environment: str | None = None,
    # a relocalization match every Nth Airy sweep, ~1 s at 10 Hz as on the robot: lower corrects drift sooner, higher spares CPU
    relocalization_every_sweeps: int = 10,
    # the fitness a relocalization match must clear; None: the robot's. Lower it where the scene's scans hold much the premap lacks (moving people and cars)
    relocalization_fitness_threshold: float | None = None,
    # the voxel map's whole-map cloud (global_map, the real blueprint's every 50th sweep): nothing here reads it (the planner plans on local_map), so it is off; turn it on to view or record it
    global_map: bool = False,
    # how far out the voxel map traces and keeps returns (so how far its local_map reaches), as a share of the Airys' scan range: lower spares CPU, higher maps farther
    local_map_range_fraction: float = 0.85,
) -> MetaBlueprint:
    """The M20's twins on ``spawn`` in ``scene`` with the robot's navigation stack, relocalization against ``premap`` and the patrol orchestrator, on the robot's frames: world (the planners' and the premap's), map (odometry, its start at the spawn point), the body under the spawn point's name. With ``cameras``, the camera twins are ``camera_config``'s (their size, rate and calibration), and the usdcam camera renderer draws ``camera_environment`` (the scene's textured original) in place of the scene's own."""
    base_frame = f"{spawn.name}/{constants.BASE_FRAME}"
    composed = autoconnect(
        # Physics and the cameras first, so they deploy and start before the rest of the blueprint.
        _SIM_WORLD,
        # The cameras draw the M20's textured look; without them its body needs none.
        ChoiceAtom(
            name="RobotCameras",
            default="on" if cameras else "off",
            choices={
                "on": autoconnect(
                    m20_twins(spawn, battery, textured=True),
                    m20_cameras(spawn, camera_environment, camera_config),
                ),
                "off": m20_twins(spawn, battery),
            },
        ),
        vis_module(viewer_backend=global_config.viewer),
        scene,
        # the real blueprint's voxel map, planners and follower and their values, on the sim's body frame; the Airy twins cast only what the ray tracer keeps, so it thins no further
        _configured(
            real.m20_nav_stack(
                lidar="deskewed_cloud", pre_trace_subsample=1, odom_frame=constants.MAP_FRAME
            ),
            {
                **{
                    module: {"base_frame": base_frame}
                    for module in (MLSPlannerNative, LocalPlannerNative, TrajectoryFollowerNative)
                },
                RayTracingVoxelMap: {
                    "max_range": local_map_range_fraction
                    * M20AirySimConfig.model_validate({}).sensor.max_range,
                    **({} if global_map else {"global_emit_every": 0}),
                },
            },
        ),
        # the real blueprint's continuous relocalization and its values against the premap, mapped in the scene's own frame (its root), so the fix world -> premap is world -> scene root: one tf tree
        _configured(
            real.m20_relocalization(
                "deskewed_cloud",
                attempt_after_frames=list(_lidar_frames(spawn)),
                attempt_every_sweeps=relocalization_every_sweeps,
                **(
                    {}
                    if relocalization_fitness_threshold is None
                    else {"fitness_threshold": relocalization_fitness_threshold}
                ),
            ),
            {
                PremapModule: {
                    "map_file": premap,
                    "map_frame": spawn.frame.partition("/")[0],
                    # a lost fix falls back to a whole-premap search, which the robot turns off only to spare its board's cores
                    "global_after_refusals": config_defaults(PremapModule)["global_after_refusals"],
                }
            },
        ),
        # the real m20_patrol.toml's workflow with the twin as its M20 (m20_sim2_patrol.toml: the same but for its goals)
        ChoiceAtom(
            name="M20Orchestrator",
            default="on",
            choices={
                "on": Orchestrator.blueprint(
                    file=PATROL_TOML,
                    aliases={"M20": f"{spawn.name}/{M20ControllerSim.name}"},
                ),
                "off": autoconnect(),
            },
        ),
    )
    # One worker per module of its default choices; no Rerun, as its bridge held 11.5 GB of logged clouds (--viewer rerun brings it back).
    return composed.global_config(
        n_workers=len(composed.solidify().blueprints), transport="zenoh", viewer="none"
    )


# The M20 in Pim's AIC block on robot_open, relocalizing against its premap (``python -m dimos.robot.deeprobotics.m20.sim2.scenes.aic_premap`` builds it) and patrolling its named locations.
m20_sim2 = autoconnect(
    m20_sim2_in(
        AicLoop.blueprint(instance_name="scene"),
        AicLoop.mounts.robot_open,
        premap=str(get_generated_data_dir(AIC_PREMAP)),
        battery=AicBatteryConfig(),
        camera_environment=PIM_AIC.looks,
    )
)

# The same in our v3966 rebuild of the block (``--scene v3966`` builds its scene and premap).
_v3966_charger = AIC_LOOP_V3966.locations.locations["charger"]
m20_sim2_v3966 = autoconnect(
    m20_sim2_in(
        AicLoopV3966.blueprint(instance_name="scene"),
        AicLoopV3966.mounts.robot_open,
        premap=str(get_generated_data_dir(aic_premap(AIC_LOOP_V3966))),
        battery=AicBatteryConfig(charger_xy=(_v3966_charger.x, _v3966_charger.y)),
        camera_environment=AIC_LOOP_V3966.looks,
    )
)

# The same in Pim's upgraded block with its traffic (``--scene pim_upgraded`` builds its scene and premap): the traffic map's people on its sidewalks and 12 cars on its lanes, moved by the traffic runtime on the scene's traffic spawn point.
_upgraded_charger = PIM_AIC_UPGRADED.locations.locations["charger"]
m20_sim2_traffic = autoconnect(
    m20_sim2_in(
        autoconnect(
            AicLoopPimUpgraded.blueprint(instance_name="scene"),
            TrafficSim.attach(
                AicLoopPimUpgraded.mounts.traffic,
                scene=str(PIM_AIC_UPGRADED.source),
                # people spread evenly over the sidewalks at the traffic map's density, and 12 cars
                even=True,
                cars=12,
                # no car vanishes or appears within the M20's lidars' range
                unseen_beyond=M20AirySimConfig.model_validate({}).sensor.max_range,
            ),
        ),
        AicLoopPimUpgraded.mounts.robot_open,
        premap=str(get_generated_data_dir(aic_premap(PIM_AIC_UPGRADED))),
        battery=AicBatteryConfig(charger_xy=(_upgraded_charger.x, _upgraded_charger.y)),
        camera_environment=PIM_AIC_UPGRADED.looks,
        # its people and cars (none in the premap) hold a right match near 0.6 on the spawn's sidewalk, where a clear view scores ~0.9
        relocalization_fitness_threshold=0.55,
    )
)

_walk = autoconnect(
    AicLoop.blueprint(instance_name="scene"),
    m20_twins(AicLoop.mounts.robot_open, walk_only=True),
    _SIM_WORLD,
)
# The M20 alone in the AIC loop, walked on cmd_vel, one worker per module.
m20_sim2_walk = _walk.global_config(
    viewer="none", transport="zenoh", n_workers=len(_walk.solidify().blueprints)
)
