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

from collections.abc import Iterable, Mapping
from dataclasses import replace
from functools import partial
import math
from pathlib import Path
import sys
from typing import Any

from pydantic import BaseModel, Field, model_validator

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
from dimos.m20_sim2.battery import SimBatteryConfig
from dimos.m20_sim2.constants import AIRY_IMU_HZ, YESENSE_HZ
from dimos.m20_sim2.modules.controller import (
    REAL as REAL_CONTROLLER,
    M20ControllerSim,
    M20ControllerSimConfig,
)
from dimos.m20_sim2.modules.robot import CAMERA_OPTICAL, M20_MOUNTS, M20_TOP, M20Body, M20BodyConfig
from dimos.m20_sim2.modules.slam import SimSlam
from dimos.m20_sim2.scenes.aic_locations import AIC_LOCATIONS
from dimos.m20_sim2.scenes.aic_premap import AIC_PREMAP
from dimos.m20_sim2.scenes.modules.aic_loop import AIC_LOOP_LOOKS, AicLoop
from dimos.m20_sim2.sensors.modules.airy import M20AirySim, M20AirySimConfig
from dimos.m20_sim2.sensors.modules.cameras import (
    CALIBRATION_DIR,
    M20CameraSim,
    M20H264EncoderSim,
    m20_camera,
)
from dimos.m20_sim2.sensors.modules.lidar_render import M20LidarRenderModule
from dimos.m20_sim2.sensors.modules.yesense import M20YesenseImuSim
from dimos.mapping.dim_slam.dim_slam import BodyMaskConfig, DimSlam
from dimos.mapping.relocalization.module import PremapModule
from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.navigation.local_planner.native import LocalPlannerNative
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNative
from dimos.orchestration.orchestrator import Orchestrator
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.blueprints import m20 as real
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.devices import SIM_STREAMS, on_mount
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer, MujocoRenderSettings
from dimos.sim2.sensors.camera.renderers.usdcam import (
    UsdcamRenderer,
    worker_available as usdcam_worker_available,
)
from dimos.sim2.sensors.imu.modules.imu import ImuConfig
from dimos.utils.data import get_generated_data_dir
from dimos.visualization.vis_module import vis_module

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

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
# The patrol workflow the orchestrator runs (the real m20_patrol.toml but for its goals).
PATROL_TOML = Path(__file__).parent / "m20_sim2_patrol.toml"
LIDAR_MOUNTS = (M20_MOUNTS.front_lidar, M20_MOUNTS.rear_lidar)
# The body's pose is held for each of the controller's policy steps (it moves by them): the Airys cast each sweep's rays in batches at this rate, and SimSlam deskews with the same poses.
AIRY_MOTION_HZ = M20ControllerSimConfig.model_fields["rate_hz"].default
# Each camera's topic (the real one's) and the camera frame (x forward, z up) it is mounted on.
CAMERA_MOUNTS = {"front_camera": M20_MOUNTS.front_camera, "rear_camera": M20_MOUNTS.rear_camera}

# sim2's physics on MuJoCo on wall time, observed at its fastest sensors' rate, stepping each 1 ms motor command (timing.control_hz, as the vendor's MuJoCo sim).
_SIM_WORLD = SimModule.blueprint(
    backend=MujocoBackend,
    observation_hz=max(AIRY_IMU_HZ, YESENSE_HZ),
    dt_ns=round(NS_PER_SECOND / REAL_CONTROLLER["timing"]["control_hz"]),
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
    # The camera twins: smaller and slower than the real 1080p30, as two rendered 1080p30 streams starve a laptop's physics.
    width: int = Field(default=640, gt=0)
    height: int = Field(default=360, gt=0)
    hz: float = Field(default=10.0, gt=0)
    # The cameras' calibrations, one ``<topic>.yaml`` each; point it at a newer calibration of the real cameras.
    calibration_dir: Path = CALIBRATION_DIR
    # The image-based light a USD dome of intensity 1 lights the scene with: Filament's default indirect light (Filament ignores a dome's ambient light).
    dome_lux: float = Field(default=30_000.0, ge=0)
    # usdcam bakes the scene's still lighting once (cached), so a frame draws only what moves lit live: fast enough for both cameras.
    usdcam_bake: bool = True
    # usdcam's cache cap, GB (None: usdcam's); the AIC loop's bake is ~3.5 GB, and a cap under it bakes again on every start.
    usdcam_cache_max_gb: float | None = Field(default=None, gt=0)
    # The bake's lamps a texel keeps (None: usdcam's 4); 2 saves about 1 GB of RAM and of GPU memory, for a machine short of either. Changing it bakes again once.
    usdcam_bake_lamps_per_texel: int | None = Field(default=None, gt=0)
    # The bake's light texels a metre (None: usdcam's 10); 7 about halves its light pages, lamp shadows a little softer. Changing it bakes again once.
    usdcam_bake_texels_per_meter: float | None = Field(default=None, gt=0)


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
                    sensor=m20_camera(
                        config.calibration_dir / f"{topic}.yaml",
                        config.width,
                        config.height,
                        config.hz,
                        CAMERA_OPTICAL[topic],
                    ),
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
        # solid (it has no choices), so on_mount() namespaces it now rather than leaving a deferred call a blueprint can't be saved with
        on_mount(
            cameras.solidify(),
            spawn,
            shared={*raws.values(), *(f"{name}_info" for name in raws)},
        ),
        ChoiceAtom(
            name="CameraRenderer",
            # MuJoCo Filament where usdcam's worker is neither prebuilt beside the native modules nor buildable here.
            default="usdcam" if usdcam_worker_available() else "mujoco",
            choices={
                "usdcam": CameraRenderModule.blueprint(
                    renderer=partial(
                        UsdcamRenderer,
                        environment=environment,
                        bake=config.usdcam_bake,
                        cache_max_gb=config.usdcam_cache_max_gb,
                        bake_lamps_per_texel=config.usdcam_bake_lamps_per_texel,
                        bake_texels_per_meter=config.usdcam_bake_texels_per_meter,
                    ),
                    cameras=names,
                ),
                "mujoco": CameraRenderModule.blueprint(
                    renderer=partial(
                        MujocoRenderer, MujocoRenderSettings(dome_lux=config.dome_lux)
                    ),
                    cameras=names,
                ),
            },
        ),
        *(
            M20H264EncoderSim.blueprint(instance_name=f"{name}_encoder", fps=config.hz).remappings(
                [(M20H264EncoderSim, "image", raw), (M20H264EncoderSim, "video", name)]
            )
            for name, raw in raws.items()
        ),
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
    links = _m20_links(spawn)
    airys = (
        on_mount(
            M20AirySim.blueprint(
                attached_to=mount.name,
                excluded_links=links,
                motion_hz=AIRY_MOTION_HZ,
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
        for mount in LIDAR_MOUNTS
    )
    return autoconnect(
        # namespaced as on_mount() would, its shared streams named, as the SLAM choice leaves on_mount() a deferred call a blueprint can't be saved with
        autoconnect(controller, yesense, *airys, _slam(spawn)).namespace(
            # None of the M20's modules reads the simulator's epoch.
            spawn.name,
            shared=ROBOT_STREAMS | SIM_STREAMS - {"epoch"},
        ),
        # One renderer casts both Airys' sweeps on one copy of the scene, publishing on each twin's own lidar stream.
        M20LidarRenderModule.blueprint(
            lidars=tuple(f"{spawn.name}/{mount.name}/{M20AirySim.name}" for mount in LIDAR_MOUNTS)
        ),
    )


def m20_sim2_in(
    scene: Blueprint,
    spawn: Mount,
    premap: str | None = None,
    battery: SimBatteryConfig | None = None,
    cameras: bool = False,
    extra: Iterable[Blueprint] = (),
    camera_environment: str | None = None,
    # a relocalization match every Nth Airy sweep, ~1 s at 10 Hz as on the robot: lower corrects drift sooner, higher spares CPU
    relocalization_every_sweeps: int = 10,
) -> MetaBlueprint:
    """The M20's twins on ``spawn`` in ``scene`` with the robot's navigation stack, relocalization against ``premap`` and the patrol orchestrator, on the robot's frames: world (the planners' and the premap's), map (odometry, its start at the spawn point), the body under the spawn point's name. The usdcam camera renderer draws ``camera_environment`` (the scene's textured original) in place of the scene's own."""
    base_frame = f"{spawn.name}/{constants.BASE_FRAME}"
    composed = autoconnect(
        vis_module(viewer_backend=global_config.viewer),
        scene,
        _SIM_WORLD,
        # The cameras draw the M20's textured look; without them its body needs none.
        ChoiceAtom(
            name="RobotCameras",
            default="on" if cameras else "off",
            choices={
                "on": autoconnect(
                    m20_twins(spawn, battery, textured=True), m20_cameras(spawn, camera_environment)
                ),
                "off": m20_twins(spawn, battery),
            },
        ),
        # the real blueprint's voxel map, planners and follower and their values, on the sim's body frame; the Airy twins cast only what the ray tracer keeps, so it thins no further
        _configured(
            real.m20_nav_stack(
                lidar="deskewed_cloud", pre_trace_subsample=1, odom_frame=constants.MAP_FRAME
            ),
            {
                module: {"base_frame": base_frame}
                for module in (MLSPlannerNative, LocalPlannerNative, TrajectoryFollowerNative)
            },
        ),
        # the real blueprint's continuous relocalization and its values against the premap, mapped in the scene's own frame (its root), so the fix world -> premap is world -> scene root: one tf tree
        _configured(
            real.m20_relocalization(
                "deskewed_cloud",
                attempt_after_frames=list(_lidar_frames(spawn)),
                attempt_every_sweeps=relocalization_every_sweeps,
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
        *extra,
    )
    # One worker per module of its default choices; no Rerun, as its bridge held 11.5 GB of logged clouds (--viewer rerun brings it back).
    return composed.global_config(
        n_workers=len(composed.solidify().blueprints), transport="zenoh", viewer="none"
    )


def patrol_constants() -> dict[str, Any]:
    with PATROL_TOML.open("rb") as file:
        return dict(tomllib.load(file)["constants"])


def patrol_loop_m() -> float:
    """The straight length of one lap of the patrol's stops, back to the first."""
    stops = [AIC_LOCATIONS.locations[name] for name in patrol_constants()["goals"]]
    return sum(
        math.dist((stop.x, stop.y), (next_stop.x, next_stop.y))
        for stop, next_stop in zip(stops, stops[1:] + stops[:1], strict=False)
    )


class AicBatteryConfig(SimBatteryConfig):
    """The battery of the AIC loop patrol, on the scene's charger."""

    # 80% at start, so a patrol runs before it needs the charger.
    initial: float = Field(default=0.8, ge=0.0, le=1.0)
    # Charged on the charger in about 20 s, so a run sees a whole dock, charge and undock.
    charge_per_s: float = Field(default=0.02, ge=0.0)
    charger_xy: tuple[float, float] | None = (
        AIC_LOCATIONS.locations["charger"].x,
        AIC_LOCATIONS.locations["charger"].y,
    )

    @model_validator(mode="before")
    @classmethod
    def drain_over_one_lap(cls, data: Any) -> Any:
        """Left out, drain_per_m is what takes one lap of the patrol's stops (straight between them; the walked path is longer) from initial to the patrol's low mark, so it charges late in its first lap; started at or under the mark, a lap empties it, so it goes to charge at once."""
        if not isinstance(data, dict) or "drain_per_m" in data:
            return data
        initial = data.get("initial", cls.model_fields["initial"].default)
        low = patrol_constants()["low_battery"]
        lap_use = initial - low if initial > low else initial
        return {**data, "drain_per_m": lap_use / patrol_loop_m()}


# The M20 in the AIC loop on robot_open, relocalizing against the AIC premap (``python -m dimos.m20_sim2.scenes.aic_premap`` builds it) and patrolling its named locations.
m20_sim2 = autoconnect(
    m20_sim2_in(
        AicLoop.blueprint(instance_name="scene"),
        AicLoop.mounts.robot_open,
        premap=str(get_generated_data_dir(AIC_PREMAP)),
        battery=AicBatteryConfig(),
        camera_environment=AIC_LOOP_LOOKS,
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
