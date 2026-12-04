# Copyright 2025-2026 Dimensional Inc.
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

"""Unitree G1 SONIC (GEAR-SONIC) whole-body-control blueprint.

Unified 29-DOF policy: planner + encoder + decoder. Selectable GEAR locomotion
modes are exposed by the coordinator task:

    app.G1SonicCoordinator.task_invoke("sonic", "set_locomotion_mode", {"mode": "HAPPY_DANCE_WALK"})

Usage:
    dimos --transport zenoh --simulation mujoco run unitree-g1-sonic-wbc
    dimos --transport zenoh run unitree-g1-sonic-wbc

Use DimOS Desktop for visualization and operator controls.

Real hardware note: SONIC uses armature-derived PD gains (SONIC_KP/KD),
NOT the GR00T gain table. Never run this blueprint while the C++
g1_deploy_onnx_ref binary owns rt/lowcmd.
"""

from __future__ import annotations

import os
from pathlib import Path
import platform
from typing import Any, cast

from dimos.control.components import make_humanoid_joints
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.models import sonic_model_directory
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS, SONIC_KD, SONIC_KP
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.transport import ZenohTransport
from dimos.mapping.costmapper import CostMapper
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic
from dimos.robot.unitree.g1.config import G1
from dimos.robot.unitree.g1.control_safety import COMMAND_TIMEOUT_SECONDS
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import (
    G1WholeBodyConnection,
    G1WholeBodyConnectionConfig,
)
from dimos.robot.unitree.g1.sonic_coordinator import G1SonicCoordinator
from dimos.simulation.engines.mujoco_g1_connection import MujocoG1Connection
from dimos.simulation.scenes.catalog import resolve_scene_package
from dimos.utils.data import LfsPath

_G1_REAL_NAV_VOXEL_RESOLUTION = 0.08
_G1_NAV_ROTATION_DIAMETER = 0.8
_G1_NAV_SAFE_RADIUS_MARGIN = 0.6
assert G1.width_clearance is not None
_MUJOCO_LIDAR_CAMERAS = (
    "lidar_front_camera",
    "lidar_left_camera",
    "lidar_right_camera",
)
_MUJOCO_LIDAR_KWARGS: dict[str, Any] = {
    "camera_name": _MUJOCO_LIDAR_CAMERAS[0],
    "mujoco_lidar_camera_names": list(_MUJOCO_LIDAR_CAMERAS),
    "width": 320,
    "height": 240,
    "fps": 2,
    "enable_color": False,
    "enable_depth": False,
    "enable_pointcloud": True,
    "pointcloud_fps": 1.0,
    "enable_mujoco_lidar": True,
    "mujoco_lidar_geom_groups": [2, 3],
    "mujoco_lidar_raycast_width": 64,
    "mujoco_lidar_raycast_height": 32,
    "mujoco_lidar_robot_exclusion_radius": G1.width_clearance,
}

# Download models explicitly with dimos-sonic-models; blueprint discovery
# must not contact model hosts or materialize the old LFS archive.
_SONIC_RELEASE_DIR = sonic_model_directory()
_env_planner = os.environ.get("SONIC_PLANNER_PATH")
_SONIC_PLANNER_PATH = (
    Path(_env_planner) if _env_planner else _SONIC_RELEASE_DIR / "planner_sonic.onnx"
)

_MJCF_PATH = LfsPath("mujoco_sim/g1_gear_wbc.xml")
g1_joints = make_humanoid_joints("g1")
_G1_NUM_MOTORS = len(g1_joints)

_backend: Blueprint | MetaBlueprint
_connection_type: type[Module]
_declaration = G1WholeBodyConnectionConfig(kp=tuple(SONIC_KP), kd=tuple(SONIC_KD))
_connection_kwargs = {
    "kp": tuple(SONIC_KP),
    "kd": tuple(SONIC_KD),
    "deadman_timeout_s": COMMAND_TIMEOUT_SECONDS,
}

if global_config.simulation and global_config.simulation != "mujoco":
    raise ValueError("unitree-g1-sonic-wbc only supports --simulation mujoco")

if global_config.simulation == "mujoco":
    from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule
    from dimos.simulation.engines.robot_sim_binding import (
        RobotSimSpec,
        mjcf_joint_names_from_hardware,
    )

    _g1_sim_joints = tuple(g1_joints)
    _g1_sim_spec = RobotSimSpec(
        robot_id="g1",
        hardware_joints=_g1_sim_joints,
        root_body_names=("pelvis",),
        root_joint_names=("floating_base_joint",),
        require_floating_base=True,
        model_joint_names=mjcf_joint_names_from_hardware(_g1_sim_joints),
        imu_gyro_names=(
            "imu-pelvis-angular-velocity",
            "imu-torso-angular-velocity",
            "imu-angular-velocity",
            "gyro_pelvis",
            "imu_gyro",
        ),
        imu_accel_names=(
            "imu-pelvis-linear-acceleration",
            "imu-torso-linear-acceleration",
            "imu-linear-acceleration",
            "accelerometer_pelvis",
            "imu_accel",
        ),
        require_imu=True,
    )

    from dimos.mapping.voxels.module import VoxelGridMapper

    _scene_package = resolve_scene_package(global_config.scene_package)
    _scene_kwargs: dict[str, Any] = {}
    if _scene_package is not None:
        if _scene_package.mujoco_scene_path is None:
            raise ValueError(f"Scene package has no MuJoCo scene: {_scene_package.metadata_path}")
        _scene_kwargs = {
            "scene_xml": _scene_package.mujoco_scene_path,
            "robot_mjcf": _MJCF_PATH,
            "robot_root_body": "pelvis",
            "scene_entities": _scene_package.entities,
        }

    _backend = MujocoSimModule.blueprint(
        address=_MJCF_PATH,
        headless=True,
        dof=_G1_NUM_MOTORS,
        inject_legacy_assets=True,
        robot_sim_spec=_g1_sim_spec,
        reset_joint_positions=DEFAULT_ANGLES_DDS.tolist(),
        wait_for_control_command=True,
        **_MUJOCO_LIDAR_KWARGS,
        **_scene_kwargs,
    )
    _backend = autoconnect(_backend, MujocoG1Connection.blueprint(**_connection_kwargs)).remappings(
        [(MujocoSimModule, "imu", "sim_imu")]
    )
    _connection_type = MujocoG1Connection
    _tick_rate = 50.0
    _auto_arm = True
    _auto_dry_run = False
    _default_ramp_seconds = 0.0
    _decimation = 1
    _n_workers = 2
    _nav_stack = autoconnect(
        VoxelGridMapper.blueprint(emit_every=1),
        CostMapper.blueprint(
            initial_safe_radius_meters=G1.width_clearance + _G1_NAV_SAFE_RADIUS_MARGIN,
        ),
        ReplanningAStarPlanner.blueprint(
            robot_width=G1.width_clearance,
            robot_rotation_diameter=_G1_NAV_ROTATION_DIAMETER,
        ),
        MovementManager.blueprint(),
    )
    _nav_remap = [(VoxelGridMapper, "lidar", "pointcloud")]
else:
    _backend = G1WholeBodyConnection.blueprint(**_connection_kwargs)
    _connection_type = G1WholeBodyConnection
    _tick_rate = 50.0
    _auto_arm = False
    _auto_dry_run = True
    _default_ramp_seconds = 3.0
    _decimation = 1
    _n_workers = 10
    from dimos.hardware.sensors.lidar.pointlio.module import PointLio
    from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
    from dimos.mapping.ray_tracing.module import RayTracingVoxelMap

    _nav_stack = autoconnect(
        mid360_for_pointlio(),
        PointLio.blueprint(),
        RayTracingVoxelMap.blueprint(
            voxel_size=_G1_REAL_NAV_VOXEL_RESOLUTION,
            emit_every=0,
            global_emit_every=4,
            max_health=10,
            graze_cos=0.85,
        ),
        CostMapper.blueprint(
            initial_safe_radius_meters=G1.width_clearance + _G1_NAV_SAFE_RADIUS_MARGIN,
        ),
        ReplanningAStarPlanner.blueprint(
            robot_width=G1.width_clearance,
            robot_rotation_diameter=_G1_NAV_ROTATION_DIAMETER,
        ),
        MovementManager.blueprint(),
    )
    _nav_remap = []


def _require_zenoh() -> str | None:
    if global_config.transport == "zenoh":
        return None
    return "G1 SONIC requires --transport zenoh"


def _zenoh_latest_transport(topic: str, msg_type: type) -> ZenohTransport[Any]:
    """Keep only the newest command or feedback frame on each G1 topic."""
    return ZenohTransport(
        ZenohTopic(
            f"dimos/{topic.lstrip('/')}",
            msg_type,
            queue_capacity=1,
            qos=QOS_LATEST_WINS,
        )
    )


_remappings = [
    *_nav_remap,
    (G1SonicCoordinator, "twist_command", "cmd_vel"),
    (G1SonicCoordinator, "g1_joint_state", "g1_joints"),
    (G1SonicCoordinator, "g1_imu", "imu"),
    (_connection_type, "joint_state", "g1_joints"),
    (_connection_type, "position_command", "g1_position_command"),
]


def sonic_wbc_blueprint(*, webxr_enabled: bool = False) -> Blueprint | MetaBlueprint:
    """Compose SONIC on the coordinator with optional WebXR reference input."""
    coordinator = G1SonicCoordinator.blueprint(
        instance_name="ControlCoordinator",
        tick_rate=_tick_rate,
        reading_timeout_s=COMMAND_TIMEOUT_SECONDS,
        connections=[
            ConnectionConfig(**_declaration.model_dump(include=set(ConnectionConfig.model_fields)))
        ],
        tasks=[
            TaskConfig(
                name="sonic",
                type="g1_sonic_wbc",
                joint_names=g1_joints,
                priority=50,
                auto_start=True,
                params={
                    "encoder_onnx": _SONIC_RELEASE_DIR / "sonic_v1_1" / "model_encoder.onnx",
                    "decoder_onnx": _SONIC_RELEASE_DIR / "sonic_v1_1" / "model_decoder.onnx",
                    "planner_onnx": _SONIC_PLANNER_PATH,
                    "simulation": global_config.simulation == "mujoco",
                    "cpu_simulation": global_config.simulation == "mujoco"
                    and platform.system() == "Darwin",
                    "tick_rate": _tick_rate,
                    "auto_arm": _auto_arm,
                    "auto_dry_run": _auto_dry_run,
                    "default_ramp_seconds": _default_ramp_seconds,
                    "decimation": _decimation,
                    "webxr_enabled": webxr_enabled,
                },
            )
        ],
    )

    return (
        autoconnect(
            _backend,
            coordinator,
            _nav_stack,
        )
        .remappings(cast("Any", _remappings))
        .transports(
            {
                ("cmd_vel", Twist): _zenoh_latest_transport("cmd_vel", Twist),
                ("joint_command", JointState): _zenoh_latest_transport(
                    "/g1/arm_reference", JointState
                ),
                ("g1_joints", JointState): _zenoh_latest_transport("/g1/joints", JointState),
                ("g1_position_command", JointState): _zenoh_latest_transport(
                    "/g1/position_command", JointState
                ),
                ("imu", Imu): _zenoh_latest_transport("/g1/imu", Imu),
            }
        )
        .requirements(_require_zenoh)
        .global_config(robot_model="unitree_g1", n_workers=_n_workers, viewer="none")
    )


unitree_g1_sonic_wbc = autoconnect(sonic_wbc_blueprint())
