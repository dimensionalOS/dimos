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

"""Coordinator types and explicit composition helpers for Damiao deployments.

Blueprints wire a coordinator and a connection themselves with ``autoconnect``,
exactly like the xArm ones. The only shared helpers are the declarations that
must agree with the connection: the simulation swaps of the connection and the
cameras, and the stream remaps.
"""

from __future__ import annotations

from collections.abc import Mapping

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import ControlCoordinator
from dimos.control.teleop_coordinator import TeleopControlCoordinator
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.module import ModuleBase
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.manipulators.common.coordinators import ArmTwistCoordinator
from dimos.robot.manipulators.damiao.connection import DamiaoConnection
from dimos.robot.manipulators.damiao.robot import DamiaoRobot, MujocoScene
from dimos.simulation.engines.mujoco_arm_connection import MujocoArmConnection

# The name MujocoSimModule runs under, which apps and config look for.
SIM_INSTANCE = "mujocosimmodule"


class DamiaoCoordinator(ControlCoordinator):
    """One connection named arm, including a robot with two synchronized arms."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]


class DamiaoTwistCoordinator(ArmTwistCoordinator):
    """End-effector twists and gripper inputs, with joint commands over streams."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]


class DamiaoTeleopCoordinator(TeleopControlCoordinator):
    """WebXR inputs with a direct connection owning the robot."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


def start_positions(robot: DamiaoRobot) -> dict[str, float]:
    """The simulated start: the robot's home posture with its jaws closed.

    Loads the robot's model, to find where each jaw is closed.
    """
    home = robot.home_joints or [0.0] * len(robot.arm_joint_names)
    travel = robot.gripper_travel()
    closed = [travel[joint][0] for joint in robot.gripper_joint_names]
    return dict(zip(robot.joint_names, [*home, *closed], strict=True))


def arm_declaration(connection: type[DamiaoConnection]) -> ConnectionConfig:
    """The explicit position contract shared by the native and simulated deployment.

    Robot topology already names every driven joint, including the grippers;
    composing a blueprint does not need to load geometry to discover them.
    """
    return ConnectionConfig(
        source="arm",
        model=connection.robot.model,
        joint_commands={name: (Interface.POSITION,) for name in connection.robot.joint_names},
    )


def arm_connection(
    connection: type[DamiaoConnection], *, teach: bool = False, config_writes: bool = False
) -> Blueprint | MetaBlueprint:
    """The deployed connection, or a simulated one when ``--simulation`` is on.

    The simulation is the robot in MuJoCo when its data names a MuJoCo scene,
    otherwise joints that echo their commands. Both have the real connection's
    joints and ports.

    Blueprints call this at the point they compose their modules, so the
    simulation swap is visible next to the coordinator it feeds instead of
    hiding inside a general-purpose composer.

    Args:
        connection: The robot's connection.
        teach: Drive every arm joint with zero stiffness.
        config_writes: Serve ``set_config``, for calibration blueprints only.
            Calibration drives the real arm, so this refuses ``--simulation``.
    """
    declaration = arm_declaration(connection)
    if global_config.simulation:
        if config_writes:
            raise ValueError(
                "calibration drives the real arm: run the calibration blueprint without "
                "--simulation"
            )
        if connection.robot.mujoco is not None:
            return _mujoco_connection(declaration, connection.robot, connection.robot.mujoco)
        return MockJointConnection.blueprint(
            **declaration.model_dump(),
            initial_positions=start_positions(connection.robot),
        )
    return connection.blueprint(
        **declaration.model_dump(), teach=teach, config_writes=config_writes
    )


def _mujoco_connection(
    declaration: ConnectionConfig, robot: DamiaoRobot, scene: MujocoScene
) -> MetaBlueprint:
    """The robot in a headless MuJoCo sim of ``scene``, starting from ``start_positions``."""
    # mujoco is optional; import it only when a blueprint runs the sim.
    from dimos.robot.manipulators.damiao.mujoco_sim import DamiaoMujocoSim

    return autoconnect(
        MujocoArmConnection.blueprint(**declaration.model_dump()),
        DamiaoMujocoSim.blueprint(
            instance_name=SIM_INSTANCE,
            robot_mjcf=scene.robot,
            robot_meshdir=scene.meshdir,
            scene_xml=scene.world,
            dof=len(robot.joint_names),
            reset_joint_positions=list(start_positions(robot).values()),
            headless=True,
            # The colour stream the rig's camera blueprints ask of each D405.
            cameras=list(scene.cameras),
            width=640,
            height=480,
            fps=30,
            # The depth camera's colour is already on <name>_color_image.
            camera_name=scene.depth_camera,
            enable_color=False,
            enable_depth=True,
            # Its points, from rays cast through 120 x 90 of its pixels (6 to 10 mm
            # apart on the table), at 5 Hz and from 7 cm out, as a D405 sees.
            enable_pointcloud=True,
            enable_mujoco_lidar=True,
            mujoco_lidar_raycast_width=120,
            mujoco_lidar_raycast_height=90,
            mujoco_lidar_voxel_size=0.005,
            mujoco_lidar_min_range=0.07,
        ),
    ).remappings([(DamiaoMujocoSim, "pointcloud", "scene_pointcloud")])


def robot_cameras(
    cameras: Blueprint | MetaBlueprint, streams: Mapping[str, str] | None = None
) -> Blueprint | MetaBlueprint:
    """The real camera modules, or under ``--simulation`` none: the MuJoCo sim renders them.

    The sim publishes each camera of the robot's ``MujocoScene`` on
    ``<name>_color_image`` and ``<name>_camera_info``.

    Args:
        cameras: The camera modules on the real robot.
        streams: Sim ports renamed to the streams these cameras publish on,
            e.g. ``{"left_wrist_color_image": "left_wrist_image"}``.
    """
    if not global_config.simulation:
        return cameras
    return autoconnect().remappings(
        [(SIM_INSTANCE, port, stream) for port, stream in (streams or {}).items()]
    )


def arm_remaps(
    connection: type[DamiaoConnection],
    coordinator: type[ControlCoordinator],
) -> list[tuple[type[ModuleBase], str, str]]:
    """Wire the connection's command stream and the coordinator's joint state.

    While simulating, the command stream belongs to the connection that
    ``arm_connection`` substituted, so the remap names it instead.
    """
    module: type[ModuleBase] = connection
    if global_config.simulation:
        module = MujocoArmConnection if connection.robot.mujoco is not None else MockJointConnection
    return [
        (module, "position_command", "arm_position_command"),
        (coordinator, "arm_joint_state", "joint_state"),
    ]
