#!/usr/bin/env python3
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

"""R1 Pro ControlCoordinator, ROS connection, and Point-LIO on the chassis Mid-360.

The R1 Pro is driven through ``R1ProConnection`` alone: the 18-DOF upper body
takes positions and the holonomic chassis takes speeds, both through the
coordinator's per-robot ports — no transport adapters in between.
``base_link`` is placed by Point-LIO, not wheel odometry.

Usage:
    dimos run r1pro-coordinator
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.stream import In, Out, TransportSpec
from dimos.core.transport import ZenohTransport
from dimos.hardware.sensors.camera.v4l2.module import V4L2Camera
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic, Zenoh
from dimos.robot.galaxea.r1pro.config import (
    R1PRO_CHASSIS_LIDAR_HOST_IP,
    R1PRO_CHASSIS_LIDAR_IP,
)
from dimos.robot.galaxea.r1pro.connection import (
    R1PRO_BASE_JOINTS,
    R1PRO_UPPER_BODY_JOINTS,
    R1ProConnection,
    R1ProConnectionConfig,
)
from dimos.robot.galaxea.r1pro.head_cameras import (
    HeadCameraInfo,
    HeadLeftCamera,
    HeadRightCamera,
)
from dimos.robot.galaxea.r1pro.lio import R1ProLio, R1ProLioConfig, R1ProPointLio
from dimos.visualization.rerun.bridge import RerunBridgeModule
from dimos.visualization.rerun.websocket_server import RerunWebSocketServer


class R1ProJointCoordinator(ControlCoordinator):
    """R1 Pro control using joint feedback, without requiring a chassis IMU."""

    r1pro_position_command: Out[JointState]
    r1pro_velocity_command: Out[JointState]
    r1pro_joint_state: In[JointState]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]


class R1ProCoordinator(R1ProJointCoordinator):
    """The R1 Pro driven through ``R1ProConnection``, robot name "r1pro".

    ``r1pro_position_command`` carries the 18 upper-body joints' targets and
    ``r1pro_velocity_command`` the native body forward/lateral/turn velocities;
    ``r1pro_joint_state`` is the joint
    feedback and ``r1pro_imu`` the chassis IMU (the torso IMU stays on the
    bus, as before).
    """

    r1pro_imu: In[Imu]


def _r1pro_rerun_blueprint() -> Any:
    """Two-tab viewer layout: main (head stereo + 3D) and all cameras + depth.

    Entity paths assume the bridge's default ``entity_prefix="world"``.
    """
    import rerun as rr
    import rerun.blueprint as rrb

    main_tab = rrb.Horizontal(
        rrb.Vertical(
            rrb.Spatial2DView(origin="world/head_left_color", name="Head left"),
            rrb.Spatial2DView(origin="world/head_right_color", name="Head right"),
        ),
        rrb.Spatial3DView(
            origin="world",
            name="3D",
            background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
            line_grid=rrb.LineGrid3D(
                plane=rr.components.Plane3D.XY.with_distance(0.5),
            ),
        ),
        column_shares=[1, 2],
        name="Head + 3D",
    )

    cameras_tab = rrb.Grid(
        # Row 1 — RGB.
        rrb.Spatial2DView(origin="world/head_left_color", name="Head left"),
        rrb.Spatial2DView(origin="world/head_right_color", name="Head right"),
        rrb.Spatial2DView(origin="world/wrist_left_color", name="Wrist left"),
        rrb.Spatial2DView(origin="world/wrist_right_color", name="Wrist right"),
        # Row 2 — depth.
        rrb.Spatial2DView(origin="world/head_depth", name="Head depth"),
        grid_columns=4,
        name="All cameras",
    )

    return rrb.Blueprint(
        rrb.Tabs(main_tab, cameras_tab),
        rrb.TimePanel(state="hidden"),
        rrb.SelectionPanel(state="hidden"),
    )


# Per-entity rate caps for the rerun bridge (visualization only — the
# coordinator sees full rate). Sized for an on-robot deployment viewed over
# WiFi. Keys are rerun entity paths.
_RERUN_MAX_HZ = {
    "world/head_left_color": 5.0,
    "world/head_right_color": 5.0,
    "world/wrist_left_color": 5.0,
    "world/wrist_right_color": 5.0,
    # Raw float32 Points3D; uncapped it out-bytes every camera stream.
    "world/lidar": 5.0,
}


# Per-topic overrides for the rerun bridge (None = suppress entirely).
_RERUN_VISUAL_OVERRIDE = {
    # Raw depth frames are the heaviest payloads on the viewer link.
    "world/head_depth": None,
}


rerun_config = {
    "blueprint": _r1pro_rerun_blueprint,
    "pubsubs": [Zenoh()],
    # A live viewer needs only a small rolling buffer, and every viewer
    # (re)connect replays the whole buffer before going live.
    "memory_limit": "256MB",
    "max_hz": _RERUN_MAX_HZ,
    "visual_override": _RERUN_VISUAL_OVERRIDE,
}


def r1pro_visualization() -> Blueprint | MetaBlueprint:
    if global_config.viewer == "rerun":
        return autoconnect(
            RerunBridgeModule.blueprint(**rerun_config),
            RerunWebSocketServer.blueprint(),
        )
    if global_config.viewer == "none":
        return Blueprint(blueprints=())
    raise ValueError(f"Unsupported viewer: {global_config.viewer}")


def _zenoh_transport(
    topic: str,
    msg_type: type,
    *,
    latest_wins: bool = False,
) -> TransportSpec:
    return ZenohTransport.spec(
        ZenohTopic(
            f"dimos/{topic.lstrip('/')}",
            msg_type,
            qos=QOS_LATEST_WINS if latest_wins else None,
        )
    )


def _head_cameras() -> list[Blueprint]:
    """Both head eyes and their intrinsics; see ``head_cameras``."""
    return [HeadLeftCamera.blueprint(), HeadRightCamera.blueprint(), HeadCameraInfo.blueprint()]


# The wrist D405s share one USB 3.0 controller, which cannot carry colour and depth from both at
# 1280x720, what Galaxea's wrist driver opens (so vendor_setup.sh does not start it); colour alone
# fits. by-path pins each wrist to its USB port; video-index4 is a D405's colour node.
_WRIST_V4L2 = (
    "/dev/v4l/by-path/platform-14160000.pcie-pci-0004:01:00.0-usb-0:{port}:1.0-video-index4"
)


def _wrist_cameras() -> list[Blueprint]:
    """Both wrists' colour as 640x480 JPEG at 30 fps, encoded by the Jetson.

    The Jetson encoder costs about 4% of one core per wrist. It needs 640 px
    rows: the camera writes 1280-byte rows, the same as the encoder's buffers;
    at 848 px (1696-byte rows into 1792-byte buffer rows) the image comes out
    scrambled with no error. 640x480 at 30 fps is also the largest size at
    which both wrists can send colour and depth together through their shared
    USB controller. The rate must be set: a D405 defaults to 90 fps, at which
    its colour stream on this controller never delivers a frame.
    """
    return [
        V4L2Camera.blueprint(
            instance_name=f"wrist_{side}",
            device=_WRIST_V4L2.format(port=port),
            frame_id=f"{side}_d405_link",
            width=640,
            height=480,
            fps=30.0,
            hardware=True,
        )
        for side, port in (("left", 2), ("right", 1))
    ]


def r1pro_control(
    *,
    tasks: Sequence[TaskConfig] | None = None,
    **connection: Any,
) -> MetaBlueprint:
    """R1ProConnection, R1ProCoordinator and the head and wrist cameras.

    ``tasks`` overrides the default task set (whole-body trajectory + chassis
    velocity); transports and remappings stay identical either way.
    Other keyword args are ``R1ProConnectionConfig`` fields.
    """
    resolved_tasks = (
        list(tasks)
        if tasks is not None
        else [
            joint_trajectory_task(R1PRO_UPPER_BODY_JOINTS),
            TaskConfig(
                name="vel_chassis",
                type="twist_velocity",
                joint_names=R1PRO_BASE_JOINTS,
                params={
                    "axes": ["linear.x", "linear.y", "angular.z"],
                    "timeout": 0.2,
                },
                priority=10,
            ),
        ]
    )

    declaration = R1ProConnectionConfig(**connection)
    coordinator = R1ProCoordinator if declaration.enable_imu else R1ProJointCoordinator
    return (
        autoconnect(
            R1ProConnection.blueprint(**declaration.model_dump()),
            *_head_cameras(),
            *_wrist_cameras(),
            coordinator.blueprint(
                instance_name="ControlCoordinator",
                tick_rate=100,
                connections=[
                    ConnectionConfig(
                        source=declaration.source,
                        model=declaration.model,
                        joint_commands=declaration.joint_commands,
                        deadman_timeout_s=declaration.deadman_timeout_s,
                    )
                ],
                tasks=resolved_tasks,
            ),
        )
        # The connection's ports onto the coordinator's per-robot ports, and
        # the head cameras onto their public names.
        .remappings(
            [
                (R1ProConnection, "position_command", "r1pro_position_command"),
                (R1ProConnection, "velocity_command", "r1pro_velocity_command"),
                (coordinator, "r1pro_joint_state", "joint_state"),
                # The chassis IMU feeds the coordinator's sensor state, as it
                # did through the whole-body adapter; the torso IMU stays a
                # plain bus stream.
                *([(coordinator, "r1pro_imu", "imu_chassis")] if declaration.enable_imu else []),
                # Keeps its name for the navigation consumers that read it.
                (R1ProConnection, "odom", "chassis_odom"),
                (HeadLeftCamera, "jpeg_out", "head_left_color"),
                (HeadRightCamera, "jpeg_out", "head_right_color"),
                (HeadCameraInfo, "left_info", "head_left_info"),
                (HeadCameraInfo, "right_info", "head_right_info"),
                ("wrist_left", "jpeg_out", "wrist_left_color"),
                ("wrist_right", "jpeg_out", "wrist_right_color"),
            ]
        )
        .transports(
            {
                # Both IMUs stay on the bus under their old topics.
                ("imu_chassis", Imu): _zenoh_transport("/r1pro/imu", Imu),
                ("imu_torso", Imu): _zenoh_transport("/imu_torso", Imu),
                # Wheel odometry (pose + twist) for navigation consumers.
                ("odometry", Odometry): _zenoh_transport("/odometry", Odometry),
                ("chassis_odom", PoseStamped): _zenoh_transport("/chassis/odom", PoseStamped),
                # Public Twist bus: any module's cmd_vel Out drives the
                # coordinator's twist_command In, which the chassis velocity
                # task claims.
                ("cmd_vel", Twist): _zenoh_transport("/cmd_vel", Twist),
                ("twist_command", Twist): _zenoh_transport("/cmd_vel", Twist),
                # Sensor pass-throughs.
                ("head_left_color", CompressedImage): _zenoh_transport(
                    "/head_left_color", CompressedImage, latest_wins=True
                ),
                ("head_right_color", CompressedImage): _zenoh_transport(
                    "/head_right_color", CompressedImage, latest_wins=True
                ),
                ("head_left_info", CameraInfo): _zenoh_transport("/head_left_info", CameraInfo),
                ("head_right_info", CameraInfo): _zenoh_transport("/head_right_info", CameraInfo),
                ("head_depth", Image): _zenoh_transport("/head_depth", Image, latest_wins=True),
                ("wrist_left_color", CompressedImage): _zenoh_transport(
                    "/wrist_left_color", CompressedImage, latest_wins=True
                ),
                ("wrist_right_color", CompressedImage): _zenoh_transport(
                    "/wrist_right_color", CompressedImage, latest_wins=True
                ),
                # ControlCoordinator outs.
                ("coordinator_joint_state", JointState): _zenoh_transport(
                    "/coordinator/joint_state", JointState
                ),
            }
        )
        .global_config(transport="zenoh")
    )


def r1pro_lidar_odometry() -> MetaBlueprint:
    """Our Mid-360 driver (per-point times, its own IMU) into Point-LIO, plus the mount tf."""
    lidar_frame = R1ProLioConfig.model_fields["lidar_frame"].default
    return autoconnect(
        mid360_for_pointlio(
            frame_id=lidar_frame,
            lidar_ip=R1PRO_CHASSIS_LIDAR_IP,
            host_ip=R1PRO_CHASSIS_LIDAR_HOST_IP,
        ),
        R1ProPointLio.blueprint(
            sensor_frame_id=lidar_frame,
            # Standing still at 0.01 the pose stepped ~7 mm a scan (the robot jittered in the viewer); 1.0 took it to 2.5 mm.
            lidar_meas_cov=1.0,
        ).remappings([(R1ProPointLio, "odometry", "pointlio_odometry")]),
        R1ProLio.blueprint(),
    ).remappings(
        [
            (R1ProLio, "odometry", "pointlio_odometry"),
            # The name the planners already read.
            (R1ProLio, "pose", "chassis_odom"),
        ]
    )


# n_workers keeps the 100 Hz coordinator tick loop out of the interpreter running the connection's sensor threads.
r1pro_coordinator = (
    autoconnect(
        r1pro_visualization(),
        # Off, so base_link has exactly one parent: Point-LIO's, through the mount.
        r1pro_control(publish_odom_tf=False),
        r1pro_lidar_odometry(),
    )
    .remappings(
        # Drive the base from the viewer.
        [(RerunWebSocketServer, "tele_cmd_vel", "twist_command")]
    )
    .global_config(n_workers=4)
)
