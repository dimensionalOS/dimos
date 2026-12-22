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

"""SONIC with hardware or sim2, WebXR controllers, optional trackers and recording.

    dimos run unitree-g1-sonic-wbc --choice backend=mujoco
    dimos run unitree-g1-sonic-wbc --choice backend=real

All headsets use the same WebXR input. Body tracking is requested as an
optional capability, and A+X selects it when a complete body window exists.
"""

from datetime import datetime
from pathlib import Path
import platform
from typing import Any

from pydantic import Field

from dimos.constants import STATE_DIR
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import SONIC_KD, SONIC_KP
from dimos.core.coordination.blueprints import ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.stream import In
from dimos.core.transport import ZenohTransport, pZenohTransport
from dimos.hardware.end_effectors.unitree.dex1.module import Dex1
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.mapping.costmapper import CostMapper
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.memory.module import Recorder, RecorderConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic
from dimos.robot.unitree.g1.body import G1Body
from dimos.robot.unitree.g1.body_sim import G1_ODOM_TF
from dimos.robot.unitree.g1.config import G1, G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import COMMAND_TIMEOUT_SECONDS
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.sonic_coordinator import G1SonicCoordinator
from dimos.sim2.camera import SimCamera
from dimos.sim2.devices import on_mount
from dimos.sim2.livox import LivoxSim
from dimos.sim2.module import SimModule
from dimos.sim2.odom_tf import OdomTf
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.simulation.scenes.office_555.room import Office555
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.sonic import SonicWebXRTeleopModule


class G1SonicRecorderConfig(RecorderConfig):
    db_path: str | Path = Field(
        default_factory=lambda: str(
            STATE_DIR / "recordings" / f"session_g1_sonic_{datetime.now():%Y%m%d_%H%M%S}.db"
        )
    )


class G1SonicRecorder(Recorder):
    """Record policy output, operator intent and measured body/hand feedback."""

    dedicated_worker = True
    config: G1SonicRecorderConfig
    color_image: In[Image]
    left_wrist_image: In[Image]
    right_wrist_image: In[Image]
    joint_state: In[JointState]
    position_command: In[JointState]
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    head_pose: In[PoseStamped]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    left_joint_state: In[JointState]
    right_joint_state: In[JointState]
    teleop_buttons: In[Buttons]
    status: In[String]

    def _resolve_ts(self, name: str, msg: Any) -> float:
        if name == "status":
            return EpisodeStatus.from_json(msg.data).ts
        return super()._resolve_ts(name, msg)


def _latest(topic: str, message_type: type) -> ZenohTransport[Any]:
    return ZenohTransport(
        ZenohTopic(
            f"dimos/{topic}",
            message_type,
            queue_capacity=1,
            qos=QOS_LATEST_WINS,
        )
    )


# Measured OpenCV checkerboard/AprilTag intrinsics for the G1's two USB wrist cameras
# (JR0001 left: 65 views, RMS 0.55 px, HFOV 89.5 deg; JR0002 right: 56 views, RMS 0.45 px, HFOV 85.8 deg).
_WRIST_CAMERA_SPECS: tuple[tuple[str, str, dict[str, Any]], ...] = (
    (
        "left",
        "JR0001",
        {
            "frame_id": "left_wrist/camera_optical",
            "width": 640,
            "height": 480,
            "distortion_model": "plumb_bob",
            "D": [0.01888, -0.01742, 0.0, 0.0, 0.0],
            "K": [322.95, 0.0, 356.03, 0.0, 322.95, 254.10, 0.0, 0.0, 1.0],
            "R": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "P": [322.95, 0.0, 356.03, 0.0, 0.0, 322.95, 254.10, 0.0, 0.0, 0.0, 1.0, 0.0],
        },
    ),
    (
        "right",
        "JR0002",
        {
            "frame_id": "right_wrist/camera_optical",
            "width": 640,
            "height": 480,
            "distortion_model": "plumb_bob",
            "D": [0.10546, -0.05814, 0.0, 0.0, 0.0],
            "K": [344.56, 0.0, 312.92, 0.0, 344.56, 232.33, 0.0, 0.0, 1.0],
            "R": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "P": [344.56, 0.0, 312.92, 0.0, 0.0, 344.56, 232.33, 0.0, 0.0, 0.0, 1.0, 0.0],
        },
    ),
)


def _usb_wrist_cameras() -> MetaBlueprint:
    """Standard camera modules for the G1's two USB wrist cameras.

    Bind by the cameras' USB IDs, with normal module config overrides for other
    hardware. Device numbering can change across reconnects. Uses single-frame
    V4L2 buffering to avoid multi-frame stale lag and measured pinhole intrinsics.
    """
    return autoconnect(
        *(
            WebcamModule.blueprint(
                instance_name=f"{side}_wrist",
                frame_id=f"{side}_wrist/camera_link",
                transform=None,
                hardware={
                    "camera_index": f"/dev/v4l/by-id/usb-{device}_{device}_{device}-video-index0",
                    "width": 640,
                    "height": 480,
                    "fps": 15.0,
                    "buffer_size": 1,
                    "camera_info": cam_info,
                    "frame_id_prefix": f"{side}_wrist",
                },
            )
            for side, device, cam_info in _WRIST_CAMERA_SPECS
        )
    ).remappings(
        [
            (f"{side}_wrist", port, f"{side}_wrist_{suffix}")
            for side in ("left", "right")
            for port, suffix in (("color_image", "image"), ("camera_info", "camera_info"))
        ]
    )


def _robot(*, simulation: bool) -> MetaBlueprint:
    body = G1Dex1BodySim if simulation else G1Body
    hand = Dex1Sim if simulation else Dex1
    mounted = Office555.mounts.main.name if simulation else None
    imu_frame = f"{mounted}/base_link" if mounted else "base_link"
    declaration = G1WholeBodyConnectionConfig(imu_frame=imu_frame)
    hands = []
    for side in ("left", "right"):
        mount = getattr(body.mounts, f"{side}_hand")
        hands.append(
            on_mount(
                hand.blueprint(side=side, source=f"{side}_dex1", attached_to=mount.name).remappings(
                    [
                        (hand, "gripper_command", f"{side}_gripper_command"),
                        (hand, "motor_state", f"{side}_motor_state"),
                        (hand, "joint_state", f"{side}_joint_state"),
                    ]
                ),
                mount,
                shared={f"{side}_gripper_command", f"{side}_motor_state", f"{side}_joint_state"},
            )
        )
    sensors = (
        autoconnect(
            CameraRenderModule.blueprint(
                renderer=MujocoRenderer,
                cameras=tuple(
                    f"{mount}/simcamera"
                    for mount in ("camera", "left_wrist_camera", "right_wrist_camera")
                ),
            ),
            on_mount(
                SimCamera.blueprint(attached_to=body.mounts.camera.name, shared_renderer=True),
                body.mounts.camera,
                shared={"color_image", "camera_info"},
            ),
            *(
                on_mount(
                    SimCamera.blueprint(
                        attached_to=getattr(body.mounts, f"{side}_wrist_camera").name,
                        # Measured JR0001/JR0002 wide-angle lenses (~87.7 deg HFOV -> 71.5 deg VFOV at 4:3).
                        fovy=71.5,
                        mass_kg=0.02,
                        size_m=(0.025, 0.025, 0.02),
                        shared_renderer=True,
                    ).remappings(
                        [
                            (SimCamera, "color_image", f"{side}_wrist_image"),
                            (SimCamera, "camera_info", f"{side}_wrist_camera_info"),
                        ]
                    ),
                    getattr(body.mounts, f"{side}_wrist_camera"),
                    shared={f"{side}_wrist_image", f"{side}_wrist_camera_info"},
                )
                for side in ("left", "right")
            ),
            on_mount(
                LivoxSim.blueprint(attached_to=body.mounts.lidar.name),
                body.mounts.lidar,
                shared={"lidar"},
            ),
            OdomTf.blueprint(**G1_ODOM_TF),
        )
        if simulation
        else autoconnect(
            RealSenseCamera.blueprint(frame_id="camera"),
            ChoiceAtom(
                name="wrist_cameras",
                choices={"off": autoconnect(), "usb": _usb_wrist_cameras()},
                default="usb",
            ),
        )
    )
    recording = autoconnect(
        EpisodeMonitorModule.blueprint(
            task="G1 SONIC teleoperation",
            reserved_button_chords=[["A", "B", "X", "Y"]],
        ),
        G1SonicRecorder.blueprint(
            record_tf=True,
            poseless_streams=[
                "color_image",
                "left_wrist_image",
                "right_wrist_image",
                "joint_state",
                "position_command",
                "left_cartesian_command",
                "right_cartesian_command",
                "head_pose",
                "left_gripper_command",
                "right_gripper_command",
                "teleop_buttons",
                "left_motor_state",
                "right_motor_state",
                "left_joint_state",
                "right_joint_state",
                "status",
            ],
            stream_codecs={"status": "json"},
        ),
    )
    robot = autoconnect(
        body.blueprint(
            attached_to=mounted,
            kp=tuple(SONIC_KP),
            kd=tuple(SONIC_KD),
            **({"network_interface": "eth0", "feedback_rate_hz": 100.0} if not simulation else {}),
        ),
        sensors,
        *hands,
        G1SonicCoordinator.blueprint(
            instance_name="ControlCoordinator",
            tick_rate=50.0,
            reading_timeout_s=COMMAND_TIMEOUT_SECONDS,
            connections=[
                ConnectionConfig(
                    **declaration.model_dump(include=set(ConnectionConfig.model_fields))
                )
            ],
            tasks=[
                TaskConfig(
                    name="sonic",
                    type="g1_sonic_wbc",
                    joint_names=list(G1_JOINT_NAMES),
                    priority=50,
                    auto_start=True,
                    params={
                        "simulation": simulation,
                        "cpu_simulation": simulation and platform.system() == "Darwin",
                        "tick_rate": 50.0,
                        "auto_arm": simulation,
                        "auto_dry_run": not simulation,
                        "default_ramp_seconds": 0.0 if simulation else 3.0,
                        "webxr_enabled": True,
                    },
                )
            ],
        ),
        SonicWebXRTeleopModule.blueprint(input_timeout_s=0.15),
        ChoiceAtom(name="recording", choices={"on": recording, "off": autoconnect()}, default="on"),
    ).remappings(
        [
            (G1SonicCoordinator, "g1_position_command", "position_command"),
            (G1SonicCoordinator, "g1_joint_state", "joint_state"),
            (G1SonicCoordinator, "g1_imu", "imu"),
            (G1SonicCoordinator, "twist_command", "cmd_vel"),
            (SonicWebXRTeleopModule, "tele_cmd_vel", "cmd_vel"),
            (SonicWebXRTeleopModule, "left_controller_output", "left_cartesian_command"),
            (SonicWebXRTeleopModule, "right_controller_output", "right_cartesian_command"),
        ]
    )
    if simulation:
        robot = autoconnect(
            Office555.blueprint(),
            SimModule.blueprint(backend=MujocoBackend),
            # Andrew's G1 mapper (#5640/#5641), registered to this scene's
            # actual TF root. Mapping does not require autonomous navigation.
            RayTracingVoxelMap.blueprint(
                voxel_size=0.08,
                max_range=15.0,
                global_emit_every=50,
                world_frame="office_555",
            ),
            on_mount(
                robot,
                Office555.mounts.main,
                shared={"odom", "color_image", "camera_info", "lidar", "cmd_vel"},
            ),
        )
    prefix = "main/" if simulation else ""
    return robot.transports(
        {
            ("cmd_vel", Twist): _latest("cmd_vel", Twist),
            (f"{prefix}joint_command", JointState): _latest("g1/arm_reference", JointState),
            (f"{prefix}position_command", JointState): _latest("g1/position_command", JointState),
            (f"{prefix}joint_state", JointState): _latest("g1/joints", JointState),
            (f"{prefix}imu", Imu): _latest("g1/imu", Imu),
            (f"{prefix}body_tracking", BodyTrackingSnapshot): pZenohTransport(
                ZenohTopic("dimos/g1/body_tracking", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}teleop_buttons", Buttons): _latest("g1/teleop_buttons", Buttons),
        }
    )


def _require_zenoh() -> str | None:
    return None if global_config.transport == "zenoh" else "G1 SONIC requires --transport zenoh"


unitree_g1_sonic_wbc = (
    autoconnect(
        ChoiceAtom(
            name="backend",
            choices={"real": _robot(simulation=False), "mujoco": _robot(simulation=True)},
            default="mujoco" if global_config.simulation else "real",
        ),
        ChoiceAtom(
            name="navigation",
            default="off",
            choices={
                "off": autoconnect(),
                "on": autoconnect(
                    CostMapper.blueprint(
                        initial_safe_radius_meters=(G1.width_clearance or 0.4) + 0.6
                    ),
                    ReplanningAStarPlanner.blueprint(
                        robot_width=G1.width_clearance, robot_rotation_diameter=0.8
                    ),
                    MovementManager.blueprint(),
                ),
            },
        ),
    )
    .requirements(_require_zenoh)
    # Keep USD scene loading separate from other modules' startup work.
    # This also covers the three optional navigation modules.
    .global_config(n_workers=16, robot_model="unitree_g1", viewer="none")
)
