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

"""G1 whole-body policies with hardware or sim2, WebXR and recording.

The same composition supports SONIC (default), Humanoid-GPT and Holosoma.
Use holosoma_global_superodom with onboard lidar and holosoma_global_mocap
with a surveyed camera. Both hardware trackers default to shadow.

Select recording=calibration on SONIC to retain driver writes and lossless wrist images.
Select manipulation=bottle for pick and place, or manipulation=full for
the surveyed delivery skills. Hardware defaults to driving, the scene to the full routine.

    dimos run unitree-g1-sonic-wbc --choice backend=mujoco
    dimos run unitree-g1-sonic-wbc --choice backend=mujoco --choice scene=kitchen_living
    dimos run unitree-g1-sonic-wbc --choice backend=real

All headsets use the same WebXR input. Body tracking is requested as an
optional capability, and A+X selects it when a complete body window exists.
"""

from collections.abc import AsyncIterator
from dataclasses import replace
from datetime import datetime
import os
from pathlib import Path
import sys
from typing import Any, Literal

from pydantic import Field

from dimos.agents.skills.contextual import ContextualSkills
from dimos.constants import STATE_DIR
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.humanoid_gpt.constants import TRACK_KD, TRACK_KP
from dimos.control.policy_record import PolicyCommandRecord
from dimos.control.sonic.planner_module import SonicPlanner
from dimos.control.sonic.sonic_pipeline import SONIC_KD, SONIC_KP
from dimos.control.tasks.g1_holosoma_task.profile import holosoma_task
from dimos.control.tasks.g1_humanoid_gpt_task.profile import humanoid_gpt_standby, humanoid_gpt_task
from dimos.control.tasks.g1_sonic_wbc_task.profile import sonic_task
from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.stream import In, Transport
from dimos.core.transport import ZenohTransport, pZenohTransport
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.hardware.end_effectors.unitree.dex1.module import Dex1
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.hardware.sensors.lidar.livox.module import Mid360
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.mapping.costmapper import CostMapper
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.mapping.relocalization.cloud_relocalizer import MID360_NAV
from dimos.mapping.relocalization.module import PremapModule
from dimos.memory.module import Recorder, RecorderConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_LATEST_WINS, Topic as ZenohTopic
from dimos.robot.unitree.g1.body import G1Body
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.body_sim import G1_ODOM_FRAME, G1_ODOM_TF
from dimos.robot.unitree.g1.commissioning import CommissioningMode
from dimos.robot.unitree.g1.config import G1, G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import COMMAND_TIMEOUT_SECONDS

# Real G1 hardware enforces strict 100 ms COMMAND_TIMEOUT_SECONDS on Jetson.
# Desktop simulation runs on non-RT OSes where SimModule pauses alongside the
# coordinator during brief host stalls; tolerate up to 1 s of wall-clock jitter.
_SIMULATION_READING_TIMEOUT_SECONDS = 1.0
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim, wrist_camera_config
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import (
    G1MotorWrite,
    G1WholeBodyConnectionConfig,
)
from dimos.robot.unitree.g1.lio import G1Lio
from dimos.robot.unitree.g1.onboard_workspace import HEAD_RGBD, OnboardWorkspace
from dimos.robot.unitree.g1.packing_sensors import G1PackingSensors, PackingView, PickupCameraInfo
from dimos.robot.unitree.g1.packing_skills import G1PackingSkills
from dimos.robot.unitree.g1.pickup_policy import PickupRequest, PickupResponse
from dimos.robot.unitree.g1.pickup_worker import PickupWorker
from dimos.robot.unitree.g1.skill_module import G1SkillModule
from dimos.robot.unitree.g1.support import G1SupportState
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator, G1MotorCoordinator
from dimos.robot.unitree.g1.workspace import WorkspaceEstimate
from dimos.robot.unitree.g1.workspace_localizer import WorkspaceLocalizer
from dimos.sim2.camera import SimCamera, SimCameraConfig
from dimos.sim2.devices import on_mount
from dimos.sim2.livox import LivoxSim
from dimos.sim2.module import SimModule
from dimos.sim2.odom_tf import OdomTf
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.scene import SimScene
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.simulation.scenes.kitchen_living.optics import (
    BODY_TAG,
    TAG_SIZE_M,
    station_sensor,
)
from dimos.simulation.scenes.kitchen_living.room import KitchenLiving
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL
from dimos.simulation.scenes.office_555.room import Office555
from dimos.simulation.scenes.surveyed_room import SurveyedRoom
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule
from dimos.utils.generic import high_rate_worker_gc, pin_worker, set_worker_nice


class G1SonicRecorderConfig(RecorderConfig):
    record_motor_writes: bool = False
    record_hand_writes: bool = False
    record_kitchen_actions: bool = False
    record_workspace: bool = False
    # Lossless workspace depth is for short calibration or failure replays.
    record_workspace_images: bool = False
    # Full scans are several MB/s. Retain them only for localization replay.
    record_lidar_inputs: bool = False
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
    camera_info: In[CameraInfo]
    left_wrist_camera_info: In[CameraInfo]
    right_wrist_camera_info: In[CameraInfo]
    joint_state: In[JointState]
    imu: In[Imu]
    cmd_vel: In[Twist]
    odom: In[Odometry]
    estimated_odom: In[Odometry]
    comparison_odom: In[Odometry]
    workspace_estimate: In[WorkspaceEstimate]
    workspace_camera_info: In[CameraInfo]
    workspace_color: In[Image]
    workspace_depth: In[Image]
    lio_sensor_odometry: In[Odometry]
    lidar: In[PointCloud2]
    lidar_imu: In[Imu]
    position_command: In[JointState]
    motor_command: In[MotorCommandArray]
    policy_command_record: In[PolicyCommandRecord]
    motor_write: In[G1MotorWrite]
    support_state: In[G1SupportState]
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    head_pose: In[PoseStamped]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
    left_dex1_position_command: In[JointState]
    right_dex1_position_command: In[JointState]
    left_motor_write: In[MotorCommandArray]
    right_motor_write: In[MotorCommandArray]
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    left_joint_state: In[JointState]
    right_joint_state: In[JointState]
    teleop_buttons: In[Buttons]
    status: In[String]
    object_contacts: In[KitchenFrame]
    action_menu: In[String]

    async def main(self) -> AsyncIterator[None]:
        # Keep multi-GB SQLite recording strictly off the dedicated real-time
        # control (CPUs 4-5) and DDS body (CPUs 6-7) cores on 8+-core hosts.
        if sys.platform == "linux" and (os.cpu_count() or 0) >= 8:
            pin_worker((0, 1, 2, 3))
            set_worker_nice(5)
        # A full collection in this dedicated recorder can hide several
        # successive commands even while the control process stays healthy.
        with high_rate_worker_gc():
            yield

    def _data_ports(self) -> dict[str, In[Any]]:
        ports = super()._data_ports()
        if not self.config.record_motor_writes:
            ports.pop("motor_write", None)
        if not self.config.record_hand_writes:
            ports.pop("left_motor_write")
            ports.pop("right_motor_write")
        if not self.config.record_lidar_inputs:
            ports.pop("lidar", None)
            ports.pop("lidar_imu", None)
        if not self.config.record_workspace:
            ports.pop("comparison_odom", None)
            ports.pop("workspace_estimate", None)
            ports.pop("workspace_camera_info", None)
        if not (self.config.record_workspace and self.config.record_workspace_images):
            ports.pop("workspace_color", None)
            ports.pop("workspace_depth", None)
        if not self.config.record_kitchen_actions or self.config.record_workspace:
            ports.pop("object_contacts", None)
        if not self.config.record_kitchen_actions:
            ports.pop("action_menu", None)
        return ports

    def _resolve_ts(self, name: str, msg: Any) -> float:
        if isinstance(msg, MotorCommandArray):
            return float(msg.timestamp)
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


def _command_transports(prefix: str, capacity: int) -> dict[tuple[str, type], Transport[Any]]:
    # Same wire keys for control and recording. Only their subscriber queues differ.
    return {
        (f"{prefix}motor_command", MotorCommandArray): ZenohTransport(
            "dimos/g1/motor_command",
            MotorCommandArray,
            queue_capacity=capacity,
            qos=QOS_LATEST_WINS,
        ),
        (f"{prefix}policy_command_record", PolicyCommandRecord): pZenohTransport(
            "dimos/g1/policy_command_record", queue_capacity=capacity, qos=QOS_LATEST_WINS
        ),
    }


def _usb_wrist_cameras() -> MetaBlueprint:
    """Standard camera modules for the G1's two USB wrist cameras.

    Bind by the cameras' USB IDs, with normal module config overrides for other
    hardware. Device numbering can change across reconnects. Extrinsics need calibration;
    standalone image feeds and recordings do not require an invented TF edge.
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
                    "frame_id_prefix": f"{side}_wrist",
                },
            )
            for side, device in (("left", "JR0001"), ("right", "JR0002"))
        )
    ).remappings(
        [
            (f"{side}_wrist", port, f"{side}_wrist_{suffix}")
            for side in ("left", "right")
            for port, suffix in (("color_image", "image"), ("camera_info", "camera_info"))
        ]
    )


Localization = Literal["truth", "pointlio", "workspace", "premap", "packing"]


def _mapping(mounted: str, scene_frame: str, onboard: bool) -> MetaBlueprint:
    """Andrew's live map. Only the LIO branch should register to a saved map."""
    if not onboard:
        return autoconnect(
            RayTracingVoxelMap.blueprint(
                voxel_size=0.08,
                max_range=15.0,
                global_emit_every=50,
                world_frame=scene_frame,
            )
        )
    frame = f"{mounted}/lio"
    # Indoor geometry needs a finer scale than the outdoor navigation preset.
    # Both the saved map and Point-LIO are gravity-aligned.
    indoor = MID360_NAV.model_copy(
        update={
            "max_tilt_deg": 5.0,
            "voxel_coarse": 0.24,
            "voxel_fine": 0.05,
            "icp_dist_factor": 1.3,
            "icp_stages": 3,
            "ransac_iters": 120000,
            "ransac_restarts": 2,
            "threads": 2,
        }
    )
    return autoconnect(
        RayTracingVoxelMap.blueprint(
            voxel_size=0.05,
            max_range=15.0,
            global_emit_every=50,
            world_frame=frame,
        ),
        PremapModule.blueprint(
            world_frame=frame,
            map_frame="map",
            live_cloud="local_map",
            relocalize_once=True,
            min_local_points=10000,
            relocalize=indoor,
        ),
    ).remappings(
        [
            (RayTracingVoxelMap, "lidar", f"{mounted}/lio_lidar"),
            (PremapModule, "lidar", f"{mounted}/lio_lidar"),
        ]
    )


def _head_rgbd(mount: str, *, hz: int = 30) -> Blueprint:
    """Keep the original housing, optical frame and shared renderer. Expose metric depth."""
    camera = SimCameraConfig()
    return SimCameraModule.blueprint(
        attached_to=mount,
        usd=camera.usd,
        tf_frames_local=camera.tf_frames_local,
        sensor=(
            HEAD_RGBD if hz == HEAD_RGBD.hz else replace(HEAD_RGBD, hz=hz, stamp_tolerance=None)
        ),
        renderer_name="main/camerarendermodule",
    )


def _station_camera() -> MetaBlueprint:
    """Fixed RGB-D camera alongside the three views on the G1, in one rendering worker."""
    mount = KitchenLiving.mounts.overhead
    sensor = station_sensor()
    outputs = {
        "color_image": "main/workspace_color",
        "depth_image": "main/workspace_depth",
        "camera_info": "main/workspace_camera_info",
    }
    return on_mount(
        autoconnect(
            SimCameraModule.blueprint(
                attached_to=mount.name,
                sensor=sensor,
                renderer_name="main/camerarendermodule",
            )
        ).remappings([(SimCameraModule, port, channel) for port, channel in outputs.items()]),
        mount,
        shared=set(outputs.values()),
    )


def _workspace_camera() -> MetaBlueprint:
    """A fixed RGB-D unit on this host or the same three streams from another DimOS host."""
    camera = (
        RealSenseCamera.blueprint(
            frame_id="camera_link",
            width=1280,
            height=720,
            fps=30,
            align_depth_to_color=True,
            require_metric_rgbd=True,
        )
        .remappings(
            [
                (RealSenseCamera, "color_image", "workspace_color"),
                (RealSenseCamera, "depth_image", "workspace_depth"),
                (RealSenseCamera, "camera_info", "workspace_camera_info"),
            ]
        )
        .namespace(
            "overhead",
            shared={"workspace_color", "workspace_depth", "workspace_camera_info"},
            share_tf=False,
        )
    )
    return autoconnect(
        ChoiceAtom(
            name="workspace_camera",
            default="stream",
            choices={"stream": autoconnect(), "realsense": camera},
        )
    )


def _robot(
    *,
    simulation: bool,
    policy: str = "sonic",
    scene: type[SimScene] = Office555,
    switching: bool = False,
    manipulation: Literal["drive", "bottle", "full", "skills"] = "drive",
    commissioning: CommissioningMode | None = None,
) -> MetaBlueprint:
    if bool(commissioning) != (not simulation and policy.startswith("holosoma_global_")):
        raise ValueError("Global tracker hardware requires explicit commissioning")
    if switching and (not simulation or policy != "sonic"):
        raise ValueError("Only stationary SONIC to HGPT simulation switching is qualified")
    skills_mode = manipulation == "skills"
    packing = (scene is SurveyedRoom and not skills_mode) or manipulation in ("bottle", "full")
    manipulating = packing or skills_mode
    if manipulating and (policy != "sonic" or switching):
        raise ValueError("The surveyed manipulation tasks use SONIC")
    body = G1Dex1BodySim if simulation else G1Body
    hand = Dex1Sim if simulation else Dex1
    spawn = scene.mounts.main if simulation else None
    mounted = spawn.name if spawn is not None else None
    imu_frame = f"{mounted}/base_link" if mounted else "base_link"
    survey_frame = spawn.frame.partition("/")[0] if spawn is not None else "workspace"
    humanoid_gpt = policy == "humanoid_gpt"
    holosoma = policy.startswith("holosoma_")
    kitchen_actions = simulation and scene is KitchenLiving and policy == "holosoma_global_mocap"
    coordinator = G1Dex1MotorCoordinator if holosoma or manipulating else G1MotorCoordinator
    declaration = G1WholeBodyConnectionConfig(imu_frame=imu_frame)
    declaration.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    coordinated_hands = holosoma or manipulating

    def hand_devices(calibration: bool) -> list[Blueprint]:
        hands = []
        for side in ("left", "right"):
            mount = getattr(body.mounts, f"{side}_hand")
            hands.append(
                on_mount(
                    hand.blueprint(
                        side=side,
                        record_motor_writes=calibration,
                        source=f"{side}_dex1",
                        attached_to=mount.name,
                        feedback_only=commissioning in ("shadow", "supported_stand"),
                    ).remappings(
                        [
                            (
                                hand,
                                "gripper_command",
                                f"{side}_unused_direct_gripper_command"
                                if coordinated_hands
                                else f"{side}_gripper_command",
                            ),
                            *(
                                [(hand, "position_command", f"{side}_dex1_position_command")]
                                if coordinated_hands
                                else []
                            ),
                            (hand, "motor_write", f"{side}_motor_write"),
                            (hand, "motor_state", f"{side}_motor_state"),
                            (hand, "joint_state", f"{side}_joint_state"),
                        ]
                    ),
                    mount,
                    shared={
                        f"{side}_dex1_position_command"
                        if coordinated_hands
                        else f"{side}_gripper_command",
                        f"{side}_motor_state",
                        f"{side}_motor_write",
                        f"{side}_joint_state",
                    },
                )
            )
        return hands

    hand_declarations = []
    for side in ("left", "right"):
        if coordinated_hands:
            declared_hand = Dex1Config(side=side, source=f"{side}_dex1")
            hand_declarations.append(
                ConnectionConfig(
                    **declared_hand.model_dump(include=set(ConnectionConfig.model_fields))
                )
            )

    def sensors(source: Localization) -> MetaBlueprint:
        rgbd = source in ("premap", "packing") or skills_mode
        if simulation:
            wrist = wrist_camera_config()
        return (
            autoconnect(
                CameraRenderModule.blueprint(
                    renderer=MujocoRenderer,
                    cameras=(
                        "camera/simcameramodule" if rgbd else "camera/simcamera",
                        "left_wrist_camera/simcamera",
                        "right_wrist_camera/simcamera",
                    )
                    + (("/overhead/simcameramodule",) if source == "workspace" else ()),
                ),
                on_mount(
                    _head_rgbd(body.mounts.camera.name, hz=10 if skills_mode else 30)
                    if rgbd
                    else SimCamera.blueprint(
                        attached_to=body.mounts.camera.name, shared_renderer=True
                    ),
                    body.mounts.camera,
                    shared={"color_image", "camera_info"} | ({"depth_image"} if rgbd else set()),
                ),
                *(
                    on_mount(
                        SimCamera.blueprint(
                            attached_to=getattr(body.mounts, f"{side}_wrist_camera").name,
                            usd=wrist.usd,
                            mass_kg=wrist.mass_kg,
                            size_m=wrist.size_m,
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
            )
            if simulation
            else autoconnect(
                RealSenseCamera.blueprint(
                    frame_id="camera", align_depth_to_color=True, require_metric_rgbd=rgbd
                ).remappings([(RealSenseCamera, "imu", "head_camera_imu")]),
                ChoiceAtom(
                    name="wrist_cameras",
                    choices={"off": autoconnect(), "usb": _usb_wrist_cameras()},
                    default="usb",
                ),
            )
        )

    onboard_drive = commissioning == "operator" or (manipulating and not simulation)

    def recording(source: Localization, *, calibration: bool = False) -> MetaBlueprint:
        workspace = source in ("workspace", "premap", "packing")
        # In onboard mode the primary RGB and intrinsics are already recorded.
        # Save head depth on the same optional metric depth stream as the rig.
        remaps = [(G1SonicRecorder, "lidar_imu", "lidar/imu")]
        inline = (
            ["motor_command", "policy_command_record"]
            if manipulating or onboard_drive or calibration
            else []
        )
        if onboard_drive:
            inline.extend(("odom", "cmd_vel"))
        remaps.extend((G1SonicRecorder, port, f"recording/{port}") for port in inline)
        if calibration:
            inline.extend(["motor_write", "joint_state", "imu"])
            for side in ("left", "right"):
                inline.extend(
                    [
                        f"{side}_motor_write",
                        f"{side}_motor_state",
                        f"{side}_joint_state",
                        f"{side}_dex1_position_command"
                        if coordinated_hands
                        else f"{side}_gripper_command",
                    ]
                )
        elif commissioning == "operator":
            inline.append("motor_write")
        if onboard_drive and not calibration:
            inline.extend(["joint_state", "imu"])
        if source in ("premap", "packing"):
            remaps.append((G1SonicRecorder, "workspace_depth", "depth_image"))
        return autoconnect(
            EpisodeMonitorModule.blueprint(
                task="G1 SONIC / HGPT simulation comparison"
                if switching
                else f"G1 {policy} teleoperation",
                button_map={"toggle": "A", "discard": "Y"},
                reserved_button_chords=[["A", "B", "X", "Y"], ["A", "X"]],
            ),
            G1SonicRecorder.blueprint(
                record_tf=True,
                inline_streams=inline,
                record_motor_writes=calibration or commissioning == "operator",
                record_hand_writes=calibration,
                record_workspace_images=calibration and workspace,
                record_kitchen_actions=kitchen_actions or manipulating,
                record_workspace=workspace,
                stream_remapping={"object_contacts": "simulator_object_contacts"},
                poseless_streams=[
                    "color_image",
                    "left_wrist_image",
                    "right_wrist_image",
                    "camera_info",
                    "left_wrist_camera_info",
                    "right_wrist_camera_info",
                    "joint_state",
                    "imu",
                    "cmd_vel",
                    "odom",
                    "estimated_odom",
                    "comparison_odom",
                    "workspace_estimate",
                    "workspace_color",
                    "workspace_depth",
                    "workspace_camera_info",
                    "lio_sensor_odometry",
                    "lidar",
                    "lidar_imu",
                    "position_command",
                    "motor_command",
                    "policy_command_record",
                    "motor_write",
                    "support_state",
                    "left_cartesian_command",
                    "right_cartesian_command",
                    "head_pose",
                    "left_gripper_command",
                    "right_gripper_command",
                    "left_dex1_position_command",
                    "right_dex1_position_command",
                    "teleop_buttons",
                    "left_motor_write",
                    "right_motor_write",
                    "left_motor_state",
                    "right_motor_state",
                    "left_joint_state",
                    "right_joint_state",
                    "status",
                    "action_menu",
                    "object_contacts",
                ],
                stream_codecs={
                    **(
                        {"left_wrist_image": "lz4+lcm", "right_wrist_image": "lz4+lcm"}
                        if calibration
                        else {}
                    ),
                    "status": "json",
                    "action_menu": "json",
                    "lidar": "lcm",
                    "workspace_color": "lz4+lcm",
                    "workspace_depth": "lz4+lcm",
                },
            ),
        ).remappings(remaps)

    def control(*, source: Localization, learned_global: bool = False) -> MetaBlueprint:
        # Only the standalone simulation comparison takes a truth pose.
        estimated_root = source == "pointlio" and simulation
        local_lio = source == "pointlio" and not simulation
        learned = holosoma and (
            local_lio or (simulation and (policy == "holosoma_local" or learned_global))
        )
        if holosoma:
            task = holosoma_task(
                policy=policy,
                simulation=simulation,
                commissioning=commissioning,
                source=source,
                learned=learned,
                survey_frame=survey_frame,
                odom_frame=f"{mounted}/{G1_ODOM_FRAME}",
                imu_frame=imu_frame,
                interactive_kitchen=kitchen_actions and not estimated_root,
            )
        elif humanoid_gpt:
            task = humanoid_gpt_task(simulation=simulation)
        else:
            task = sonic_task(simulation=simulation, coordinated_hands=manipulating)
        return autoconnect(
            *(
                [ContextualSkills.blueprint(), G1SkillModule.blueprint()]
                if skills_mode
                else [
                    ContextualSkills.blueprint(),
                    G1PackingSkills.blueprint(bottle_only=manipulation == "bottle"),
                    PickupWorker.blueprint(),
                ]
                if packing
                else [ContextualSkills.blueprint()]
                if kitchen_actions and not estimated_root
                else []
            ),
            *([SonicPlanner.blueprint(cpu_simulation=simulation)] if learned else []),
            coordinator.blueprint(
                instance_name="ControlCoordinator",
                tick_rate=50.0,
                **(
                    {"control_cpu": (4, 5)}
                    if not simulation and sys.platform == "linux" and (os.cpu_count() or 0) >= 8
                    else {}
                ),
                # Simulation and Holosoma operator commissioning advance on
                # matched feedback pairs. Real SONIC runs on TickLoop's own
                # 50 Hz clock so Zenoh LATEST_WINS drops during ONNX inference
                # cannot starve the loop below 50 Hz or trip the 100 ms deadman.
                feedback_clock=(
                    "g1"
                    if (simulation and (onboard_drive or manipulating))
                    or commissioning == "operator"
                    else None
                ),
                feedback_decimation=(
                    2
                    if (simulation and skills_mode) or commissioning == "operator"
                    else 10
                    if simulation and manipulating
                    else 1
                ),
                reading_timeout_s=(
                    _SIMULATION_READING_TIMEOUT_SECONDS if simulation else COMMAND_TIMEOUT_SECONDS
                ),
                standby_tasks=[humanoid_gpt_standby()] if switching else [],
                connections=[
                    ConnectionConfig(
                        **declaration.model_dump(include=set(ConnectionConfig.model_fields))
                    ),
                    *hand_declarations,
                ],
                tasks=[task],
            ),
        ).remappings(
            [
                (
                    coordinator,
                    "g1_odom",
                    "estimated_odom" if estimated_root else "odom",
                ),
                *(
                    [(ContextualSkills, "_provider", G1SkillModule)]
                    if skills_mode
                    else [(ContextualSkills, "_provider", G1PackingSkills)]
                    if packing
                    else []
                ),
                (coordinator, "left_dex1_joint_state", "left_joint_state"),
                (coordinator, "right_dex1_joint_state", "right_joint_state"),
            ]
            if coordinated_hands
            else []
        )

    prefix = f"{mounted}/" if mounted else ""

    def with_control(
        *localization_modules: Blueprint | MetaBlueprint,
        source: Localization = "truth",
    ) -> MetaBlueprint:
        # Select a reference generator without changing the tracker, actuator
        # owner or input wiring.
        estimated_root = source == "pointlio"
        onboard = source == "premap"
        workspace = source in ("premap", "workspace", "packing")
        controller = control(source=source)
        if simulation and policy.startswith("holosoma_global_") and not manipulating:
            controller = autoconnect(
                ChoiceAtom(
                    name="locomotion",
                    default="procedural",
                    choices={
                        "procedural": controller,
                        "sonic": control(learned_global=True, source=source),
                    },
                )
            )
        gains: dict[str, tuple[float, ...] | None] = {}
        if holosoma and simulation:
            gains = {"kp": None, "kd": None}
        elif not holosoma:
            gains = {
                "kp": tuple(TRACK_KP if humanoid_gpt else SONIC_KP),
                "kd": tuple(TRACK_KD if humanoid_gpt else SONIC_KD),
            }

        def devices(calibration: bool = False) -> MetaBlueprint:
            body_module = body.blueprint(
                attached_to=mounted,
                record_motor_writes=calibration,
                **(
                    {"torso_marker": PrintedTag(**BODY_TAG.model_dump(), size_m=TAG_SIZE_M)}
                    if simulation and source == "workspace"
                    else {}
                ),
                **gains,
                **({"plant": "model15"} if simulation and (holosoma or switching) else {}),
                **({"contact_rate_hz": 50.0} if switching else {}),
                **({"joint_commands": declaration.joint_commands} if not simulation else {}),
                **(
                    {
                        "network_interface": "eth0",
                        "measured_odometry": manipulating,
                        # Use the same 100 Hz feedback as the other onboard policies
                        # (2 samples/control tick, 4/scan). Survey capture needs the
                        # full 2 ms grid. Both retain the 500 Hz DDS command pump.
                        "feedback_rate_hz": 500.0
                        if commissioning and not estimated_root
                        else 100.0,
                        "release_sport_mode": commissioning in (None, "operator"),
                        "commissioning": commissioning,
                        **(
                            {"feedback_cpu": 6, "writer_cpu": 7}
                            if sys.platform == "linux" and (os.cpu_count() or 0) >= 8
                            else {}
                        ),
                    }
                    if not simulation
                    else {}
                ),
            )
            if workspace and simulation:
                # Reserve the comparison stream for observation and recording.
                body_module = body_module.remappings([(body, "odom", "comparison_odom")])
            return autoconnect(body_module, *hand_devices(calibration))

        standard = devices()
        modes = {"on": autoconnect(standard, recording(source)), "off": standard}
        if policy == "sonic" and not switching:
            modes["calibration"] = autoconnect(devices(True), recording(source, calibration=True))

        odometry = []
        if workspace:
            odometry.append(
                OdomTf.blueprint(
                    tf_frames_global={
                        "odom": "workspace" if packing else "map" if onboard else survey_frame
                    },
                    tf_frames_local={"body": "base_link"},
                )
            )
        elif simulation:
            odometry.append(OdomTf.blueprint(**G1_ODOM_TF))
        elif estimated_root:
            odometry.append(
                OdomTf.blueprint(
                    tf_frames_global={"odom": "odom"}, tf_frames_local={"body": "base_link"}
                )
            )
        robot = autoconnect(
            ChoiceAtom(name="recording", choices=modes, default="on"),
            sensors(source),
            *odometry,
            controller,
            *localization_modules,
            HumanoidWebXRTeleopModule.blueprint(
                input_timeout_s=0.15,
                policy=policy,
                policy_switching="stationary_hgpt" if switching else "off",
            ),
        ).remappings(
            [
                (coordinator, "g1_motor_command", "motor_command"),
                (
                    coordinator,
                    "g1_joint_state",
                    "control/joint_state" if onboard_drive else "joint_state",
                ),
                (coordinator, "g1_imu", "control/imu" if onboard_drive else "imu"),
                (coordinator, "g1_support_state", "support_state"),
                (coordinator, "twist_command", "cmd_vel"),
                (HumanoidWebXRTeleopModule, "tele_cmd_vel", "cmd_vel"),
                (HumanoidWebXRTeleopModule, "left_controller_output", "left_cartesian_command"),
                (HumanoidWebXRTeleopModule, "right_controller_output", "right_cartesian_command"),
            ]
        )
        if simulation:
            assert spawn is not None
            robot = autoconnect(
                scene.blueprint(
                    **({"contact_profile": "logistics"} if manipulating else {}),
                    object_pose_rate_hz=25
                    if manipulating or (kitchen_actions and not workspace)
                    else 0,
                    **(
                        {
                            "main_spawn": "tote_approach",
                            "table_fixture": REHEARSAL,
                            "retain_room": onboard,
                            "load_markers": () if onboard else "kit",
                        }
                        if workspace and not manipulating
                        else {}
                    ),
                ),
                # In this authored scene t* covers the totes and tins. The surveyed
                # table retains one tote, so the selector still resolves there.
                SimModule.blueprint(
                    backend=MujocoBackend,
                    observation_hz=100 if skills_mode else 500,
                    object_contact_rates={"t*": 50.0} if kitchen_actions and not workspace else {},
                ),
                *(
                    []
                    if manipulating
                    else [_mapping(spawn.name, spawn.frame.partition("/")[0], onboard)]
                ),
                *([_station_camera()] if source == "workspace" else []),
                on_mount(
                    robot,
                    spawn,
                    shared={
                        "odom",
                        "color_image",
                        *({"depth_image"} if onboard or manipulating else set()),
                        "camera_info",
                        *({"lidar"} if not skills_mode else set()),
                        "cmd_vel",
                        "object_contacts",
                    },
                ),
            )
        # Keep bracketing samples for estimated roots and for recording.
        # Onboard control reads the latest fused attitude on its own subscription.
        imu = ZenohTransport[Imu](
            "dimos/g1/imu",
            Imu,
            queue_capacity=16 if estimated_root or workspace or manipulating else 1,
            qos=QOS_LATEST_WINS,
        )
        return robot.transports({(f"{prefix}imu", Imu): imu})

    def lidar(rate_hz: float) -> Blueprint:
        return on_mount(
            LivoxSim.blueprint(attached_to=body.mounts.lidar.name, rate_hz=rate_hz),
            body.mounts.lidar,
            shared={"lidar"},
        )

    if packing:
        # Survey registration consumes raw scans in the torso-mounted lidar frame.
        # Keep the lidar IMU separate from the pelvis IMU used by the controller.
        scanner = (
            lidar(25)
            if simulation
            else Mid360.blueprint(
                frame_id=body.mounts.lidar.name,
                host_ip=G1.lidar_host_ip,
                lidar_ip=G1.lidar_ip,
                frequency=25,
            ).remappings([(Mid360, "imu", "lidar/imu")])
        )
        robot = with_control(
            scanner,
            G1PackingSensors.blueprint(
                simulation=simulation,
                optical_frame=f"{mounted}/camera/camera_optical"
                if simulation
                else "camera_color_optical_frame",
            ),
            source="packing",
        )
    elif skills_mode:
        robot = with_control(source="truth")
    elif simulation:

        def localization(*, premap: bool = False) -> MetaBlueprint:
            return autoconnect(
                PointLio.blueprint(
                    frame_id="lio",
                    sensor_frame_id="lio_imu",
                    scan_rate=20,
                    # Indoor root tracking needs finer geometry than the default
                    # mapping preset; qualify accuracy and delivery age together.
                    filter_size_surf=0.1,
                    filter_size_map=0.2,
                    # Simulated Livox points all share one time. For such dense
                    # updates pointlio-core 22a5403 multiplies the information
                    # matrix by this value (sparse updates use it as variance).
                    # Calibrated by replay on indoor sim scans only.
                    lidar_meas_cov=100.0,
                ),
                G1Lio.blueprint(
                    mount_source="simulated_usd",
                    sensor_frame=f"{mounted}/lio_imu",
                    odometry_frame=f"{mounted}/lio",
                    pelvis_frame=imu_frame,
                    alignment_source="premap" if premap else "simulator_truth_once",
                    world_frame="map" if premap else f"{mounted}/{G1_ODOM_FRAME}",
                ),
            ).remappings(
                [
                    (PointLio, "lidar_raw", "lidar"),
                    (PointLio, "imu_raw", "lidar/imu"),
                    (PointLio, "lidar", "lio_lidar"),
                    (PointLio, "odometry", "lio_sensor_odometry"),
                    (G1Lio, "lidar_odometry", "lio_sensor_odometry"),
                    *([] if premap else [(G1Lio, "initial_world_odometry", "odom")]),
                    (G1Lio, "pelvis_odometry", "odom" if premap else "estimated_odom"),
                ]
            )

        sources = {
            "truth": with_control(lidar(10)),
            # Same total Livox point rate, assembled into shorter scans so
            # localization has margin inside the unchanged root deadline.
            "pointlio_validation": with_control(lidar(20), localization()),
        }
        if policy.startswith("holosoma_global_"):
            sources["pointlio"] = with_control(lidar(20), localization(), source="pointlio")
        if kitchen_actions:
            sources["premap"] = with_control(
                lidar(20),
                localization(premap=True),
                OnboardWorkspace.blueprint(
                    simulation=True,
                    table_fixture=REHEARSAL,
                    world_frame="map",
                    pelvis_frame=imu_frame,
                    optical_frame=f"{mounted}/camera/camera_optical",
                ),
                source="premap",
            )
            sources["workspace"] = with_control(
                lidar(10),
                WorkspaceLocalizer.blueprint(
                    simulation=True,
                    pelvis_frame=imu_frame,
                    table_fixture=REHEARSAL,
                    world_frame=survey_frame,
                ),
                source="workspace",
            )
        robot = autoconnect(
            ChoiceAtom(
                name="localization",
                default="workspace" if kitchen_actions else "truth",
                choices=sources,
            )
        )
    elif commissioning and policy == "holosoma_global_mocap":
        robot = with_control(
            _workspace_camera(),
            WorkspaceLocalizer.blueprint(
                simulation=False,
                pelvis_frame=imu_frame,
                allow_unregistered_capture=commissioning == "shadow",
            ),
            source="workspace",
        )
    elif commissioning:
        scan_hz = 25
        robot = with_control(
            mid360_for_pointlio(
                frame_id="lio_imu",
                host_ip=G1.lidar_host_ip,
                lidar_ip=G1.lidar_ip,
                frequency=scan_hz,
            ),
            PointLio.blueprint(
                scan_rate=scan_hz, odom_freq=50.0, sensor_frame_id="lio_imu"
            ).remappings([(PointLio, "odometry", "lio_sensor_odometry")]),
            RayTracingVoxelMap.blueprint(voxel_size=0.05),
            G1Lio.blueprint(
                mount_source="g1_usd",
                # Require measured encoders bracketing the fix within one scan.
                # This never advances the timestamp or allows extrapolation.
                maximum_joint_gap=1.0 / scan_hz,
                sensor_frame="lio_imu",
                odometry_frame="odom",
                pelvis_frame=imu_frame,
            ).remappings(
                [
                    (G1Lio, "lidar_odometry", "lio_sensor_odometry"),
                    (G1Lio, "pelvis_odometry", "odom"),
                ]
            ),
            source="pointlio",
        )
    else:
        robot = with_control()
    return robot.transports(
        {
            ("cmd_vel", Twist): _latest("cmd_vel", Twist),
            (f"{prefix}joint_command", JointState): _latest("g1/arm_reference", JointState),
            (f"{prefix}position_command", JointState): _latest("g1/position_command", JointState),
            (f"{prefix}motor_preview", MotorCommandArray): _latest(
                "g1/motor_preview", MotorCommandArray
            ),
            **_command_transports(prefix, 1),
            # Absorb short recording stalls without ever queuing stale drives for the body.
            **_command_transports(f"{prefix}recording/", 16),
            (f"{prefix}motor_write", G1MotorWrite): pZenohTransport(
                "dimos/g1/motor_write", queue_capacity=16, qos=QOS_LATEST_WINS
            ),
            **{
                (f"{prefix}{side}_motor_write", MotorCommandArray): ZenohTransport(
                    f"dimos/g1/{side}_motor_write",
                    MotorCommandArray,
                    queue_capacity=16,
                    qos=QOS_LATEST_WINS,
                )
                for side in ("left", "right")
            },
            # Use the same feedback wire keys. Control wants the latest LowState,
            # while G1Lio needs the bounding encoder pair and recording needs bursts.
            **(
                {
                    ("control/joint_state", JointState): _latest("g1/joints", JointState),
                    ("control/imu", Imu): _latest("g1/imu", Imu),
                    ("recording/odom", Odometry): ZenohTransport(
                        "dimos/odom", Odometry, queue_capacity=16
                    ),
                    ("recording/cmd_vel", Twist): ZenohTransport(
                        "dimos/cmd_vel", Twist, queue_capacity=16, qos=QOS_LATEST_WINS
                    ),
                }
                if onboard_drive
                else {}
            ),
            (f"{prefix}joint_state", JointState): ZenohTransport(
                "dimos/g1/joints",
                JointState,
                queue_capacity=16 if commissioning or manipulating else 1,
                qos=QOS_LATEST_WINS,
            ),
            (f"{prefix}comparison_odom", Odometry): _latest("g1/comparison_odom", Odometry),
            **{
                (f"{prefix}{port}", message): pZenohTransport(
                    ZenohTopic(f"dimos/g1/{port}", queue_capacity=1, qos=QOS_LATEST_WINS)
                )
                for port, message in (
                    ("body_state", BodyState),
                    ("body_target", BodyTarget),
                    ("pickup_camera", PickupCameraInfo),
                    ("pickup_request", PickupRequest),
                    ("pickup_response", PickupResponse),
                )
            },
            (f"{prefix}packing_capture", String): _latest("g1/packing_capture", String),
            (f"{prefix}packing_view", PackingView): pZenohTransport(
                ZenohTopic("dimos/g1/packing_view", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}workspace_estimate", WorkspaceEstimate): pZenohTransport(
                ZenohTopic("dimos/g1/workspace_estimate", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}workspace_color", Image): _latest("g1/workspace_color", Image),
            (f"{prefix}workspace_depth", Image): _latest("g1/workspace_depth", Image),
            (f"{prefix}workspace_camera_info", CameraInfo): _latest(
                "g1/workspace_camera_info", CameraInfo
            ),
            ("object_contacts", KitchenFrame): pZenohTransport(
                ZenohTopic("dimos/scene/object_contacts", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}support_state", G1SupportState): pZenohTransport(
                ZenohTopic("dimos/g1/support", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}body_tracking", BodyTrackingSnapshot): pZenohTransport(
                ZenohTopic("dimos/g1/body_tracking", queue_capacity=1, qos=QOS_LATEST_WINS)
            ),
            (f"{prefix}teleop_buttons", Buttons): _latest("g1/teleop_buttons", Buttons),
        }
    )


def _require_zenoh() -> str | None:
    return (
        None
        if global_config.transport == "zenoh"
        else "G1 whole-body control requires --transport zenoh"
    )


def _hardware_tracker(policy: str) -> MetaBlueprint:
    active: CommissioningMode = (
        "operator" if policy == "holosoma_global_superodom" else "supported_stand"
    )
    return autoconnect(
        ChoiceAtom(
            name="commissioning",
            default="shadow",
            choices={
                "shadow": _robot(simulation=False, policy=policy, commissioning="shadow"),
                active: _robot(simulation=False, policy=policy, commissioning=active),
            },
        )
    )


def _sonic(*, simulation: bool, scene: type[SimScene]) -> MetaBlueprint:
    if simulation and scene is not SurveyedRoom:
        return autoconnect(
            ChoiceAtom(
                name="switching",
                default="off",
                choices={
                    "off": _robot(simulation=True, scene=scene),
                    "stationary_hgpt": _robot(simulation=True, scene=scene, switching=True),
                },
            )
        )
    default = "full" if simulation else "drive"
    return autoconnect(
        ChoiceAtom(
            name="manipulation",
            default=default,
            choices={
                **({} if simulation else {"drive": _robot(simulation=False)}),
                "bottle": _robot(simulation=simulation, scene=scene, manipulation="bottle"),
                "full": _robot(simulation=simulation, scene=scene, manipulation="full"),
                "skills": _robot(simulation=simulation, scene=scene, manipulation="skills"),
            },
        )
    )


def _policy(*, simulation: bool, scene: type[SimScene] = Office555) -> MetaBlueprint:
    choices = {"sonic": _sonic(simulation=simulation, scene=scene)}
    if scene is not SurveyedRoom:
        choices["humanoid_gpt"] = _robot(simulation=simulation, policy="humanoid_gpt", scene=scene)
        if simulation:
            choices["holosoma_local"] = _robot(
                simulation=True, policy="holosoma_local", scene=scene
            )
        for policy in ("holosoma_global_mocap", "holosoma_global_superodom"):
            choices[policy] = (
                _robot(simulation=True, policy=policy, scene=scene)
                if simulation
                else _hardware_tracker(policy)
            )
    return autoconnect(ChoiceAtom(name="policy", default="sonic", choices=choices))


unitree_g1_sonic_wbc = (
    autoconnect(
        ChoiceAtom(
            name="backend",
            choices={
                "real": _policy(simulation=False),
                "mujoco": autoconnect(
                    ChoiceAtom(
                        name="scene",
                        choices={
                            name: _policy(simulation=True, scene=scene)
                            for name, scene in (
                                ("office_555", Office555),
                                ("kitchen_living", KitchenLiving),
                                ("packing", SurveyedRoom),
                            )
                        },
                        default="office_555",
                    )
                ),
            },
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
