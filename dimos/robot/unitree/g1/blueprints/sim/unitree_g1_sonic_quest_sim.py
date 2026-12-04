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

"""SONIC, Quest controller teleop and Dex1 collection on Jeff's sim2 world."""

from datetime import datetime
from typing import Any

from dimos.constants import STATE_DIR
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import SONIC_KD, SONIC_KP
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.stream import In
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.memory.module import Recorder
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.robot.unitree.g1.body_sim import G1_ODOM_TF
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.sonic_coordinator import G1SonicCoordinator
from dimos.sim2.camera import SimCamera
from dimos.sim2.mujoco.sim import MujocoSim
from dimos.sim2.odom_tf import OdomTf
from dimos.sim2.sim import on_mount
from dimos.simulation.scenes.office_555.room import Office555
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.extensions import VideoArmTeleopModule


class G1SonicRecorder(Recorder):
    """Record policy output, operator intent and measured body/hand feedback."""

    dedicated_worker = True
    color_image: In[Image]
    joint_state: In[JointState]
    position_command: In[JointState]
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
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


_declaration = G1WholeBodyConnectionConfig(
    kp=tuple(SONIC_KP), kd=tuple(SONIC_KD), imu_frame=f"{Office555.mounts.main.name}/base_link"
)
_hand_blueprints = []
for _side in ("left", "right"):
    _mount = getattr(G1Dex1BodySim.mounts, f"{_side}_hand")
    _hand_blueprints.append(
        on_mount(
            Dex1Sim.blueprint(
                side=_side, source=f"{_side}_dex1", attached_to=_mount.name
            ).remappings(
                [
                    (Dex1Sim, "gripper_command", f"{_side}_gripper_command"),
                    (Dex1Sim, "motor_state", f"{_side}_motor_state"),
                    (Dex1Sim, "joint_state", f"{_side}_joint_state"),
                ]
            ),
            _mount,
            shared={f"{_side}_gripper_command", f"{_side}_motor_state", f"{_side}_joint_state"},
        )
    )

unitree_g1_sonic_quest_sim = autoconnect(
    Office555.blueprint(),
    MujocoSim.blueprint(),
    on_mount(
        autoconnect(
            G1Dex1BodySim.blueprint(
                attached_to=Office555.mounts.main.name, kp=tuple(SONIC_KP), kd=tuple(SONIC_KD)
            ),
            OdomTf.blueprint(**G1_ODOM_TF),
            G1SonicCoordinator.blueprint(
                instance_name="ControlCoordinator",
                tick_rate=50.0,
                reading_timeout_s=0.1,
                connections=[
                    ConnectionConfig(
                        **_declaration.model_dump(include=set(ConnectionConfig.model_fields))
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
                            "simulation": True,
                            "cpu_simulation": True,
                            "tick_rate": 50.0,
                            "auto_arm": True,
                            "auto_dry_run": False,
                            "default_ramp_seconds": 0.0,
                            "controller_teleop_enabled": True,
                        },
                    )
                ],
            ),
            VideoArmTeleopModule.blueprint(),
            on_mount(
                SimCamera.blueprint(attached_to=G1Dex1BodySim.mounts.camera.name),
                G1Dex1BodySim.mounts.camera,
                shared={"color_image", "camera_info"},
            ),
            *_hand_blueprints,
            EpisodeMonitorModule.blueprint(
                task="Quest upper-body teleoperation with SONIC and Dex1"
            ),
            G1SonicRecorder.blueprint(
                db_path=str(
                    STATE_DIR / "recordings" / f"session_g1_sonic_{datetime.now():%Y%m%d_%H%M%S}.db"
                ),
                record_tf=False,
                poseless_streams=[
                    "color_image",
                    "joint_state",
                    "position_command",
                    "left_cartesian_command",
                    "right_cartesian_command",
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
        ).remappings(
            [
                (G1SonicCoordinator, "g1_position_command", "position_command"),
                (G1SonicCoordinator, "twist_command", "cmd_vel"),
                (G1SonicCoordinator, "g1_joint_state", "joint_state"),
                (G1SonicCoordinator, "g1_imu", "imu"),
                (VideoArmTeleopModule, "left_controller_output", "left_cartesian_command"),
                (VideoArmTeleopModule, "right_controller_output", "right_cartesian_command"),
            ]
        ),
        Office555.mounts.main,
        shared={"odom", "color_image", "camera_info", "cmd_vel"},
    ),
).global_config(robot_model="unitree_g1")
