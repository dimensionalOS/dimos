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

"""UFACTORY's xArm 6 and xArm 7, each with the xArm Gripper, as hardware modules driven by a Rust process over the arm's own TCP protocol. Joint targets (rad) come in on ``position_command`` and joint speeds (rad/s) on ``velocity_command``; the gripper is its USD joint ``drive_joint`` (0 rad open, 0.85 rad closed). ``joint_state`` goes out at ``read_hz``, the gripper in a message of its own. Joints are named beside ``link_base``'s frame id, e.g. ``arm/joint1`` under the namespace ``arm``. Once the arm reports an error, or is stopped from outside dimos (xArm Studio, its stop button), it takes no command until a true arrives on ``clear_errors``."""

from __future__ import annotations

from pathlib import Path

from pydantic import Field

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModuleConfig, native_hardware_module
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.robot.assets.model import UsdModel

_ASSETS = Path(__file__).parent / "assets"


class XArmConfig(NativeModuleConfig, HardwareModuleConfig):
    source_dir: str | None = "dimos/robot/xarm/rust"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True
    # The frame the joint names sit beside: joint1 is named beside link_base's frame id.
    tf_frames_local: dict[str, str] = Field(default_factory=lambda: {"link_base": "xarm/link_base"})
    # The arm's controller.
    ip: str
    connect_timeout_s: float = 5.0
    read_hz: float = 100.0
    gripper_read_hz: float = 10.0
    # Joint targets are refused once the latest joint reading is older than this: ten missed readings.
    reading_max_age_s: float = 0.1
    # How far a joint target may be from where the joint is, in seconds at max_joint_speed.
    jump_limit_s: float = 0.1
    # The arm joints' top speed (rad/s): every arm joint's velocity limit in UFACTORY's URDF.
    max_joint_speed: float = 3.14
    # How long the arm keeps a joint speed without a newer one before it stops by itself.
    velocity_hold_s: float = 0.2


class XArm6Config(XArmConfig):
    executable: str = "result/bin/xarm6_native"
    usd: UsdModel = UsdModel.from_file(_ASSETS / "xarm6.usda")


class XArm7Config(XArmConfig):
    executable: str = "result/bin/xarm7_native"
    usd: UsdModel = UsdModel.from_file(_ASSETS / "xarm7.usda")


class _XArm(NativeModule):
    position_command: In[JointState]
    velocity_command: In[JointState]
    clear_errors: In[Bool]
    joint_state: Out[JointState]


@native_hardware_module
class XArm6(_XArm):
    config: XArm6Config


@native_hardware_module
class XArm7(_XArm):
    config: XArm7Config
