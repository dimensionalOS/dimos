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

"""The G1's Rust modules (dimos/robot/unitree/g1/rust): its walking controller, or its joints, over DDS."""

from __future__ import annotations

from pydantic import Field

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.String import String

# Unitree's G1 low-level example gains (unitree_sdk2 example/g1/low_level/g1_ankle_swing_example.cpp), in motor order.
_LEG_KP = [60.0, 60.0, 60.0, 100.0, 40.0, 40.0]
_LEG_KD = [1.0, 1.0, 1.0, 2.0, 1.0, 1.0]
_ARM_KP = [40.0] * 7
_ARM_KD = [1.0] * 7
UNITREE_KP = [*_LEG_KP, *_LEG_KP, 60.0, 40.0, 40.0, *_ARM_KP, *_ARM_KP]
UNITREE_KD = [*_LEG_KD, *_LEG_KD, 1.0, 1.0, 1.0, *_ARM_KD, *_ARM_KD]


class G1HighLevelConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/robot/unitree/g1/rust"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True
    domain_id: int = Field(default=0, ge=0, le=232)
    # Unitree's example retries the motion switcher every 5 s.
    switch_recheck_s: float = Field(default=5.0, gt=0.0)
    # The pelvis's frame in assets/g1.usda.
    imu_frame_id: str = "G1/pelvis"
    executable: str = "result/bin/g1_high_level"
    motion_mode: str = "ai"
    # Unitree's SetVelocity default duration: the robot stops this long after the last cmd_vel.
    command_timeout_s: float = Field(default=1.0, gt=0.0)


class G1HighLevel(NativeModule):
    """Unitree's walking controller: cmd_vel walks, fsm_command (damp, start, walk, sit, ...) switches state."""

    config: G1HighLevelConfig

    cmd_vel: In[Twist]
    fsm_command: In[String]
    fsm_id: Out[Int32]
    joint_state: Out[JointState]
    pelvis_imu: Out[Imu]


class G1JointsConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/robot/unitree/g1/rust"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True
    domain_id: int = Field(default=0, ge=0, le=232)
    # Unitree's example retries the motion switcher every 5 s.
    switch_recheck_s: float = Field(default=5.0, gt=0.0)
    # The pelvis's frame in assets/g1.usda.
    imu_frame_id: str = "G1/pelvis"
    executable: str = "result/bin/g1_joints"
    kp: list[float] = Field(default_factory=lambda: list(UNITREE_KP))
    kd: list[float] = Field(default_factory=lambda: list(UNITREE_KD))
    # Every joint's damping once joint_command goes stale (Unitree's example gives most joints kd 1.0).
    damping_kd: float = Field(default=1.0, ge=0.0)
    # How long a joint_command holds before the joints only damp; a source publishing slower than 10 Hz needs more.
    command_timeout_s: float = Field(default=0.1, gt=0.0)


class G1Joints(NativeModule):
    """The 29 joints on rt/lowcmd once the vendor controller is released; damps when joint_command stops."""

    config: G1JointsConfig

    joint_command: In[JointState]
    joint_state: Out[JointState]
    pelvis_imu: Out[Imu]
