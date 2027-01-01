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

from __future__ import annotations

from dimos.control.coordinator import ControlCoordinator
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32


class R1ProCoordinator(ControlCoordinator):
    """The R1 Pro driven through ``R1ProConnection``, robot name "r1pro".

    ``r1pro_position_command`` carries the 18 upper-body joints' targets and
    ``r1pro_velocity_command`` the native body forward/lateral/turn velocities;
    ``r1pro_joint_state`` is the joint
    feedback and ``r1pro_imu`` the chassis IMU (the torso IMU stays on the
    bus, as before).
    """

    r1pro_position_command: Out[JointState]
    r1pro_velocity_command: Out[JointState]
    r1pro_joint_state: In[JointState]
    r1pro_imu: In[Imu]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
