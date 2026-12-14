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

"""The ControlCoordinator of a two-arm X5 robot, with its connection's ports."""

from dimos.control.coordinator import ControlCoordinator
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState


class X5Coordinator(ControlCoordinator):
    """ControlCoordinator with the ``x5`` connection's command and joint-state ports."""

    x5_position_command: Out[JointState]
    x5_joint_state: In[JointState]
