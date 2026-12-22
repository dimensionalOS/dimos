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

"""Mobile manipulation coordinator blueprints without hardware.

Usage:
    dimos run coordinator-mock-twist-base                # Mock holonomic base
    dimos run coordinator-mobile-manip-mock              # Mock arm + base
"""

from __future__ import annotations

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection.mock_joint_connection import (
    MockJointConnection,
    mock_arm,
    mock_base_model,
)
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState

_MOCK_BASE = ConnectionConfig(
    source="base",
    model=mock_base_model("base"),
    joint_commands={
        f"base/base_{axis}": (Interface.VELOCITY,) for axis in ("forward", "lateral", "turn")
    },
)
_mock_base_connection = MockJointConnection.blueprint(
    **{**_MOCK_BASE.model_dump(), "instance_name": "base"}
).remappings(
    [
        ("base", "velocity_command", "base_velocity_command"),
        ("base", "joint_state", "base_joint_state"),
    ]
)
_vel_base = TaskConfig(
    name="vel_base",
    type="twist_velocity",
    joint_names=list(_MOCK_BASE.joint_commands),
    params={"axes": ["linear.x", "linear.y", "angular.z"]},
    priority=10,
)


class _MockBaseCoordinator(ControlCoordinator):
    base_velocity_command: Out[JointState]
    base_joint_state: In[JointState]


# Mock holonomic base: forward, lateral and turn speeds, driven by Twist on cmd_vel
coordinator_mock_twist_base = autoconnect(
    _MockBaseCoordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[_MOCK_BASE],
        tasks=[_vel_base],
    ),
    _mock_base_connection,
).remappings([(_MockBaseCoordinator, "twist_command", "cmd_vel")])


class _MockMobileManipCoordinator(_MockBaseCoordinator):
    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


_arm, _arm_connection = mock_arm("arm", 7)

# Mock 7-joint arm + mock holonomic base
coordinator_mobile_manip_mock = autoconnect(
    _MockMobileManipCoordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[_arm, _MOCK_BASE],
        tasks=[joint_trajectory_task([f"arm/joint{i + 1}" for i in range(7)]), _vel_base],
    ),
    _arm_connection,
    _mock_base_connection,
).remappings([(_MockMobileManipCoordinator, "twist_command", "cmd_vel")])
