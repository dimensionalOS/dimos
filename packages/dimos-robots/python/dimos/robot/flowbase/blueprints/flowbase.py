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

"""FlowBase holonomic base over Portal RPC, driven by Twist on ``cmd_vel``.

Usage:
    dimos run coordinator-flowbase
"""

from dimos.control.coordinator import TaskConfig
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.flowbase.connection import (
    FLOWBASE_BASE_JOINTS,
    FlowBaseConnection,
    flowbase_joint_connection,
)
from dimos.robot.flowbase.modules.flowbase_coordinator import FlowBaseCoordinator

# The remappings put the connection module's ports onto the coordinator's, and Twist in on
# cmd_vel. The coordinator owns cmd_vel, so the connection's own Twist input is moved off it.
coordinator_flowbase = autoconnect(
    FlowBaseCoordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[flowbase_joint_connection()],
        tasks=[
            TaskConfig(
                name="vel_base",
                type="twist_velocity",
                joint_names=list(FLOWBASE_BASE_JOINTS),
                params={"axes": ["linear.x", "linear.y", "angular.z"]},
                priority=10,
            ),
        ],
    ),
    FlowBaseConnection.blueprint(),
).remappings(
    [
        (FlowBaseConnection, "cmd_vel", "base_cmd_vel"),
        (FlowBaseConnection, "velocity_command", "base_velocity_command"),
        (FlowBaseCoordinator, "base_joint_state", "joint_state"),
        (FlowBaseCoordinator, "twist_command", "cmd_vel"),
    ]
)
