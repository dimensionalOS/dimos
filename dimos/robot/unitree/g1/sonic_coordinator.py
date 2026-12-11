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

"""The G1 SONIC coordinator: standard task routing and latched-stop publication."""

from typing import ClassVar

from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.task import ControlTask
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import G1SonicWBCTask
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons


class G1SonicCoordinator(ControlCoordinator):
    """Run SONIC on the coordinator tick; connections own real/sim IO and watchdogs."""

    dedicated_worker: ClassVar[bool] = True
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    head_pose: In[PoseStamped]
    g1_position_command: Out[JointState]
    g1_joint_state: In[JointState]
    g1_imu: In[Imu]
    g1_fault: In[String]
    body_tracking: In[BodyTrackingSnapshot]
    teleop_buttons: In[Buttons]
    _sonic_task: G1SonicWBCTask | None = None

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        task = super()._create_task_from_config(cfg)
        if isinstance(task, G1SonicWBCTask):
            if self._sonic_task is not None:
                raise ValueError("The G1 must have exactly one whole-body policy")
            if task.config.tick_rate != self.config.tick_rate:
                raise ValueError("SONIC tick_rate must match the coordinator clock")
            self._sonic_task = task
        return task

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        # Ordinary coordinator fallback holds must not keep the connection's
        # deadman alive after a whole-body policy fault, stop or preemption.
        task = self._sonic_task
        if task is None or not task.can_command():
            return
        super()._publish_command(robot, values)

    async def handle_g1_fault(self, msg: String) -> None:
        if self._sonic_task is not None:
            self._sonic_task.latch_fault(msg.data)
        self.set_estop(True)
