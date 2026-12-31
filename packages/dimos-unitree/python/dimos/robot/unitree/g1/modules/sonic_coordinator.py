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

from collections.abc import AsyncIterator
from typing import ClassVar

from dimos.control.components import TaskName
from dimos.control.coordinator import ControlCoordinator, ControlCoordinatorConfig, TaskConfig
from dimos.control.task import ControlTask
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import G1SonicWBCTask
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.String import String
from dimos.utils.generic import high_rate_worker_gc, pin_worker, set_worker_nice


class G1SonicCoordinatorConfig(ControlCoordinatorConfig):
    control_cpu: int | tuple[int, ...] | None = None


class _G1SonicCoordinator(ControlCoordinator):
    """Run SONIC on the coordinator tick; connections own real/sim IO and watchdogs."""

    config: G1SonicCoordinatorConfig
    dedicated_worker: ClassVar[bool] = True
    g1_joint_state: In[JointState]
    g1_imu: In[Imu]
    g1_fault: In[String]
    _sonic_task: G1SonicWBCTask | None = None

    @rpc
    def start(self) -> None:
        if self.config.control_cpu is not None:
            pin_worker(self.config.control_cpu)
            set_worker_nice(-10)
        super().start()
        if self.config.control_cpu is not None:
            # Re-apply after TickLoop and policy worker threads start.
            pin_worker(self.config.control_cpu)

    async def main(self) -> AsyncIterator[None]:
        if self.config.control_cpu is not None:
            pin_worker(self.config.control_cpu)
            set_worker_nice(-10)
        # A full collection in this dedicated worker can span a 50 Hz tick.
        with high_rate_worker_gc():
            yield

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

    @rpc
    def remove_task(self, task_name: TaskName) -> bool:
        # A removed policy no longer runs compute(), so its fault checks stop;
        # stop it and drop it so fallback holds cannot keep the deadman alive.
        task = self._tasks.get(task_name)
        removed = super().remove_task(task_name)
        if removed and isinstance(task, G1SonicWBCTask) and task is self._sonic_task:
            task.stop()
            self._sonic_task = None
        return removed

    async def handle_g1_fault(self, msg: String) -> None:
        if self._sonic_task is not None:
            self._sonic_task.latch_fault(msg.data)
        self.set_estop(True)


class G1SonicCoordinator(_G1SonicCoordinator):
    g1_position_command: Out[JointState]


class G1SonicMotorCoordinator(_G1SonicCoordinator):
    g1_motor_command: Out[MotorCommandArray]
