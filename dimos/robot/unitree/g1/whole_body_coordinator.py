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

"""The G1 whole-body coordinator: standard task routing and latched-stop publication."""

import time
from typing import Any, ClassVar, Protocol, runtime_checkable

from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.task import ControlTask, CoordinatorState
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.String import String
from dimos.robot.unitree.g1.control_history import PublishedControlFrame, PublishedControlHistory
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons


@runtime_checkable
class WholeBodyPolicyTask(Protocol):
    @property
    def control_rate_hz(self) -> float: ...
    def can_command(self) -> bool: ...
    def latch_fault(self, reason: str) -> None: ...


class G1WholeBodyCoordinator(ControlCoordinator):
    """Run a whole-body policy on the coordinator tick; connections own real/sim IO and watchdogs."""

    dedicated_worker: ClassVar[bool] = True
    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    head_pose: In[PoseStamped]
    g1_joint_state: In[JointState]
    g1_imu: In[Imu]
    g1_odom: In[Odometry]
    g1_fault: In[String]
    body_tracking: In[BodyTrackingSnapshot]
    teleop_buttons: In[Buttons]
    _whole_body_task: WholeBodyPolicyTask | None = None

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.control_history = PublishedControlHistory()

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        task = super()._create_task_from_config(cfg)
        if isinstance(task, WholeBodyPolicyTask):
            if self._whole_body_task is not None:
                raise ValueError("The G1 must have exactly one whole-body policy")
            if task.control_rate_hz != self.config.tick_rate:
                raise ValueError("Whole-body policy tick_rate must match the coordinator clock")
            self._whole_body_task = task
        return task

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        # Ordinary coordinator fallback holds must not keep the connection's
        # deadman alive after a whole-body policy fault, stop or preemption.
        task = self._whole_body_task
        if task is None or not task.can_command() or self._estopped:
            self.control_history.clear("Whole-body motor publication suppressed")
            return
        try:
            super()._publish_command(robot, values)
        except Exception:
            self.control_history.clear("Motor publication failed")
            raise
        # Capture the state actually passed to compute(), not a newer connection
        # reading that may have arrived while inference was running. A completed
        # publication, not a proposed task output, advances this history.
        state = getattr(task, "last_control_state", None)
        if not isinstance(state, CoordinatorState):
            self.control_history.clear("Policy has no associated computed feedback")
            return
        try:
            frame = PublishedControlFrame.capture(state, values, time.perf_counter())
        except (KeyError, ValueError) as error:
            self.control_history.clear(f"Incomplete motor history: {error}")
            return
        self.control_history.append(id(task), frame)

    @rpc
    def control_history_status(self) -> dict[str, int | float | str | None]:
        """Report availability of measured feedback paired with complete motor publications."""
        return self.control_history.status(time.perf_counter())

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        """Apply the shared emergency stop and invalidate transfer history on stop."""
        result = super().set_estop(estopped)
        if estopped:
            self.control_history.clear("Emergency stop")
        return result

    @rpc
    def stop(self) -> None:
        """Stop the coordinator and discard its published control history."""
        super().stop()
        self.control_history.clear("Coordinator stopped")

    async def handle_g1_fault(self, msg: String) -> None:
        if self._whole_body_task is not None:
            self._whole_body_task.latch_fault(msg.data)
        self.set_estop(True)


class G1PositionCoordinator(G1WholeBodyCoordinator):
    g1_position_command: Out[JointState]


class G1MotorCoordinator(G1WholeBodyCoordinator):
    g1_motor_command: Out[MotorCommandArray]
