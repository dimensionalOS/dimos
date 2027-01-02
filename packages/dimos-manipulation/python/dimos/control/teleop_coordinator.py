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

"""Control coordinator carrying spatial poses and keyboard end-effector twists."""

from dimos.control.coordinator import ControlCoordinator, TaskConfig
from dimos.control.task import ControlTask
from dimos.control.tasks.pose_target_ik import PoseTargetIKTask
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.teleop.webxr.controller_types import Buttons


class TeleopControlCoordinator(ControlCoordinator):
    """Add the pose, twist, and control ports consumed by teleoperation task cards."""

    left_cartesian_command: In[PoseStamped]
    right_cartesian_command: In[PoseStamped]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
    teleop_buttons: In[Buttons]
    ee_twist_command: In[TwistStamped]
    ee_pose_command: Out[PoseStamped]

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        task = super()._create_task_from_config(cfg)
        if isinstance(task, PoseTargetIKTask) and task.direct_pose:
            task.bind_pose_output(self._publish_ee_pose)
        return task

    def _publish_ee_pose(self, pose: PoseStamped) -> None:
        # Same e-stop publication fence as the ordinary joint route. The
        # connection expires any already queued command by its source stamp.
        with self._hardware_lock:
            if not self._estopped:
                self.ee_pose_command.publish(pose)
