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

from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.agent_msgs.TaskDone import TaskDone
from dimos.protocol.pubsub.impl.rospubsub_conversion import get_dimos_type


def test_robot_task_and_task_done_round_trip_through_lcm() -> None:
    task = RobotTask("Pick up the block.", step_limit=600, task_name="pick", episode=3, over=True)
    done = TaskDone(episode=3, status="done: picked it")

    assert RobotTask.lcm_decode(task.lcm_encode()) == task
    assert TaskDone.lcm_decode(done.lcm_encode()) == done
    assert get_dimos_type(RobotTask.msg_name) is RobotTask
    assert get_dimos_type(TaskDone.msg_name) is TaskDone
