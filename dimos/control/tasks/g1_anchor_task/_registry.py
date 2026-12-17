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

"""Simulation-only whole-body tracking with Archon's CPU release."""

TASK_FACTORIES = {
    "g1_anchor": "dimos.control.tasks.g1_anchor_task.task:create_task",
}

TASK_EXPOSES = {
    "g1_anchor": [
        "start",
        "arm",
        "activate",
        "disarm",
        "stop_motion",
        "status",
        "reset_runtime_state",
    ],
}

TASK_CONSUMES = {
    "g1_anchor": {"twist_command": ("on_twist_command", "broadcast")},
}

TASK_FACTORIES["g1_anchor_dex1"] = "dimos.control.tasks.g1_anchor_task.packing:create_task"
TASK_CONSUMES["g1_anchor_dex1"] = {
    **TASK_CONSUMES["g1_anchor"],
    "g1_odom": ("on_odometry", "broadcast"),
    "left_gripper_command": ("on_left_gripper", "broadcast"),
    "right_gripper_command": ("on_right_gripper", "broadcast"),
}
TASK_EXPOSES["g1_anchor_dex1"] = TASK_EXPOSES["g1_anchor"]
