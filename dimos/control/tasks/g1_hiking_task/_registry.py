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

TASK_FACTORIES = {"g1_hiking": "dimos.control.tasks.g1_hiking_task.g1_hiking_task:create_task"}
TASK_CONSUMES = {
    "g1_hiking": {
        "g1_joint_state": ("on_joint_capture", "broadcast"),
        "depth_image": ("on_depth", "broadcast"),
        "twist_command": ("on_twist_command", "broadcast"),
        "teleop_buttons": ("on_teleop_buttons", "broadcast"),
    }
}
TASK_EXPOSES = {
    "g1_hiking": [
        "start",
        "arm",
        "activate",
        "disarm",
        "set_dry_run",
        "stop_motion",
        "set_mode",
        "status",
    ]
}
