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

TASK_FACTORIES = {
    "g1_holosoma": "dimos.control.tasks.g1_holosoma_task.g1_holosoma_task:create_task"
}
TASK_CONSUMES = {
    "g1_holosoma": {
        "left_cartesian_command": ("on_three_point_pose", "broadcast"),
        "right_cartesian_command": ("on_three_point_pose", "broadcast"),
        "head_pose": ("on_three_point_pose", "broadcast"),
        "object_contacts": ("on_object_contacts", "broadcast"),
        "workspace_estimate": ("on_workspace_estimate", "broadcast"),
        "g1_odom": ("on_odometry", "broadcast"),
        "g1_joint_state": ("on_joint_capture", "broadcast"),
        "g1_imu": ("on_imu_capture", "broadcast"),
        "teleop_buttons": ("on_teleop_buttons", "broadcast"),
        "twist_command": ("on_twist_command", "broadcast"),
        "left_gripper_command": ("on_left_gripper", "broadcast"),
        "right_gripper_command": ("on_right_gripper", "broadcast"),
    }
}
TASK_EXPOSES = {
    "g1_holosoma": [
        "start",
        "activate",
        "engage_policy",
        "arm",
        "disarm",
        "set_dry_run",
        "stop_motion",
        "list_modes",
        "set_mode",
        "list_reference_frames",
        "move_to_world_targets",
        "list_tote_candidates",
        "start_tote_transfer",
        "list_tote_executions",
        "cancel_tote_transfer",
        "status",
        "list_motion_clips",
        "play_motion_clip",
        "continue_motion_clip",
    ]
}
