# Copyright 2026-2027 Dimensional Inc.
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

"""Keyboard teleop of the Piper. It needs dimos-teleop. The blueprints in teleop.py do not."""

from __future__ import annotations

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.common.topics import EEF_TWIST_TASK_NAME
from dimos.robot.manipulators.piper.blueprints.basic import (
    PIPER_ARM_JOINTS,
    PIPER_JOINTS,
    SIMULATED,
    piper_arm,
    piper_declaration,
    piper_remaps,
)
from dimos.robot.manipulators.piper.blueprints.teleop import (
    PiperKeyboardCoordinator,
    _gripper_task,
    _piper_model,
)
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule

# The blueprint registry finds a blueprint only by a line ending in a call like `.remappings`.
# With --simulation the Piper runs in MuJoCo; otherwise the CAN port is given at
# run time (--piperconnection.can-port can0), or --choice arm=mock runs without one.
keyboard_teleop_piper = autoconnect(
    KeyboardTeleopModule.blueprint(),
    PiperKeyboardCoordinator.blueprint(
        instance_name="ControlCoordinator",
        tick_rate=100.0,
        publish_joint_state=True,
        joint_state_frame_id="coordinator",
        connections=[piper_declaration()],
        tasks=[
            TaskConfig(
                name=EEF_TWIST_TASK_NAME,
                type="eef_twist",
                joint_names=PIPER_ARM_JOINTS,
                priority=10,
                params={
                    "robot_model": _piper_model,
                    "target_frame": "gripper_base",
                    "timeout": 0.3,
                    "max_joint_velocity_rad_s": 5.0,
                    "max_command_tracking_error_deg": 10.0,
                },
            ),
            _gripper_task(),
            joint_trajectory_task(PIPER_JOINTS),
        ],
    ),
    ManipulationModule.blueprint(
        gripper_tasks={"manipulator": "arm_gripper"},
        model=_piper_model,
        visualization={"backend": "viser"},
    ),
    piper_arm(simulated=SIMULATED),
).remappings(piper_remaps(PiperKeyboardCoordinator))
