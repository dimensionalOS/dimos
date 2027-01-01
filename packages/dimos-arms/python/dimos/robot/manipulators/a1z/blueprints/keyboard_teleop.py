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

"""Keyboard teleop of the Galaxea A1Z. It needs dimos-teleop. The blueprints in teleop.py do not."""

from __future__ import annotations

from dimos.robot.manipulators.a1z.blueprints.teleop import (
    A1ZKeyboardCoordinator,
    _eef_twist_task,
    _remaps,
    _teleop,
)
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule

# The blueprint registry finds a blueprint only by a line ending in a call like `.remappings`.
# From the keyboard, in a pygame window.
a1z_keyboard_teleop = _teleop(
    A1ZKeyboardCoordinator,
    _eef_twist_task(),
    "gripper_command",
    KeyboardTeleopModule.blueprint(),
).remappings(_remaps(A1ZKeyboardCoordinator))
