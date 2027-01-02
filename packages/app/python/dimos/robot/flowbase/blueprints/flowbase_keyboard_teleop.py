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

"""FlowBase driven with WASD in a pygame window.

Usage:
    dimos run coordinator-flowbase-keyboard-teleop
"""

from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.flowbase.blueprints.flowbase import coordinator_flowbase
from dimos.robot.unitree.keyboard_teleop import KeyboardTeleop

# Shift boosts to 0.8 m/s, the base's top speed.
coordinator_flowbase_keyboard_teleop = autoconnect(
    coordinator_flowbase,
    KeyboardTeleop.blueprint(boost_multiplier=1.6),
)
