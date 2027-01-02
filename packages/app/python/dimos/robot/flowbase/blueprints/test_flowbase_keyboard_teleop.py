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

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.robot.flowbase.blueprints.flowbase_keyboard_teleop import (
    coordinator_flowbase_keyboard_teleop,
)
from dimos.robot.flowbase.connection import FLOWBASE_BASE_JOINTS


def test_the_blueprint_passes_config_validation() -> None:
    # The check `dimos run` makes before starting any module; nothing connects.
    parsed = BlueprintConfigParser(coordinator_flowbase_keyboard_teleop.solidify()).parse(
        environ={}
    )
    (connection,) = parsed.module_kwargs("ControlCoordinator")["connections"]
    assert connection["source"] == "base"
    assert list(connection["joint_commands"]) == list(FLOWBASE_BASE_JOINTS)
