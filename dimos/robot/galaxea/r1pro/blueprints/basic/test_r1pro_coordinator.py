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

from typing import get_type_hints

import pytest

from dimos.control.coordinator import ControlCoordinator
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_coordinator import r1pro_control


@pytest.mark.parametrize("enable_imu", [False, True])
def test_control_requires_imu_feedback_only_when_enabled(enable_imu: bool) -> None:
    # No model resolution, hardware or worker processes are needed to wire ports.
    blueprint = r1pro_control(enable_imu=enable_imu, model=None).solidify()
    coordinator = next(
        atom for atom in blueprint.active_blueprints if issubclass(atom.module, ControlCoordinator)
    )
    ports = get_type_hints(coordinator.module)

    # Every declared robot input gates state publication and command delivery.
    assert ("r1pro_imu" in ports) == enable_imu
    assert "r1pro_joint_state" in ports
    assert ("imu_chassis" in blueprint.remapping_map.values()) == enable_imu
