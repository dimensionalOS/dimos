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

"""Smoke test of an installed dimos-control.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

import time

from dimos.control.coordinator import ControlCoordinator
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.robot.get_all_blueprints import get_blueprint_by_name

if __name__ == "__main__":
    # It ticks at 100 Hz, with no robot and no task.
    coordinator = ModuleCoordinator.build(get_blueprint_by_name("coordinator-basic"))
    try:
        control = coordinator.get_instance(ControlCoordinator)
        before = control.get_tick_count()
        time.sleep(1)
        ticks = control.get_tick_count() - before
    finally:
        coordinator.stop()
    print(f"{ticks} ticks in a second")
    assert ticks > 50
