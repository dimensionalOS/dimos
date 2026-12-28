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

"""Smoke test of an installed dimos-m20sim.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from dimos.m20_sim2.battery import SimBattery, SimBatteryConfig
from dimos.m20_sim2.blueprints.m20_sim2 import m20_sim2

if __name__ == "__main__":
    # The M20's battery: walking drains it, and docked on the charger it fills.
    battery = SimBattery(
        SimBatteryConfig(initial=0.5, drain_per_m=0.01, charge_per_s=0.1, charger_xy=(0.0, 0.0))
    )
    battery.update(walked_m=10.0, dt_s=1.0)
    walked = battery.percentage
    battery.dock((0.0, 0.0))
    battery.update(walked_m=0.0, dt_s=1.0)
    print(f"after 10 m: {walked:.2f}, after 1 s docked: {battery.percentage:.2f}")
    assert abs(walked - 0.4) < 1e-9 and abs(battery.percentage - 0.5) < 1e-9
    # The blueprint solidifies without any data download: the M20's textured look is only fetched for cameras.
    print(f"m20-sim2: {len(m20_sim2.solidify().blueprints)} modules")
