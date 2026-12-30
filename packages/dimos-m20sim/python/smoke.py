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

import math

from dimos.m20_sim2.battery import SimBattery, SimBatteryConfig

if __name__ == "__main__":
    # The M20's battery: walking drains it, and docked on the charger it fills. Its defaults neither drain nor charge, so the rates are set.
    config = SimBatteryConfig(drain_per_m=0.01, charge_per_s=0.1, charger_xy=(0.0, 0.0))
    battery = SimBattery(config)
    # A walk that drains a tenth of the start charge, then a dock that refills half of that, so neither clamps at 0 or 1.
    walk_m = config.initial / 10 / config.drain_per_m
    battery.update(walked_m=walk_m, dt_s=0.0, xy=(walk_m, 0.0))
    walked = battery.percentage
    docked_s = (config.initial - walked) / 2 / config.charge_per_s
    battery.dock(config.charger_xy)
    battery.update(walked_m=0.0, dt_s=docked_s, xy=config.charger_xy)
    print(f"after {walk_m} m: {walked:.2f}, after {docked_s} s docked: {battery.percentage:.2f}")
    assert math.isclose(walked, config.initial - walk_m * config.drain_per_m)
    assert math.isclose(battery.percentage, walked + docked_s * config.charge_per_s)
    assert 0 < walked < battery.percentage < config.initial
