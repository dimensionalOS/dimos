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

"""The simulated battery drains with distance and time, charges only docked, and docks only within the charger's radius (the changes passed in, no clock)."""

import pytest

from dimos.msgs.raw.sensor_msgs.BatteryState import BatteryState
from dimos.robot.deeprobotics.m20.sim2.battery import SimBattery, SimBatteryConfig

# A spot away from the charger, and the charger's own.
AWAY = (0.0, 0.0)
ON_CHARGER = (10.0, 0.0)
CONFIG = SimBatteryConfig(
    initial=0.6,
    drain_per_m=0.01,
    drain_per_s=0.001,
    charge_per_s=0.05,
    charger_xy=(10.0, 0.0),
    charger_radius_m=1.0,
)


def test_walking_drains_it():
    battery = SimBattery(CONFIG)
    battery.update(walked_m=10.0, dt_s=0.0, xy=AWAY)
    assert battery.percentage == pytest.approx(0.5)
    # standing, it drains by the time passed in (no clock): long enough to use a tenth
    battery.update(walked_m=0.0, dt_s=0.1 / CONFIG.drain_per_s, xy=AWAY)
    assert battery.percentage == pytest.approx(0.4)
    assert battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING


def test_it_docks_only_within_the_charger_radius():
    battery = SimBattery(CONFIG)
    with pytest.raises(RuntimeError, match="not on the charger"):
        battery.dock((8.5, 0.0))
    assert not battery.docked
    battery.dock((9.5, 0.4))
    assert battery.docked


def test_docked_it_charges_to_full_then_reports_full():
    battery = SimBattery(CONFIG)
    battery.dock(ON_CHARGER)
    # the time passed in (no clock): long enough to gain a fifth
    battery.update(walked_m=0.0, dt_s=0.2 / CONFIG.charge_per_s, xy=ON_CHARGER)
    assert battery.percentage == pytest.approx(0.8)
    assert battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
    # long enough to fill it from empty, past full
    battery.update(walked_m=0.0, dt_s=1.0 / CONFIG.charge_per_s, xy=ON_CHARGER)
    assert battery.percentage == 1.0
    assert battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_FULL
    # walked off the charger: full no longer, a metre's drain
    battery.update(walked_m=1.0, dt_s=0.0, xy=AWAY)
    assert battery.percentage == pytest.approx(0.99)


def test_without_a_charger_it_never_docks():
    battery = SimBattery(SimBatteryConfig())
    with pytest.raises(RuntimeError, match="no charger"):
        battery.dock((0.0, 0.0))


def test_it_never_goes_below_empty():
    battery = SimBattery(CONFIG)
    battery.update(walked_m=1000.0, dt_s=0.0, xy=AWAY)
    assert battery.percentage == 0.0


def test_leaving_the_charger_ends_the_dock():
    battery = SimBattery(CONFIG)
    battery.dock(ON_CHARGER)
    # pushed off the charger's radius: no longer docked, so it drains instead of charging
    battery.update(walked_m=2.0, dt_s=0.0, xy=(12.0, 0.0))
    assert not battery.docked
    assert battery.percentage == pytest.approx(0.58)
    assert battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
