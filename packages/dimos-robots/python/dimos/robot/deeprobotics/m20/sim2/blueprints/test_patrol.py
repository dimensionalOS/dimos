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

"""The sim's patrol is the real M20's patrol workflow but for its goals, which are the AIC premap's named locations."""

from pathlib import Path
import sys

from dimos.robot.deeprobotics.m20.blueprints import m20 as real
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import AIC_LOCATIONS

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


SIM = Path(__file__).parent / "m20_sim2_patrol.toml"
REAL = Path(real.__file__).parent / "m20_patrol.toml"
# Somewhere off the charger.
AWAY = (0.0, 0.0)


def test_it_is_the_real_workflow_but_for_its_goals():
    sim, original = SIM.read_text().splitlines(), REAL.read_text().splitlines()
    assert len(sim) == len(original)
    differ = [i for i, (a, b) in enumerate(zip(sim, original, strict=True)) if a != b]
    assert len(differ) == 1 and sim[differ[0]].startswith("goals = ")


def test_every_location_it_goes_to_is_in_the_premap():
    constants = tomllib.loads(SIM.read_text())["constants"]
    for name in (
        *constants["goals"],
        constants["approach_location"],
        constants["predock_location"],
    ):
        assert name in AIC_LOCATIONS.locations


def test_the_battery_reaches_the_low_mark_after_one_lap_of_the_stops():
    from dimos.robot.deeprobotics.m20.sim2.battery import SimBattery
    from dimos.robot.deeprobotics.m20.sim2.blueprints.aic_patrol import (
        AicBatteryConfig,
        patrol_loop_m,
    )

    constants = tomllib.loads(SIM.read_text())["constants"]
    battery = SimBattery(AicBatteryConfig())
    battery.update(walked_m=0.9 * patrol_loop_m(), dt_s=0.0, xy=AWAY)
    assert battery.percentage > constants["low_battery"]
    battery.update(walked_m=0.1 * patrol_loop_m(), dt_s=0.0, xy=AWAY)
    assert battery.percentage <= constants["low_battery"] + 1e-9


def test_a_battery_started_at_or_under_the_low_mark_drops_below_it_on_the_first_steps():
    from dimos.robot.deeprobotics.m20.sim2.battery import SimBattery
    from dimos.robot.deeprobotics.m20.sim2.blueprints.aic_patrol import AicBatteryConfig

    low = tomllib.loads(SIM.read_text())["constants"]["low_battery"]
    for initial in (low, low - 0.1):
        battery = SimBattery(AicBatteryConfig(initial=initial))
        battery.update(walked_m=1.0, dt_s=0.0, xy=AWAY)
        assert 0.0 < battery.percentage < low


def test_the_stops_go_around_the_whole_block():
    constants = tomllib.loads(SIM.read_text())["constants"]
    stops = [AIC_LOCATIONS.locations[name] for name in constants["goals"]]
    places = list(AIC_LOCATIONS.locations.values())

    def span(points: list, axis: str) -> float:
        return max(getattr(p, axis) for p in points) - min(getattr(p, axis) for p in points)

    # The block is as wide as the scene's named places spread: the stops span most of it, not one corner.
    for axis in ("x", "y"):
        assert span(stops, axis) > span(places, axis) / 2
