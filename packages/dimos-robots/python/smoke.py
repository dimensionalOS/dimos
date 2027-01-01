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

"""Smoke test of an installed dimos-robots.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from importlib.util import find_spec
import math

from dimos.robot.deeprobotics.m20.sim2.battery import SimBattery
from dimos.robot.deeprobotics.m20.sim2.blueprints.aic_patrol import AicBatteryConfig
from dimos.robot.get_all_blueprints import get_blueprint_by_name
from dimos.simulation.m20_policy_sim.config import load_config
from dimos.simulation.m20_sim.world import SimM20World

# What a user gets after `pip install dimos-robots`.
DEFAULT_BLUEPRINTS = ("alfred-nav", "m20", "r1pro-coordinator")

if __name__ == "__main__":
    # The R1 Pro talks to its hardware over ROS 2, and this environment has no ROS.
    assert find_spec("rclpy") is None
    for name in DEFAULT_BLUEPRINTS:
        get_blueprint_by_name(name)

    # m20 loads without ONNX Runtime. Its simulated world asks for it before it starts.
    assert find_spec("onnxruntime") is None
    try:
        SimM20World.check_dependencies()
    except ImportError as error:
        assert "pip install 'dimos-robots[onnx]'" in str(error), error
    else:
        raise AssertionError("the simulated M20 did not ask for ONNX Runtime")
    print(f"{', '.join(DEFAULT_BLUEPRINTS)} load without ROS and without ONNX Runtime")

    # The reference simulation of the M20 controller reads the configuration of the crate,
    # which a wheel holds as a copy.
    decimation = load_config()["timing"]["policy_decimation"]
    assert decimation > 0
    print(f"the configuration of the M20 controller loads, policy decimation {decimation}")

    # The M20 sim's AIC loop patrol battery: walking drains it, and docked on the charger it fills.
    battery_config = AicBatteryConfig()
    assert battery_config.charger_xy is not None
    battery = SimBattery(battery_config)
    # A walk that drains a tenth of the start charge, then a dock that refills half of that, so neither clamps at 0 or 1.
    walk_m = battery_config.initial / 10 / battery_config.drain_per_m
    battery.update(
        walked_m=walk_m,
        dt_s=0.0,
        xy=(battery_config.charger_xy[0] + walk_m, battery_config.charger_xy[1]),
    )
    walked = battery.percentage
    docked_s = (battery_config.initial - walked) / 2 / battery_config.charge_per_s
    battery.dock(battery_config.charger_xy)
    battery.update(walked_m=0.0, dt_s=docked_s, xy=battery_config.charger_xy)
    print(
        f"the M20 sim's battery: {walked:.2f} after {walk_m:.0f} m, {battery.percentage:.2f} after {docked_s:.0f} s docked"
    )
    assert math.isclose(walked, battery_config.initial - walk_m * battery_config.drain_per_m)
    assert math.isclose(battery.percentage, walked + docked_s * battery_config.charge_per_s)
    assert 0 < walked < battery.percentage < battery_config.initial
