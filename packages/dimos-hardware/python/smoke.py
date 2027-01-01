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

"""Smoke test of an installed dimos-hardware.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
It needs no device.
"""

import os
from pathlib import Path
import sys

from dimos.hardware.controllers.joycon.joycon_module import PAIR_SCRIPT
from dimos.hardware.sensors.lidar.livox.module import Mid360
from dimos.robot.get_all_blueprints import get_blueprint_by_name


def start_error(driver: Mid360) -> str:
    try:
        driver.start()
    except FileNotFoundError as error:
        return str(error)
    finally:
        driver.stop()
    return ""


if __name__ == "__main__":
    blueprint = get_blueprint_by_name("demo-camera").solidify()
    modules = [atom.name for atom in blueprint.blueprints]
    print(f"demo-camera: {modules}")
    assert modules == ["webcammodule"]

    # A wheel holds no native binary. Hide Nix, so that this machine does not build one.
    os.environ["PATH"] = str(Path(sys.executable).parent)
    error = start_error(Mid360(lidar_ip="192.0.2.1"))
    print(error)
    assert "mid360_native" in error and "AppImage" in error

    # The warning about an unpaired Joy-Con tells the user to run this script.
    print(PAIR_SCRIPT)
    assert os.access(PAIR_SCRIPT, os.X_OK)
