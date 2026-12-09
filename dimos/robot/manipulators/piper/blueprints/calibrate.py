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

"""Piper calibration: ``PiperConnection`` in MIT mode with ``config_writes`` and the calibration module.

    dimos run piper-calibrate --calibrationmodule.floor-z-m Z --calibrationmodule.min-x-m X

Drive it from ``dimos shell``. See ``docs/capabilities/manipulation/arm_calibration.md``.

The gain sweep never raises a joint's kd above its starting kd: on joint 1, kd 3 made the arm
stop reporting and screech.
"""

from dimos.control.calibration.blueprints import calibration_blueprint
from dimos.robot.manipulators.piper.connection import PiperConnection

piper_calibrate = calibration_blueprint(
    PiperConnection, {"mit": True, "can_port": "can0"}, kd_scales=[0.4, 1.0]
).remappings([])
