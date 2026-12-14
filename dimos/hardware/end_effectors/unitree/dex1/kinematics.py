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

"""Dex1-1 output-shaft coordinates and the vendor G1 finger model.

The service already removes the motor's 25:1 reduction. Do not apply it again.
The finger conversion is an endpoint model, not a measured aperture sensor.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Dex1Calibration:
    # The service calibrates the closed output shaft to zero and its full
    # stroke to 322 degrees. Commands stay inside the tested 0.5..5.4 range.
    closed_rad: float = 0.0
    full_stroke_rad: float = math.radians(322)
    command_closed_rad: float = 0.5
    command_open_rad: float = 5.4
    # unitree_ros/g1_29dof_mode_15_with_dex1_1.urdf, both fingers.
    finger_closed_m: float = -0.02
    finger_open_m: float = 0.0245

    def __post_init__(self) -> None:
        values = tuple(vars(self).values())
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Dex1 calibration must be finite")
        if (
            not self.closed_rad
            <= self.command_closed_rad
            < self.command_open_rad
            <= self.full_stroke_rad
        ):
            raise ValueError("Dex1 command limits must lie inside its calibrated stroke")
        if self.finger_closed_m >= self.finger_open_m:
            raise ValueError("Dex1 finger travel must increase with opening")

    @property
    def meters_per_radian(self) -> float:
        return (self.finger_open_m - self.finger_closed_m) / (
            self.full_stroke_rad - self.closed_rad
        )

    def finger_position(self, motor_radians: float) -> float:
        return self.finger_closed_m + (motor_radians - self.closed_rad) * self.meters_per_radian

    def motor_position(self, finger_meters: float) -> float:
        return self.closed_rad + (finger_meters - self.finger_closed_m) / self.meters_per_radian

    def opening_position(self, opening: float) -> float:
        if not math.isfinite(opening) or not 0.0 <= opening <= 1.0:
            raise ValueError("Dex1 opening must be finite and in [0, 1]")
        return self.command_closed_rad + opening * (self.command_open_rad - self.command_closed_rad)
