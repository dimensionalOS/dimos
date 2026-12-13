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

"""Dex1 targets and command history for the G1 whole-body task."""

from dataclasses import dataclass

from dimos.control.connection_source import ConnectionSource
from dimos.control.task import ControlMode, JointCommandOutput
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration


@dataclass
class GripperTarget:
    name: str
    connection: ConnectionSource
    opening: float = 1.0
    manual_opening: float | None = None
    command_at: float = -float("inf")
    hold_after_program: bool = False
    commanded_m: float | None = None

    @property
    def joint(self) -> str:
        return f"{self.name}/finger_1"

    def command(self, calibration: Dex1Calibration) -> JointCommandOutput:
        """Keep the setpoint actually issued for comparison with the next snapshot."""
        self.commanded_m = calibration.finger_position(calibration.opening_position(self.opening))
        return JointCommandOutput(
            joint_names=[self.joint],
            positions=[self.commanded_m],
            mode=ControlMode.SERVO_POSITION,
        )
