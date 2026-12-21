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


"""``piper-calibrate``: the Piper's calibration spec in MIT mode, and its capped gain sweep."""

from __future__ import annotations

import math

import pytest

from dimos.control.calibration._offline_models import require_model
from dimos.control.calibration.module import CalibrationModule
from dimos.control.calibration.spec import specs_from_robot
from dimos.robot.manipulators.piper.blueprints.calibrate import piper_calibrate
from dimos.robot.manipulators.piper.config import PIPER_MIT


def test_the_calibration_spec_takes_the_piper_frame_and_caps() -> None:
    require_model(PIPER_MIT.gravity_model, "Piper with gripper")
    [spec] = specs_from_robot(PIPER_MIT)

    assert spec.arm_id == "piper"
    assert spec.max_torque_nm == {f"joint{i}": 6.0 if i <= 3 else 3.0 for i in range(1, 7)}
    # Joint 1 turns about the vertical: gravity never loads it.
    assert "joint1" not in spec.measured_joints
    assert {"joint2", "joint3", "joint5"} <= set(spec.measured_joints)
    # The wrist roll's wire only reaches +-120 deg: calibration keeps to +-90 deg.
    assert spec.joint_ranges["joint6"] == pytest.approx((-math.pi / 2, math.pi / 2))
    assert spec.joint_ranges["joint5"] == pytest.approx((-1.2217304, 1.2217304))
    # Joints 2 and 3 reach the stops the folded arm rests on, a few degrees past 0.
    assert spec.joint_ranges["joint2"] == pytest.approx((math.radians(-3.5), 3.1415926))
    assert spec.joint_ranges["joint3"] == pytest.approx((-2.9670597, math.radians(6.0)))


def test_the_gain_sweep_never_raises_kd() -> None:
    [calibration] = [
        atom for atom in piper_calibrate.solidify().blueprints if atom.module is CalibrationModule
    ]

    assert max(calibration.kwargs["kd_scales"]) == 1.0
