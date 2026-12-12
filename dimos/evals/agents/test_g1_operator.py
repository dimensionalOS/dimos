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

"""The operator score must reject stationary hands and missing control behavior."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.evals.agents.g1_operator import FRAMES, operator_input, operator_metrics


@pytest.fixture
def rows():
    result = []
    for frame in range(FRAMES):
        value = operator_input(frame, "walk")
        result.append(
            {
                "frame": frame,
                "failure": None,
                "pose": [0.004 * np.clip(frame - 60, 0, 80), 0, 0.78, 1, 0, 0, 0],
                "tick_ms": 5.0,
                "lag_ms": 1.0,
                "actual_wrist_local": [[0.3, 0.2, value.reach], [0.3, -0.2, 0.0]],
                "wrist_error_m": [0.01, 0.01],
                "wrist_orientation_error_rad": [0.02, 0.02],
                "status": {
                    "tracking_paused": 149 <= frame < 158,
                    "reference_mode": "three_point" if 40 <= frame < 210 else "hold",
                },
            }
        )
    return result


def test_head_rotation_changes_no_controller_or_drive_input():
    start = operator_input(100, "head_turn")
    walk = operator_input(100, "walk")
    assert start.head_yaw == 0.6
    assert start.reach == walk.reach == 0.04
    assert start.forward == start.yaw == 0
    assert not operator_input(150, "walk").send
    assert operator_input(158, "walk").l3


def test_measured_hand_response_and_control_behavior_pass(rows):
    result = operator_metrics(rows, scenario="walk", activated=True, estop=True)
    assert result["passed"]
    assert result["left_lift_m"] == pytest.approx(0.04)


def test_stationary_hand_cannot_pass_even_with_zero_reported_solver_error(rows):
    for row in rows:
        row["actual_wrist_local"][0][2] = 0
        row["wrist_error_m"] = [0, 0]
    result = operator_metrics(rows, scenario="walk", activated=True, estop=True)
    assert not result["passed"]
    assert not result["checks"]["left_lift"]


@pytest.mark.parametrize("missing", ["expiry", "recovery", "hold", "three_point"])
def test_missing_operator_transition_fails(rows, missing):
    if missing == "expiry":
        rows[156]["status"]["tracking_paused"] = False
    elif missing == "recovery":
        rows[159]["status"]["tracking_paused"] = True
    elif missing == "hold":
        rows[-1]["status"]["reference_mode"] = "three_point"
    else:
        rows[100]["status"]["reference_mode"] = "walk"
    assert not operator_metrics(rows, scenario="walk", activated=True, estop=True)["passed"]


def test_wrong_turn_direction_fails_despite_forward_travel(rows):
    for row in rows:
        row["pose"][3:] = (
            Rotation.from_euler("z", -0.004 * row["frame"]).as_quat(scalar_first=True).tolist()
        )
    result = operator_metrics(rows, scenario="turn", activated=True, estop=True)
    assert result["turn_rad"] < 0
    assert not result["checks"]["turn"]
    assert not result["passed"]


def test_incomplete_or_failed_trial_never_passes(rows):
    assert not operator_metrics(rows[:100], scenario="walk", activated=True, estop=True)["passed"]
    rows[-1]["failure"] = "Joint speed cutoff"
    assert not operator_metrics(rows, scenario="walk", activated=True, estop=True)["passed"]


def test_control_timing_over_budget_fails(rows):
    for row in rows[-10:]:
        row["tick_ms"] = 25.0
    result = operator_metrics(rows, scenario="walk", activated=True, estop=True)
    assert not result["checks"]["tick_budget"]
    assert not result["passed"]
