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

"""Task binding rejects stale and incompatible robot feedback before motion."""

import copy

import pytest

from dimos.evals.agents.raw_arm import ArmCandidate, validate_arm_state


@pytest.fixture
def measured():
    return {
        "t": 10.0,
        "joint_names": [f"arm/joint{i}" for i in range(1, 8)],
        "positions": [0.0] * 7,
        "velocities": [0.0] * 7,
        "ee_pose": {"frame": "world", "xyz": [0.4, 0, 0.3], "quaternion_xyzw": [1, 0, 0, 0]},
    }


def test_fresh_feedback_is_accepted_without_mutation(measured):
    original = copy.deepcopy(measured)
    validate_arm_state(measured, 10.1)
    assert measured == original


@pytest.mark.parametrize("now", [9.99, 10.31])
def test_stale_or_future_feedback_is_rejected(measured, now):
    with pytest.raises(ValueError, match="timestamp"):
        validate_arm_state(measured, now)


def test_reordered_joints_are_rejected(measured):
    measured["joint_names"].reverse()
    with pytest.raises(ValueError, match="joint order"):
        validate_arm_state(measured, 10.1)


@pytest.mark.parametrize("change", ["frame", "quaternion", "velocity", "shape", "missing_pose"])
def test_invalid_pose_and_velocity_are_rejected(measured, change):
    if change == "frame":
        measured["ee_pose"]["frame"] = "base"
    elif change == "quaternion":
        measured["ee_pose"]["quaternion_xyzw"] = [0, 0, 0, 0]
    elif change == "velocity":
        measured["velocities"][0] = float("nan")
    elif change == "shape":
        measured["positions"].pop()
    else:
        measured["ee_pose"] = None
    with pytest.raises(ValueError):
        validate_arm_state(measured, 10.1)


@pytest.mark.parametrize("parameters", [{"speed": 1}, {"lift": -1}, {"teleport": True}])
def test_program_cannot_exceed_qualified_action_envelope(parameters):
    with pytest.raises(ValueError):
        ArmCandidate(**parameters)
