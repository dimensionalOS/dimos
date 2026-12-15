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

import json

import pytest

pytest.importorskip("mujoco")
from dimos.evals.agents.raw_arm import ArmCandidate
from dimos.evals.suites.arm_transfer import load_cases, placement_repair


def test_arm_task_uses_same_object_for_observing_grasping_and_grading(mocker):
    check = mocker.patch("dimos.evals.suites.arm_transfer.check_target")
    first = {"body": "blue_cube", "target": [0.56, 0.26, 0.135]}
    other = {"body": "orange_cylinder", "target": [0.56, 0.26, 0.15]}
    cases = load_cases(json.dumps({"dev": [first], "heldout": [other]}).encode())
    assert check.call_count == 2
    for case, target in zip(cases, [first, other], strict=True):
        assert case.environment.config.body == target["body"]
        assert case.environment.config.tracked_bodies == (target["body"],)
        assert case.environment.config.target == tuple(target["target"])
    with pytest.raises(ValueError, match="Repeated"):
        load_cases(json.dumps({"dev": [first], "heldout": [first]}).encode())


def test_blocked_deposit_preserves_pick_height_and_limits_withdrawal():
    program = ArmCandidate()
    fixed = placement_repair(program, [0.012])
    assert fixed is not None and fixed.place_depth_m == pytest.approx(0.01)
    assert fixed.tcp_below_center == program.tcp_below_center
    assert placement_repair(program, [-0.012]) is None
    assert placement_repair(program, [0.002]) is None
    assert placement_repair(program, [0.06]).place_depth_m == 0
