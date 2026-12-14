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


"""Check the upstream standing contract and the transition between two PD laws."""

import importlib.util

import numpy as np
from numpy.typing import NDArray
import pytest

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)

from holosoma_inference.config.config_values.tracker import g1_29dof_holosoma_global

from dimos.control.holosoma.policy import MotorTargets
from dimos.control.holosoma.stand import StandRamp


def test_standing_ramp_preserves_the_two_pd_laws() -> None:
    q = np.asarray(g1_29dof_holosoma_global.robot.stiff_startup_pos)
    stand = StandRamp(q)
    initial = q + np.linspace(-0.2, 0.2, 29)
    zero = np.zeros(29)
    policy = MotorTargets(q - 0.1, zero + 0.2, zero + 0.25, zero + 30.0, zero + 2.0)
    with pytest.raises(ValueError, match="activated"):
        stand.command(policy)
    with pytest.raises(ValueError, match="activation"):
        stand.begin(initial, 0)
    stand.begin(initial, 3.0)
    with pytest.raises(ValueError, match="standing ramp"):
        stand.engage()
    for i in range(1001):
        output = stand.command(policy)
        np.testing.assert_allclose(output.q, initial + i / 1000 * (q - initial))
        np.testing.assert_array_equal(output.dq, zero)
        np.testing.assert_array_equal(output.tau, zero)
        assert output.kp is stand.hold.kp
        assert output.kd is stand.hold.kd
    for _ in range(60):
        assert stand.command(policy) is stand.hold
        assert stand.stage == "holding"
    stand.engage()
    with pytest.raises(ValueError, match="standing ramp"):
        stand.engage()

    def torque(target: MotorTargets) -> NDArray[np.float64]:
        return target.kp * (target.q - initial) + target.kd * (target.dq + 0.08) + target.tau

    start, end = torque(stand.hold), torque(policy)
    for i in range(151):
        u = i / 150
        weight = 10 * u**3 - 15 * u**4 + 6 * u**5
        observed = torque(stand.command(policy))
        np.testing.assert_allclose(observed, start + weight * (end - start), atol=1e-10)
    assert stand.command(policy) is policy
    assert stand.stage == "tracking"


def test_reject_checkpoint_with_incompatible_starting_pose() -> None:
    q = np.array(g1_29dof_holosoma_global.robot.stiff_startup_pos)
    q[2] += 0.01
    with pytest.raises(ValueError, match="incompatible"):
        StandRamp(q)
