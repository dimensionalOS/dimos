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

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS
from dimos.control.humanoid_gpt.policy import Reference, Tracker


@pytest.fixture
def tracker(mocker):
    runtime = mocker.patch("dimos.control.humanoid_gpt.policy.session").return_value
    runtime.get_inputs.return_value = [SimpleNamespace(name="obs", shape=[1, 16, 136])]
    runtime.run.return_value = [np.zeros((1, 29), dtype=np.float32)]
    return Tracker(Path("model.onnx")), runtime


def test_tracker_uses_next_joints_but_current_xy_and_heading(tracker):
    policy, _ = tracker
    current = DEFAULT_QPOS.copy()
    current[:2] = [0.1, 0.2]
    current[3:7] = Rotation.from_euler("z", 90, degrees=True).as_quat(scalar_first=True)
    following = DEFAULT_QPOS.copy()
    following[7:] += 0.2
    observation = policy.observation(
        DEFAULT_QPOS[7:],
        np.zeros(29),
        DEFAULT_QPOS[3:7],
        np.zeros(3),
        Reference.from_qpos(current),
        Reference.from_qpos(following),
    )
    np.testing.assert_allclose(observation[93:122], 0.2, atol=1e-6)
    np.testing.assert_allclose(observation[132:], [0, 1, 0.1, 0.2], atol=1e-6)


def test_transformer_history_is_oldest_first_and_reset_has_no_previous_session(tracker):
    policy, runtime = tracker
    ref = Reference.from_qpos(DEFAULT_QPOS)
    policy.step(DEFAULT_QPOS[7:], np.zeros(29), DEFAULT_QPOS[3:7], np.array([1, 0, 0]), ref, ref)
    first = runtime.run.call_args.args[1]["obs"].copy()
    np.testing.assert_array_equal(first[0, :, 0], np.ones(16))
    policy.step(DEFAULT_QPOS[7:], np.zeros(29), DEFAULT_QPOS[3:7], np.array([2, 0, 0]), ref, ref)
    second = runtime.run.call_args.args[1]["obs"].copy()
    np.testing.assert_array_equal(second[0, :, 0], [1] * 15 + [2])
    policy.reset()
    policy.step(DEFAULT_QPOS[7:], np.zeros(29), DEFAULT_QPOS[3:7], np.array([3, 0, 0]), ref, ref)
    np.testing.assert_array_equal(runtime.run.call_args.args[1]["obs"][0, :, 0], [3] * 16)


def test_nonfinite_policy_output_never_becomes_a_motor_target(tracker):
    policy, runtime = tracker
    runtime.run.return_value = [np.full((1, 29), np.nan, dtype=np.float32)]
    ref = Reference.from_qpos(DEFAULT_QPOS)
    with pytest.raises(ValueError, match="action"):
        policy.step(DEFAULT_QPOS[7:], np.zeros(29), DEFAULT_QPOS[3:7], np.zeros(3), ref, ref)
