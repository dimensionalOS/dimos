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

"""Sensor interface checks that require neither a robot nor redistributed weights."""

import os
from pathlib import Path

import numpy as np
import pytest

from dimos.control.hiking import HikingPolicy
from dimos.control.hiking.policy import JOINT_NAMES, Tensor, _Networks

_DOWN = [0.0, 0.0, -1.0]
_ZERO = [0.0, 0.0, 0.0]
_FORWARD = [0.5, 0.0, 0.1]


class _Probe:
    def __init__(self) -> None:
        self.observations: list[Tensor] = []
        self.images: list[Tensor] = []

    def encoder(self, images: Tensor) -> Tensor:
        assert images.shape == (1, 8, 18, 32)
        assert images.dtype == np.float32
        self.images.append(images[0].copy())
        return np.arange(128, dtype=np.float32)

    def actor(self, inputs: Tensor) -> Tensor:
        assert inputs.shape == (1, 896)
        assert inputs.dtype == np.float32
        self.observations.append(inputs[0].copy())
        return np.arange(1, 30, dtype=np.float32) / np.float32(32)

    def models(self) -> _Networks:
        return _Networks(self.encoder, self.actor)


def test_motor_mapping_gains_and_action_feedback() -> None:
    walk = _Probe()
    policy = HikingPolicy(_Probe().models(), walk.models())
    assert JOINT_NAMES[12:15] == ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
    np.testing.assert_allclose(policy.default_q[:6], [-0.312, 0, 0, 0.669, -0.363, 0])
    np.testing.assert_allclose(policy.default_q[22:], [0.2, -0.2, 0, 0.6, 0, 0, 0])
    np.testing.assert_allclose(
        policy.kp[[0, 3, 5, 14, 16, 28]],
        [40.17923847, 99.09842778, 28.5012462, 28.5012462, 14.2506231, 16.77832748],
    )
    np.testing.assert_allclose(
        policy.kd[[0, 3, 5, 14, 16, 28]],
        [2.55788977, 6.30880185, 1.81444569, 1.81444569, 0.90722284, 1.06814150],
    )
    np.testing.assert_array_equal(
        policy.effort[[0, 3, 5, 12, 14, 16, 28]], [88, 139, 50, 88, 50, 25, 5]
    )
    delta = np.arange(1, 30) * 0.001
    q = policy.default_q + delta
    dq = 5 * delta
    z = np.full((18, 32), 0.5)
    result = policy.step(q, dq, [1, 2, 3], _DOWN, _FORWARD, z)
    x = walk.observations[0]
    np.testing.assert_allclose(x[:24].reshape(8, 3), np.tile([0.25, 0.5, 0.75], (8, 1)))
    np.testing.assert_allclose(x[24:48].reshape(8, 3), np.tile(_DOWN, (8, 1)))
    np.testing.assert_allclose(x[48:72].reshape(8, 3), np.tile(_FORWARD, (8, 1)))
    motor = [15, 22, 14, 13, 12, 0, 6, 5, 11]
    slot = [0, 1, 2, 5, 8, 11, 12, 27, 28]
    signs = np.array([1, 1, -1, -1, -1, 1, 1, 1, 1])
    np.testing.assert_allclose(x[72:304].reshape(8, 29)[0, slot], delta[motor] * signs)
    np.testing.assert_allclose(x[304:536].reshape(8, 29)[0, slot], 0.05 * dq[motor] * signs)
    np.testing.assert_array_equal(x[536:768], 0.0)
    np.testing.assert_array_equal(x[768:], np.arange(128))
    action = (np.arange(29) + 1) / 32
    expected = (
        policy.default_q[motor]
        + action[slot] * signs * 0.25 * policy.effort[motor] / policy.kp[motor]
    )
    np.testing.assert_allclose(result[motor], expected)
    result.fill(0)
    policy.step(q, dq, _ZERO, _DOWN, _FORWARD, z)
    np.testing.assert_array_equal(walk.observations[1][536:768].reshape(8, 29)[-1], action)


def test_history_timing_snapshot_and_mode_reset() -> None:
    stand, walk = _Probe(), _Probe()
    policy = HikingPolicy(stand.models(), walk.models())
    q = policy.default_q.copy()
    dq = np.zeros(29)
    z = np.zeros((18, 32))
    policy.step(q, dq, _ZERO, _DOWN, _ZERO)
    for i in range(40):
        z.fill(i / 40)
        policy.step(q, dq, [i, 0, 0], _DOWN, _FORWARD, z)
    np.testing.assert_allclose(walk.images[-1][:, 0, 0], np.arange(4, 40, 5) / 40)
    np.testing.assert_allclose(walk.observations[-1][:24:3], np.arange(32, 40) * 0.25)
    policy.step(q, dq, _ZERO, _DOWN, _ZERO, z)
    np.testing.assert_array_equal(stand.images[-1], 0.0)
    braking = stand.observations[-1]
    np.testing.assert_array_equal(braking[:24:3], np.r_[np.arange(33, 40) * 0.25, 0.0])
    np.testing.assert_allclose(braking[48:69].reshape(7, 3), np.tile(_FORWARD, (7, 1)))
    np.testing.assert_array_equal(braking[69:72], 0.0)
    np.testing.assert_array_equal(braking[536:768], 0.0)
    for _ in range(2):
        policy.step(q, dq, _ZERO, _DOWN, [0, 0, 0.2], z)
        np.testing.assert_allclose(walk.images[-1], 39 / 40)
        np.testing.assert_array_equal(walk.observations[-1][536:768], 0.0)
        policy.reset()


def test_missing_or_bad_observations_do_not_advance_history() -> None:
    walk = _Probe()
    policy = HikingPolicy(_Probe().models(), walk.models())
    q = policy.default_q
    z = np.ones((18, 32))
    for image in [None, np.ones((32, 18)), z * 1.1, z * -1, z * np.nan]:
        with pytest.raises(ValueError, match="depth"):
            policy.step(q, q, _ZERO, _DOWN, _FORWARD, image)
    for idx, bad in enumerate([q[:28], np.full(29, np.inf), [1, 2], _ZERO, [0, np.nan, 0]]):
        args = [q, q, np.asarray(_ZERO), np.asarray(_DOWN), np.asarray(_FORWARD)]
        args[idx] = np.asarray(bad, dtype=np.float64)
        with pytest.raises(ValueError):
            policy.step(args[0], args[1], args[2], args[3], args[4], z)
    assert not walk.images and not walk.observations


def test_reject_incomplete_or_modified_release(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError):
        HikingPolicy.from_directory(tmp_path)
    for name in ("parkour_onboard_preview_stair", "stand_onboard"):
        directory = tmp_path / name / "params"
        directory.mkdir(parents=True)
        (directory / "env.yaml").write_text("different config")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        HikingPolicy.from_directory(tmp_path)


def test_release_outputs() -> None:
    """Optional CPU comparison to samples from the independent ONNX replay."""
    root = os.environ.get("DIMOS_HIKING_CHECKPOINTS")
    if not root:
        pytest.skip("Set DIMOS_HIKING_CHECKPOINTS to the extracted checkpoints directory")
    policy = HikingPolicy.from_directory(Path(root))
    q = policy.default_q
    dq = np.zeros(29)
    motors = [0, 3, 7, 10, 12, 13, 14, 15, 28]
    stand = policy.step(q, dq, _ZERO, _DOWN, _ZERO)
    np.testing.assert_allclose(
        stand[motors],
        [
            -0.34035209,
            0.54371889,
            -0.01366143,
            -0.17314722,
            -0.01008269,
            0.01191163,
            -0.022314,
            0.14013439,
            -0.0633063,
        ],
        atol=2e-5,
    )
    for i in range(40):
        walk = policy.step(q, dq, _ZERO, _DOWN, _FORWARD, np.full((18, 32), i / 40))
    np.testing.assert_allclose(
        walk[motors],
        [
            -0.1817009,
            0.382378,
            -0.1944544,
            -0.71289921,
            0.05310735,
            0.04398486,
            0.04910116,
            0.27149217,
            -0.0606795,
        ],
        atol=2e-5,
    )
