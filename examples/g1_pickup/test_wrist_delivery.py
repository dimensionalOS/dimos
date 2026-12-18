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

"""Stepped labels must match the active wrist in a delivery, across scene resets."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from train_wrist import samples
from wrist_delivery import labels, reaches


def test_second_hand_and_insertion_stay_with_their_own_reach() -> None:
    phase = np.array(
        ["raise", "lower", "close", "lift", "set", "raise", "lower", "close", "lift", "set"]
    )
    log = [{"hand": 1, "phase": "lower", "tick": 1}, {"hand": 0, "phase": "lower", "tick": 6}]
    observed = [(side, ticks.tolist()) for side, ticks in reaches(phase, log)]
    assert observed == [(1, [1, 2, 4]), (0, [6, 7, 9])]


def test_label_is_horizontal_centimetres_in_yaw_axes() -> None:
    turn = Rotation.from_euler("ZY", [[90, 30], [180, 60]], degrees=True)
    wrist = np.array([[0.5, -0.2, 0.9], [0.12, 0.3, 1.1]])
    pivot = wrist + turn.apply([0.154, 0, 0])
    _, offset = labels(
        dict(
            wrist_true_wxyz=turn.as_quat(scalar_first=True),
            wrist_true_m=wrist,
            wrist_object_m=pivot + np.array([[0.03, 0.01, -0.02], [0.015, -0.04, 0.12]]),
        )
    )
    np.testing.assert_allclose(offset, np.array([[1.0, -3.0], [-1.5, 4.0]]), atol=1e-6)


def test_train_split_follows_trajectory_membership(tmp_path: Path) -> None:
    path = tmp_path / "frames.npz"
    np.savez(
        path,
        rgb=np.zeros((4, 1, 1, 3), dtype=np.uint8),
        rpy=np.zeros((4, 3)),
        target=np.zeros((4, 2)),
        source=[1, 0, 2, 1],
        paths=["a/trajectory.npz", "b/trajectory.npz", "a/variant.npz"],
        split=["test", "train", "probe"],
        phase=["lower"] * 4,
        hand=[0, 1, 1, 0],
        chamber=["chamber"] * 4,
    )
    _, _, _, held, weights, paths = samples(path)
    assert held.tolist() == [False, True, True, False]
    assert paths == ["a/trajectory.npz", "a/variant.npz"]
    assert weights is not None
    np.testing.assert_allclose(weights.numpy(), np.full(2, 1 / np.sqrt(2)))
