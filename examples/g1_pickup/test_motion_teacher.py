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


"""Timestamp and retry alignment of recorded wrist queries with teacher targets."""

import json
from pathlib import Path

from motion_teacher import examples
import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture

from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.motion_reference import KeypointPoses


@pytest.fixture
def retry(tmp_path: Path, mocker: MockerFixture) -> KeypointKinematics:
    stages = ("over", "close", "open", "clear", "withdraw", "over", "lower")
    phase: NDArray[np.str_] = np.repeat(stages, 10)
    qpos = np.zeros((len(phase), 89))
    qpos[:, 3] = 1
    qpos[:, 17:19] = 0.0229
    qpos[:, 26:28] = 0.01145
    loads = np.zeros((len(phase), 2, 7))
    loads[:, :, 3] = 1
    np.savez(tmp_path / "trajectory.npz", phase=phase, qpos=qpos, loads=loads)
    poses = np.zeros((len(phase), 6, 3))
    np.savez(tmp_path / "motion.npz", hand=poses, target=poses, wire=np.zeros((len(phase), 17)))
    with (tmp_path / "stages.jsonl").open("w") as stream:
        for i, stage in enumerate(stages):
            row = dict(phase=stage, arm=int(i >= 5), bottle=[0, 0, 0], slot=[0.1, 0.1, 0])
            print(json.dumps(row), file=stream)

    kin = mocker.create_autospec(KeypointKinematics, instance=True)
    kin.world.return_value = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    return kin


def test_recorded_query_keeps_sensor_history_and_recovery(
    tmp_path: Path, retry: KeypointKinematics
) -> None:
    trace = tmp_path / "continuous.npz"
    queries = np.array([1, 11, 31, 51, 61])
    capture = queries - [1, 0, 2, 3, 0]
    image = np.linspace(-1, 1, 5 * 30 * 40, dtype=np.float32).reshape(5, 30, 40)
    history: NDArray[np.float32] = np.arange(5 * 3 * 25, dtype=np.float32).reshape(5, 3, 25)
    action = np.linspace(-1, 1, 35).reshape(5, 7)
    np.savez(
        trace,
        tick=np.arange(70),
        inference=queries,
        capture=capture,
        hand=[0, 0, 0, 1, 1],
        phase=["over", "close", "clear", "over", "lower"],
        image=image,
        history=history,
        action=action,
    )

    rows = examples(tmp_path, trace, np.zeros(3), 0.15, retry)

    np.testing.assert_array_equal(rows["tick"], queries)
    np.testing.assert_array_equal(rows["capture"], capture)
    np.testing.assert_allclose(rows["drive"][:, -1], [0.5, 0.5, 0.5, 1.0, 1.0])
    np.testing.assert_array_equal(rows["attempt"], [1, 1, 1, 2, 2])
    np.testing.assert_array_equal(rows["image"], image)
    np.testing.assert_array_equal(rows["history"], history)
    np.testing.assert_array_equal(rows["recorded_action"], action)


def test_rendered_rgb_restarts_history_on_retry(tmp_path: Path, retry: KeypointKinematics) -> None:
    frames = tmp_path / "render.npz"
    rgb: NDArray[np.uint8] = np.zeros((5, 60, 80, 3), dtype=np.uint8)
    np.savez(frames, tick=[1, 11, 31, 51, 61], hand=[0, 0, 0, 1, 1], rgb=rgb)

    rows = examples(tmp_path, frames, np.zeros(3), 0.15, retry)

    np.testing.assert_array_equal(rows["tick"], [1, 11, 51, 61])
    np.testing.assert_array_equal(rows["image"], -np.ones((4, 30, 40)))
    np.testing.assert_array_equal(rows["history"][2, :, 0], [1, 1, 1])
    np.testing.assert_array_equal(rows["history"][2, :, 9], [1, 1, 1])
    assert "capture" not in rows
    assert "recorded_action" not in rows
