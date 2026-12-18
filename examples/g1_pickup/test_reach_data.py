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

"""Sensor inputs and solver labels stay distinct across failure, retry and release."""

from typing import Any

import numpy as np
import pytest
from reach_data import events
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.kitchen_workspace import TaskFrame
from dimos.robot.unitree.g1.packing import Stock


def test_reach_examples_use_measured_inputs_and_track_the_selected_body() -> None:
    frame = TaskFrame(np.array([1.0, 2.0, 0.0]), Rotation.from_euler("z", np.pi))
    stock = Stock(
        np.array([0.3, 2.0, 0.7]), np.array([0.1, 2.25, 0.7]), pocket=(0.0387, 0.084, 0.007)
    )
    left = Stock(stock.tote, np.array([0.1, 1.75, 0.7]))
    rows: list[dict[str, Any]] = []

    def record(phases: list[str], attempt: tuple[str, int], selected: Stock) -> None:
        lower = 0
        for phase in phases:
            measured = np.zeros((6, 3))
            measured[0] = [0.4, 0, 0.8]
            measured[5] = [0.89 - GRIP_PIVOT_M, -0.23 - 0.01 * lower, 0.99]
            rows.append(
                dict(
                    phase=phase,
                    reach_attempt=attempt,
                    stock=selected,
                    wrist_led=True,
                    measured_m=measured,
                    measured_wxyz=np.tile([1.0, 0.0, 0.0, 0.0], (6, 1)),
                )
            )
            lower += int(phase == "lower")

    record(["steady", "align", "cancelled"], ("failed", 1), left)
    record(["over", "lower", "close", "open", "clear", "withdraw", "return"], ("pick", 1), left)
    record(
        ["over"] + ["lower"] * 11 + ["close", "lift", "move", "set", "release", "clear", "done"],
        ("pick", 2),
        stock,
    )
    qpos = np.tile([0.6, 2.0, 0.8, 0.0, 0.0, 0.0, 1.0], (len(rows), 1))
    loads = np.zeros((len(rows), 3, 7))
    loads[:, :, 3] = 1
    loads[:, 1, :3] = [0.1, 1.75, 0.7]
    loads[:, 2, :3] = [0.11, 2.23, 0.7]
    loads[-1, 0] = [0.3, 2.0, 0.7, 0.0, 0.0, 0.0, 1.0]
    loads[-1, 2, :3] = [0.2, 2.03, 0.71]

    failed, miss, empty, retry, grasp, release = list(events("trial", frame, rows, qpos, loads))
    assert failed["stepped"] == 1 and not failed["lifted"]
    assert not miss["lifted"] and not empty["lifted"] and empty["hand"] == 0
    assert retry["lifted"] and not retry["stepped"] and grasp["lifted"]
    assert grasp["hand"] == 1
    assert grasp["forward"] == pytest.approx(0.5)
    assert grasp["lateral"] == pytest.approx(0.1175)
    np.testing.assert_allclose(grasp["tip"], [0.01, -0.02, 0.29])
    assert grasp["paddle_y"] == pytest.approx(0.04)
    np.testing.assert_allclose(grasp["achieved"], [0, 0.085, 0.29], atol=1e-12)
    assert release["event"] == "release"
    np.testing.assert_allclose(release["error"], [-0.0087, 0.016])

    qpos[:, 0] += 0.01
    changed = list(events("trial", frame, rows, qpos, loads))[-2]
    assert changed["tip"] == grasp["tip"]
    assert changed["achieved"][0] == pytest.approx(0.01)
