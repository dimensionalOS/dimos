# Copyright 2025-2026 Dimensional Inc.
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

import numpy as np
import pytest

from dimos.perception.object_map.yaw import best_yaw, mean_yaw


def room(degrees):
    line = np.arange(0.0, 4.0, 0.05)
    walls = np.vstack(
        [np.column_stack([line, 0 * line, line]), np.column_stack([0 * line, line, line])]
    )
    angle = np.radians(degrees)
    turn = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    return np.column_stack([walls[:, :2] @ turn.T, walls[:, 2]])


@pytest.mark.parametrize("degrees", [0, 21, 45, 81])
def test_finds_the_direction_of_flat_sides(degrees):
    assert np.degrees(best_yaw(room(degrees))) == pytest.approx(degrees)


def test_mean_yaw_wraps_at_a_quarter_turn():
    yaws = np.radians([88.0, 2.0])

    assert np.degrees(mean_yaw(yaws.tolist())) == pytest.approx(0.0, abs=1e-6)
