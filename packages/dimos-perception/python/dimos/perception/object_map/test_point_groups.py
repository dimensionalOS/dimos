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

from dimos.perception.object_map.point_groups import PointGroups


def row(start, stop, y=0.0):
    x = np.arange(start, stop, 0.1)
    return np.column_stack([x, np.full(len(x), y), np.full(len(x), 0.5)])


def test_group_grows_past_the_seen_points():
    shelf = row(0.0, 0.8)

    around = PointGroups(shelf).around(shelf[:2])

    assert len(around) == len(shelf)


def test_gap_splits_groups():
    chair, wall = row(0.0, 0.5), row(0.0, 0.5, y=0.3)

    around = PointGroups(np.vstack([chair, wall])).around(chair)

    assert around[:, 1] == pytest.approx(np.zeros(len(chair)))


def test_far_part_of_a_long_group_is_left_out():
    wall = row(0.0, 5.0)

    around = PointGroups(wall).around(wall[:1])

    assert around[:, 0].max() < 1.0
