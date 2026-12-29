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


def test_object_grows_past_the_seen_points():
    shelf = row(0.0, 0.7)

    around = PointGroups(shelf).whole_object(shelf[:6])

    assert len(around) == len(shelf)


def test_gap_splits_groups():
    chair, wall = row(0.0, 0.5), row(0.0, 0.5, y=0.3)

    around = PointGroups(np.vstack([chair, wall])).surroundings(chair)

    assert around[:, 1] == pytest.approx(np.zeros(len(chair)))


@pytest.mark.parametrize(("size", "growth"), [(0.2, 0.1), (0.6, 0.2), (3.0, 0.2)])
def test_growth_follows_size_up_to_a_limit(size, growth):
    wall = row(0.0, 5.0)
    seen = wall[wall[:, 0] < size + 0.05]

    whole = PointGroups(wall).whole_object(seen)

    assert whole[:, 0].max() == pytest.approx(size + growth)


def test_surroundings_stop_a_meter_away():
    wall = row(0.0, 5.0)

    around = PointGroups(wall).surroundings(wall[:1])

    assert around[:, 0].max() == pytest.approx(0.9)


def test_every_seen_point_is_kept():
    front, back = row(0.0, 0.5), row(0.0, 0.3, y=0.3)
    seen = np.vstack([front, back])

    whole = PointGroups(seen).whole_object(seen)

    assert len(whole) == len(seen)
