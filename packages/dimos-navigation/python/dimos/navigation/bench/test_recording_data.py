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

import numpy as np
import pytest

from dimos.navigation.bench.recording_data import HORIZONS, columns, evidence, goals_at


def test_goals_follow_recorded_poses_and_skip_duplicate_and_distant_destinations() -> None:
    ts = np.arange(21, dtype=float)
    xy = np.zeros((21, 2))
    xy[[8, 12, 16, 20]] = [[1, 0], [1.1, 0], [0, 2], [5, 0]]

    assert HORIZONS == tuple(range(1, 17))
    expected = np.full((16, 2), np.nan)
    expected[3] = [1, 0]
    expected[11] = [0, 2]
    np.testing.assert_equal(goals_at(ts, xy)[4], expected)
    xy[5] = [0, 1]
    np.testing.assert_equal(goals_at(ts, xy)[4, 0], [0, 1])


def test_missing_future_pose_does_not_substitute_a_later_destination() -> None:
    ts = np.array([0, 1, 2, 3, 4, 8.5])
    xy = np.zeros((6, 2))
    xy[-1] = [1, 0]

    assert np.isnan(goals_at(ts, xy)).all()


def test_repeated_body_height_returns_count_once_per_scan_even_without_an_approach() -> None:
    ts = np.array([-2, -1, -0.5, -0.25, 0, 0.25, 0.5, 0.75, 1, 1.25, 2])
    points = np.array(
        [[-0.01, 1.01, 0.2], [-0.03, 1.03, 0.4], [1, 2, 0], [1, 3, 0.8]], dtype=np.float32
    )
    hits = [columns(points, 0.3)] * len(ts)

    rows = evidence(ts, np.zeros((len(ts), 2)), hits, 4)

    np.testing.assert_allclose(rows, [[-0.025, 1.025, 5, 5]])


@pytest.mark.parametrize("first, last", [(-0.75, 3), (-2, 1.5), (0.5, 3)])
def test_brief_or_late_arrivals_are_not_stationary_obstacles(first: float, last: float) -> None:
    ts = np.arange(-2, 3, 0.125)
    hit = columns(np.array([[1, 1, 0.3]], dtype=np.float32), 0.3)
    hits = [hit if first <= t <= last else hit[:0] for t in ts]

    assert not evidence(ts, np.zeros((len(ts), 2)), hits, 16).size


def test_recorded_body_crossing_overrules_even_persistent_returns() -> None:
    ts = np.arange(-2, 3, 0.25)
    xy = np.zeros((len(ts), 2))
    xy[-1] = [1, 1]
    hits = [columns(np.array([[1, 1, 0.3]], dtype=np.float32), 0.3)] * len(ts)

    assert not evidence(ts, xy, hits, 8).size
