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

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.std_msgs.Header import Header
from dimos.perception.object_map.map_correction import MapCorrection


def keyframes(*xs):
    return PoseArray(Header(0.0, "world"), [Pose(x, 0.0, 0.0) for x in xs])


def moved(correction, ts):
    return correction.at(ts)[:3, 3]


def test_nothing_moves_before_the_first_keyframe():
    np.testing.assert_allclose(MapCorrection().at(1.0), np.eye(4))


def test_only_the_old_part_of_the_map_moves():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 5.0), 2.0)

    correction.update(keyframes(0.4, 5.0, 9.0), 3.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])
    assert moved(correction, 2.5) == pytest.approx([0.0, 0.0, 0.0])
    assert moved(correction, 9.0) == pytest.approx([0.0, 0.0, 0.0])


def test_small_saved_map_in_front_is_skipped():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0), 2.0)

    correction.update(keyframes(20.0, 0.0, 1.0, 2.0), 3.0)

    assert moved(correction, 1.5) == pytest.approx([0.0, 0.0, 0.0])


def test_saved_map_after_a_missed_message_is_skipped():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0), 2.0)

    saved = np.arange(20.0, 40.0)
    correction.update(keyframes(*saved, 0.0, 1.0, 2.0, 3.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.0, 0.0, 0.0])


@pytest.mark.parametrize("known", [[0.0], [0.0, 1.0]])
def test_saved_map_from_the_same_start_is_skipped(known):
    correction = MapCorrection()
    for count in range(1, len(known) + 1):
        correction.update(keyframes(*known[:count]), float(count))

    saved = [0.0, 20.0, 21.0, 22.0, 23.0]
    correction.update(keyframes(*saved, *known, 2.0), 3.0)
    correction.update(keyframes(*saved, 0.4, *known[1:], 2.0, 3.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])


def test_missed_message_with_a_moved_start_is_not_a_saved_map():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)

    correction.update(keyframes(0.4, 1.0, 2.0, 3.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])


def test_saved_map_in_front_is_skipped():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0), 2.0)

    # The saved map covers the same route.
    saved = (0.1, 1.1, 2.1, 3.1, 4.1)
    correction.update(keyframes(*saved, 0.4, 1.0, 2.0), 3.0)
    correction.update(keyframes(*saved, 0.4, 1.0, 2.0, 3.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])
    assert moved(correction, 2.5) == pytest.approx([0.0, 0.0, 0.0])


def test_missed_message_moves_nothing():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0), 2.0)

    correction.update(keyframes(0.0, 1.0, 2.0, 3.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.0, 0.0, 0.0])


def test_late_start_uses_the_newest_keyframe():
    correction = MapCorrection()
    correction.update(keyframes(0.0, 1.0, 2.0), 5.0)

    correction.update(keyframes(0.0, 1.0, 2.5, 3.0), 6.0)

    assert moved(correction, 5.5) == pytest.approx([0.5, 0.0, 0.0])


def test_many_missed_messages_move_nothing():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0), 2.0)

    correction.update(keyframes(*range(10)), 9.0)

    assert moved(correction, 1.5) == pytest.approx([0.0, 0.0, 0.0])


@pytest.mark.parametrize(
    ("known", "after"),
    [
        ([0.0, 1.0], [0.0, 1.0, 0.0, 3.0, 4.0]),
        ([0.0], [0.0, 1.0, 0.0, 3.0]),
        ([0.0, 1.0], [0.0, 1.0, 2.0, 0.0, 1.0, 3.0]),
    ],
)
def test_returning_to_the_start_is_not_a_saved_map(known, after):
    correction = MapCorrection()
    for count in range(1, len(known) + 1):
        correction.update(keyframes(*known[:count]), float(count))
    correction.update(keyframes(*after), 5.0)

    correction.update(keyframes(0.4, *after[1:], 9.0), 6.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])


def test_saved_map_is_skipped_when_only_the_start_moved():
    correction = MapCorrection()
    correction.update(keyframes(0.0), 1.0)
    correction.update(keyframes(0.0, 1.0, 2.0), 2.0)

    saved = np.arange(20.0, 40.0)
    correction.update(keyframes(*saved, 0.4, 1.0, 2.0, 3.0, 4.0), 4.0)

    assert moved(correction, 1.5) == pytest.approx([0.4, 0.0, 0.0])
    assert moved(correction, 2.5) == pytest.approx([0.0, 0.0, 0.0])
