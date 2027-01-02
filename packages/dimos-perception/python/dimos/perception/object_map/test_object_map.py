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
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.std_msgs.Header import Header
from dimos.perception.object_map.map_correction import MapCorrection
from dimos.perception.object_map.object_map import MAX_PHOTOS, MAX_SIGHTINGS, ObjectMap, Sighting

LEFT = (0.0, 0.0, 100.0, 100.0)
RIGHT = (200.0, 0.0, 300.0, 100.0)


def sighting(ts, x, label="chair", box=LEFT):
    points = np.array([[x - 0.1, 0.0, 0.0], [x, 0.0, 0.5], [x + 0.1, 0.0, 1.0]])
    seen = Sighting(ts, label, 0.9, box, Transform.identity())
    seen.place(points, 0.0)
    return seen


@pytest.fixture
def object_map():
    return ObjectMap()


def test_near_sightings_become_one_object(object_map):
    object_map.add(sighting(1.0, 3.0))
    object_map.add(sighting(2.0, 3.4))

    [found] = object_map.objects
    assert found.center == pytest.approx([3.2, 0.0, 0.5])
    assert found.size == pytest.approx([0.2, 0.0, 1.0])


def test_far_sightings_stay_separate(object_map):
    object_map.add(sighting(1.0, 3.0))
    object_map.add(sighting(2.0, 4.0))

    assert [found.id for found in object_map.objects] == [0, 1]


def test_most_common_label_wins(object_map):
    for ts, label in ((1.0, "couch"), (2.0, "chair"), (3.0, "chair")):
        object_map.add(sighting(ts, 3.0, label))

    assert [found.label for found in object_map.objects] == ["chair"]


def test_two_boxes_in_one_photo_stay_separate(object_map):
    object_map.add(sighting(1.0, 3.0, box=LEFT))
    object_map.add(sighting(1.0, 3.4, box=RIGHT))

    assert len(object_map.objects) == 2


def test_same_box_with_two_labels_is_one_object(object_map):
    object_map.add(sighting(1.0, 3.0, "couch"))
    object_map.add(sighting(1.0, 3.0, "chair"))

    assert len(object_map.objects) == 1


def test_box_inside_another_is_one_object(object_map):
    object_map.add(sighting(1.0, 3.0, box=LEFT))
    object_map.add(sighting(1.0, 3.0, box=(20.0, 20.0, 60.0, 60.0)))

    assert len(object_map.objects) == 1


def test_better_points_move_the_object(object_map):
    seen = sighting(1.0, 3.0)
    object_map.add(seen)

    seen.place(np.array([[3.5, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert object_map.objects[0].center == pytest.approx([3.5, 0.0, 0.5])


def test_objects_that_meet_are_joined(object_map):
    first, second = sighting(1.0, 3.0), sighting(2.0, 4.0)
    object_map.add(first)
    object_map.add(second)

    second.place(np.array([[3.1, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    [found] = object_map.objects
    assert found.id == 0
    assert list(found.sightings) == [first, second]


def test_sighting_that_moves_away_becomes_its_own_object(object_map):
    seen = [sighting(ts, 3.0) for ts in (1.0, 2.0, 3.0)]
    for each in seen:
        object_map.add(each)

    seen[2].place(np.array([[6.0, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert [found.center[0] for found in object_map.objects] == pytest.approx([3.0, 6.0])


def test_object_moves_with_the_map(object_map):
    object_map.add(sighting(1.0, 3.0))
    correction = MapCorrection()
    correction.update(PoseArray(Header(1.0, "world"), [Pose(0.0, 0.0, 0.0)]), 1.0)
    correction.update(
        PoseArray(Header(2.0, "world"), [Pose(0.0, 0.7, 0.0), Pose(1.0, 0.0, 0.0)]), 2.0
    )

    object_map.move(correction)

    assert object_map.objects[0].center == pytest.approx([3.0, 0.7, 0.5])


def test_box_turns_with_the_walls(object_map):
    yaw = np.radians(30)
    corners = np.array([[x, y, 0.5] for x in (-1.0, 1.0) for y in (-0.2, 0.2)])
    turn = Rotation.from_euler("z", yaw).as_matrix()
    seen = Sighting(1.0, "couch", 0.9, LEFT, Transform.identity())
    seen.place(corners @ turn.T + [3.0, 0.0, 0.0], yaw)

    object_map.add(seen)

    [found] = object_map.objects
    assert found.yaw == pytest.approx(yaw)
    assert found.center == pytest.approx([3.0, 0.0, 0.5])
    assert found.size == pytest.approx([2.0, 0.4, 0.0])


def test_neighbors_stay_apart_when_the_map_moves(object_map):
    for ts, x in ((1.0, 3.0), (2.0, 4.0)):
        object_map.add(sighting(ts, x))
    correction = MapCorrection()
    correction.update(PoseArray(Header(1.0, "world"), [Pose(0.0, 0.0, 0.0)]), 1.0)
    correction.update(
        PoseArray(Header(3.0, "world"), [Pose(1.0, 0.0, 0.0), Pose(5.0, 0.0, 0.0)]), 3.0
    )

    object_map.move(correction)

    assert [found.center[0] for found in object_map.objects] == pytest.approx([4.0, 5.0])


def test_two_labels_in_one_photo_count_as_one_photo(object_map):
    object_map.add(sighting(1.0, 3.0, "couch"))
    object_map.add(sighting(1.0, 3.0, "chair"))

    assert object_map.objects[0].photos() == 1


def test_joined_objects_keep_the_older_id(object_map):
    seen = [sighting(1.0, 3.0), sighting(2.0, 3.0), sighting(3.0, 4.0)]
    for each in seen:
        object_map.add(each)

    for each in seen:
        each.place(np.array([[3.4, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert [found.id for found in object_map.objects] == [0]


def test_even_split_keeps_the_id_on_one_side(object_map):
    seen = [sighting(1.0, 3.0), sighting(2.0, 3.0)]
    # Sightings can arrive out of order.
    for each in reversed(seen):
        object_map.add(each)

    seen[1].place(np.array([[6.0, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert [(found.id, found.center[0]) for found in object_map.objects] == [(0, 3.0), (1, 6.0)]


def test_neighbors_stay_apart_after_many_photos(object_map):
    object_map.add(sighting(0.0, 3.0))
    object_map.add(sighting(0.0, 3.5, box=RIGHT))
    for ts in range(1, 2 * MAX_SIGHTINGS):
        object_map.add(sighting(float(ts), 3.0))

    object_map.objects[0].sightings[-1].place(np.array([[3.4, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert [found.id for found in object_map.objects] == [1, 0]


def test_cleared_map_never_reuses_an_id(object_map):
    object_map.add(sighting(1.0, 3.0))

    object_map.clear()
    object_map.add(sighting(2.0, 3.0))

    assert [found.id for found in object_map.objects] == [1]


def test_joined_objects_remember_both_sets_of_photos(object_map):
    first, second = sighting(1.0, 3.0), sighting(2.0, 4.0)
    object_map.add(first)
    object_map.add(second)
    second.place(np.array([[3.2, 0.0, 0.5]]), 0.0)
    object_map.refresh()
    assert [found.photos() for found in object_map.objects] == [2]

    object_map.add(sighting(2.0, 3.1, box=RIGHT))

    assert [found.photos() for found in object_map.objects] == [2, 1]


def test_stray_photo_no_longer_counts(object_map):
    moving = sighting(2.0, 3.0)
    for each in (sighting(1.0, 3.0), moving):
        object_map.add(each)

    moving.place(np.array([[8.0, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert [found.photos() for found in object_map.objects] == [1, 1]


def test_photo_history_has_a_limit(object_map):
    for ts in range(MAX_PHOTOS + 5):
        object_map.add(sighting(float(ts), 3.0))

    assert [found.photos() for found in object_map.objects] == [MAX_PHOTOS]


def test_sighting_older_than_the_history_can_leave(object_map):
    old = sighting(0.0, 9.0)
    for each in (old, sighting(0.1, 9.0), sighting(0.2, 9.0)):
        object_map.add(each)
    for ts in range(1, MAX_PHOTOS + 1):
        object_map.add(sighting(float(ts), 3.0))
    old.place(np.array([[3.0, 0.0, 0.5]]), 0.0)
    object_map.refresh()
    assert [found.photos() for found in object_map.objects] == [MAX_PHOTOS, 2]

    old.place(np.array([[9.0, 0.0, 0.5]]), 0.0)
    object_map.refresh()

    assert sorted(found.photos() for found in object_map.objects) == [3, MAX_PHOTOS]
