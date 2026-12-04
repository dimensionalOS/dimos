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

from pathlib import Path

import numpy as np

from dimos.mapping.metric.demo_fuse_surface import write_viewer
from dimos.mapping.metric.fragments import (
    IOU_MIN,
    MIN_POINTS,
    PERSISTENT_OBSERVATIONS,
    DepthIndex,
    FragmentSet,
    LocalObjectFront,
    ObjectFront,
    is_background_surface,
    keep_largest_masks,
    lift_mask,
    paint_mesh,
    promote_instances,
    unproject_depth,
)
from dimos.mapping.metric.surface import FusedSurface

_INTRINSIC = np.array(
    [[10.0, 0.0, 2.0, 0.0], [0.0, 10.0, 1.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
)
_POSE = np.array(
    [[1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
)


def _box(origin: tuple[float, float, float], size: tuple[float, float, float]) -> np.ndarray:
    axes = [np.arange(origin[axis], origin[axis] + size[axis], 0.02) for axis in range(3)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)
    return grid.reshape(-1, 3)


def test_lift_puts_the_masked_depth_pixel_in_front_of_the_camera() -> None:
    depth = np.zeros((4, 5), dtype=np.float32)
    depth[1, 2] = 2.0
    depth[0, 0] = 0.2
    depth[3, 4] = 6.0
    mask = np.zeros((4, 5), dtype=bool)
    mask[1, 2] = True

    points = lift_mask(mask, depth, _INTRINSIC, _INTRINSIC, _POSE)

    assert points.shape == (1, 3)
    assert np.allclose(points[0], [1.0, 0.0, 2.0])


def test_unproject_keeps_the_depth_pixel_in_front_of_the_camera() -> None:
    depth = np.zeros((4, 5), dtype=np.float32)
    depth[1, 2] = 2.0
    depth[0, 0] = 0.2
    depth[3, 4] = 6.0

    points = unproject_depth(depth, _INTRINSIC, _POSE)

    assert points.shape == (1, 3)
    assert np.allclose(points[0], [1.0, 0.0, 2.0])


def test_a_mask_inside_a_larger_one_is_dropped() -> None:
    big = np.zeros((40, 40), dtype=bool)
    big[:20, :20] = True
    inner = np.zeros((40, 40), dtype=bool)
    inner[2:8, 2:8] = True
    other = np.zeros((40, 40), dtype=bool)
    other[30:38, 30:38] = True

    kept = keep_largest_masks([inner, other, big], min_pixels=1)

    assert [int(mask.sum()) for mask in kept] == [400, 64]


def test_floor_and_wall_are_not_objects_and_a_chair_is() -> None:
    floor = _box((0.0, 0.0, 0.0), (2.0, 2.0, 0.04))
    wall = _box((0.0, 0.0, 0.0), (0.04, 2.0, 1.5))
    diagonal = _box((0.0, 0.0, 0.0), (0.04, 2.0, 1.5))
    diagonal = diagonal @ np.array([[0.7, 0.7, 0.0], [-0.7, 0.7, 0.0], [0.0, 0.0, 1.0]])
    chair = _box((0.0, 0.0, 0.4), (0.5, 0.5, 0.5))

    assert is_background_surface(floor, 0.0)
    assert is_background_surface(wall, 0.0)
    assert is_background_surface(diagonal, 0.0)
    assert not is_background_surface(chair, 0.0)


def test_the_same_chair_merges_and_the_next_chair_does_not() -> None:
    chair = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.5))
    other = _box((2.0, 0.0, 0.4), (0.4, 0.4, 0.5))
    fragments = FragmentSet()

    fragments.add(chair, np.array([1.0, 0.0]))
    fragments.add(chair + np.array([0.01, 0.0, 0.0]), np.array([1.0, 0.0]))
    fragments.add(other, np.array([0.0, 1.0]))

    assert len(fragments.fragments) == 2
    assert fragments.fragments[0].obs_count == 2
    assert fragments.fragments[1].obs_count == 1


def test_a_tie_keeps_the_fragment_whose_feature_matches() -> None:
    left = _box((0.0, 0.0, 0.0), (0.4, 0.4, 0.4))
    right = _box((1.0, 0.0, 0.0), (0.4, 0.4, 0.4))
    both = np.vstack((left[: len(left) // 2], right[: len(right) // 2]))
    fragments = FragmentSet()
    fragments.add(left, np.array([1.0, 0.0]))
    fragments.add(right, np.array([0.0, 1.0]))

    fragments.add(both, np.array([1.0, 0.0]))

    assert len(fragments.fragments) == 2
    assert fragments.fragments[0].obs_count == 2
    assert fragments.fragments[1].obs_count == 1


def test_volume_iou_keeps_a_small_cloud_out_of_a_large_one() -> None:
    room = _box((0.0, 0.0, 0.0), (1.0, 1.0, 0.4))
    table = _box((0.2, 0.2, 0.1), (0.2, 0.2, 0.04))
    fragments = FragmentSet(score="iou", peel=False, min_overlap=IOU_MIN)

    fragments.add(room)
    fragments.add(table)

    assert len(fragments.fragments) == 2


def test_volume_iou_merges_the_same_chair() -> None:
    chair = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.5))
    fragments = FragmentSet(score="iou", peel=False, min_overlap=IOU_MIN)

    fragments.add(chair)
    fragments.add(chair + np.array([0.01, 0.0, 0.0]))

    assert len(fragments.fragments) == 1
    assert fragments.fragments[0].obs_count == 2


def test_each_fragment_hangs_on_the_nearest_place() -> None:
    fragments = FragmentSet()
    fragments.add(_box((0.0, 0.0, 0.0), (0.2, 0.2, 0.2)))
    fragments.add(_box((2.0, 0.0, 0.0), (0.2, 0.2, 0.2)))

    fragments.assign_places(np.array([[0.1, 0.1, 0.1], [2.1, 0.1, 0.1]]))

    assert fragments.fragments[0].place == 0
    assert fragments.fragments[1].place == 1


def test_a_short_wall_strip_is_background_and_a_table_is_not() -> None:
    wall = _box((0.0, 0.0, 0.8), (0.04, 2.0, 0.3))
    table = _box((0.0, 0.0, 0.7), (1.2, 0.6, 0.04))

    assert is_background_surface(wall, 0.0)
    assert not is_background_surface(table, 0.0)


def test_a_wall_sheet_is_dropped_and_the_table_in_front_of_it_stays() -> None:
    wall = _box((0.0, 0.0, 0.0), (0.04, 2.0, 1.6))
    table = _box((0.15, 0.4, 0.7), (0.8, 0.6, 0.04))
    fragments = FragmentSet(peel=True)

    fragments.add(wall)
    fragments.add(np.vstack((wall, table)))

    assert len(fragments.fragments) == 1
    assert fragments.fragments[0].points[:, 0].min() > 0.05


def test_overlay_colors_the_mesh_vertex_on_the_fragment() -> None:
    fragments = FragmentSet()
    fragments.add(_box((0.0, 0.0, 0.0), (0.1, 0.1, 0.1)))
    vertices = np.array([[0.03, 0.0, 0.0], [1.0, 0.0, 0.0]])

    colors, painted = paint_mesh(vertices, fragments.fragments)

    assert painted[0] == 255
    assert painted[1] == 0
    assert int(colors[0].sum()) > 0
    assert colors[1].sum() == 0


def test_fifteen_observations_promote_and_fourteen_do_not() -> None:
    chair = _box((0.0, 0.0, 0.5), (0.2, 0.2, 0.2))
    table = _box((2.0, 0.0, 0.5), (0.2, 0.2, 0.2))
    surface = np.vstack((chair, table))
    instances = np.concatenate(
        (np.zeros(len(chair), dtype=np.int64), np.ones(len(table), dtype=np.int64))
    )
    frames: list[tuple[np.ndarray, np.ndarray, int]] = []
    for index in range(PERSISTENT_OBSERVATIONS - 1):
        pose = np.eye(4)
        pose[0, 3] = float(index)
        frames.append((np.vstack((chair, table)), pose, index))
    last = np.eye(4)
    last[0, 3] = float(PERSISTENT_OBSERVATIONS - 1)
    frames.append((chair, last, PERSISTENT_OBSERVATIONS - 1))

    promoted, counts = promote_instances(surface, instances, frames)

    assert [item.instance for item in promoted] == [0]
    assert promoted[0].obs_count == PERSISTENT_OBSERVATIONS
    assert promoted[0].first_frame == 0
    assert promoted[0].first_pose[0, 3] == 0.0
    assert counts.tolist() == [PERSISTENT_OBSERVATIONS, PERSISTENT_OBSERVATIONS - 1]


def test_the_instance_that_reaches_fifteen_first_gets_the_lower_id() -> None:
    left = _box((0.0, 0.0, 0.5), (0.2, 0.2, 0.2))
    right = _box((2.0, 0.0, 0.5), (0.2, 0.2, 0.2))
    surface = np.vstack((left, right))
    instances = np.concatenate(
        (np.zeros(len(left), dtype=np.int64), np.ones(len(right), dtype=np.int64))
    )
    frames: list[tuple[np.ndarray, np.ndarray, int]] = []
    for index in range(PERSISTENT_OBSERVATIONS):
        frames.append((right, np.eye(4), index))
    for index in range(PERSISTENT_OBSERVATIONS):
        frames.append((left, np.eye(4), PERSISTENT_OBSERVATIONS + index))

    promoted, _counts = promote_instances(surface, instances, frames)

    assert [item.instance for item in promoted] == [1, 0]
    assert promoted[0].first_frame == 0
    assert promoted[1].first_frame == PERSISTENT_OBSERVATIONS


def test_local_patch_preserves_context_geometry_and_unrelated_tracks() -> None:
    front = LocalObjectFront()
    left = _box((-0.4, 0.0, 0.4), (0.4, 0.2, 0.2))
    right = _box((0.1, 0.0, 0.4), (0.2, 0.2, 0.2))
    unrelated = left + np.array([3.0, 0, 0])
    original = np.vstack((left, unrelated))
    labels = np.repeat([0, 1], [len(left), len(unrelated)])
    front.retarget_patch(original, labels, labels, lambda pts: np.ones(len(pts), dtype=bool))
    front.observe(original, np.eye(4), 1)

    patch = np.vstack((left, right))
    patch_labels = np.full(len(patch), 7)
    changed = front.retarget_patch(patch, patch_labels, patch_labels, lambda pts: pts[:, 0] > 0)

    assert changed == [0]
    assert len(front.tracks) == 2
    np.testing.assert_array_equal(front.tracks[0].points, patch)
    np.testing.assert_array_equal(front.tracks[1].points, unrelated)
    assert [(track.active, track.obs_count) for track in front.tracks] == [(True, 1), (True, 1)]


def test_retarget_matches_many_tracks_by_voxel_votes() -> None:
    front = ObjectFront()
    clouds = [_box((float(index) * 2.0, 0.0, 0.4), (0.3, 0.3, 0.3)) for index in range(40)]
    surface = np.vstack(clouds)
    labels = np.concatenate(
        [np.full(len(cloud), index, dtype=np.int64) for index, cloud in enumerate(clouds)]
    )
    front.retarget(surface, labels)
    for index, cloud in enumerate(clouds):
        front.observe(cloud, np.eye(4), index)
    # Same geometry, shuffled OneFormer integers.
    order = list(range(39, -1, -1))
    relabeled = np.concatenate(
        [np.full(len(clouds[index]), rank, dtype=np.int64) for rank, index in enumerate(order)]
    )
    shuffled = np.vstack([clouds[index] for index in order])

    front.retarget(shuffled, relabeled)

    assert len(front.tracks) == 40
    assert sum(track.active for track in front.tracks) == 40
    assert all(track.obs_count == 1 for track in front.tracks)


def test_a_new_cut_keeps_the_count_and_ignores_the_instance_number() -> None:
    chair = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.8))
    table = _box((2.0, 0.0, 0.4), (0.4, 0.4, 0.4))
    front = ObjectFront()
    front.retarget(chair, np.zeros(len(chair), dtype=np.int64))
    pose = np.eye(4)
    pose[0, 3] = 3.0
    for frame in range(4):
        front.observe(chair, pose, frame)
    both = np.vstack((chair, table))
    labels = np.concatenate(
        (np.full(len(chair), 7, dtype=np.int64), np.full(len(table), 2, dtype=np.int64))
    )

    front.retarget(both, labels)

    assert len(front.tracks) == 2
    kept = next(track for track in front.tracks if track.obs_count == 4)
    fresh = next(track for track in front.tracks if track.obs_count == 0)
    assert kept.first_frame == 0
    assert kept.first_pose[0, 3] == 3.0
    assert kept.persistent_id < 0
    assert len(fresh.points) == len(table)


def test_an_unpromoted_count_stays_parked_until_a_later_cut_matches() -> None:
    chair = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.8))
    other = _box((3.0, 0.0, 0.4), (0.4, 0.4, 0.8))
    front = ObjectFront()
    front.retarget(chair, np.zeros(len(chair), dtype=np.int64))
    front.observe(chair, np.eye(4), 0)

    front.retarget(other, np.zeros(len(other), dtype=np.int64))

    parked = next(track for track in front.tracks if track.obs_count == 1)
    assert not parked.active
    front.observe(chair, np.eye(4), 1)
    assert parked.obs_count == 1

    front.retarget(chair, np.zeros(len(chair), dtype=np.int64))

    kept = next(track for track in front.tracks if track.obs_count == 1)
    assert kept.active
    front.observe(chair, np.eye(4), 2)
    assert kept.obs_count == 2


def test_a_cut_reads_earlier_depth_from_the_voxel_index() -> None:
    early = _box((0.0, 0.0, 0.4), (0.2, 0.2, 0.2))
    full = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.8))
    index = DepthIndex()
    first = np.eye(4)
    first[0, 3] = 4.0
    for frame in range(PERSISTENT_OBSERVATIONS):
        pose = first if frame == 0 else np.eye(4)
        index.add(early, pose, frame * 6)
    front = ObjectFront()
    front.retarget(full, np.zeros(len(full), dtype=np.int64))

    front.refresh(index)

    assert front.tracks[0].obs_count == PERSISTENT_OBSERVATIONS
    assert front.tracks[0].persistent_id == 0
    assert front.tracks[0].first_frame == 0
    assert front.tracks[0].first_pose[0, 3] == 4.0
    assert index.tally_many([full], min_points=MIN_POINTS)[0][0] == PERSISTENT_OBSERVATIONS


def test_fifteen_frames_keep_the_id_when_a_later_cut_misses_it() -> None:
    chair = _box((0.0, 0.0, 0.4), (0.4, 0.4, 0.8))
    front = ObjectFront()
    front.retarget(chair, np.zeros(len(chair), dtype=np.int64))
    first = np.eye(4)
    first[1, 3] = 2.0
    for frame in range(PERSISTENT_OBSERVATIONS - 1):
        pose = first if frame == 0 else np.eye(4)
        front.observe(chair, pose, frame * 6)
    assert front.tracks[0].persistent_id < 0

    front.observe(chair, np.eye(4), 100)

    assert front.tracks[0].persistent_id == 0
    assert front.tracks[0].obs_count == PERSISTENT_OBSERVATIONS
    assert front.tracks[0].first_frame == 0
    assert front.tracks[0].first_pose[1, 3] == 2.0
    front.retarget(np.zeros((0, 3)), np.zeros(0, dtype=np.int64))
    assert len(front.tracks) == 1
    assert front.tracks[0].persistent_id == 0


def test_viewer_writes_the_fragment_checkbox(tmp_path: Path) -> None:
    surface = FusedSurface(
        vertices=np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
        triangles=np.array([[0, 1, 2]]),
        trajectory=np.array([[0.0, 0.0, 1.0]]),
        colors=np.ones((3, 3)),
    )
    path = tmp_path / "viewer.html"

    write_viewer(
        surface,
        path,
        "fragments",
        fragment_colors=np.array([[255, 0, 0], [0, 0, 0], [0, 0, 0]], dtype=np.uint8),
        fragment_on=np.array([255, 0, 0], dtype=np.uint8),
        fragment_count=1,
    )

    html = path.read_text(encoding="utf-8")
    assert 'id="show-fragment"' in html
    assert 'id="show-unmerged"' in html
    assert "__FRAGMENT_" not in html
    assert "__RAW_" not in html
    assert "__IOU_" not in html
    assert "__OF_" not in html
    assert 'id="show-of"' in html
    assert "const fragmentCount = 1;" in html
    assert "const rawCount = 0;" in html
    assert "const iouCount = 0;" in html
    assert "const ofCount = 0;" in html

    write_viewer(
        surface,
        path,
        "fragments",
        raw_colors=np.array([[0, 0, 255], [0, 0, 0], [0, 0, 0]], dtype=np.uint8),
        raw_on=np.array([255, 0, 0], dtype=np.uint8),
        raw_count=4,
    )
    html = path.read_text(encoding="utf-8")
    assert "const rawCount = 4;" in html
    assert "__RAW_" not in html
