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
from numpy.typing import NDArray

from dimos.mapping.metric.places import extract_places

_STEP = 0.05


def _face(
    axis: int,
    value: float,
    a: NDArray[np.float64],
    b: NDArray[np.float64],
) -> NDArray[np.float64]:
    aa, bb = np.meshgrid(a, b, indexing="ij")
    points = np.zeros((aa.size, 3), dtype=np.float64)
    free_axes = [number for number in range(3) if number != axis]
    points[:, axis] = value
    points[:, free_axes[0]] = aa.ravel()
    points[:, free_axes[1]] = bb.ravel()
    return points


def _box(
    low: tuple[float, float, float],
    high: tuple[float, float, float],
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Closed box surface, and rays that fill its interior."""
    xs = np.arange(low[0], high[0] + _STEP, _STEP)
    ys = np.arange(low[1], high[1] + _STEP, _STEP)
    zs = np.arange(low[2], high[2] + _STEP, _STEP)
    surface = np.vstack(
        [
            _face(2, low[2], xs, ys),
            _face(2, high[2], xs, ys),
            _face(1, low[1], xs, zs),
            _face(1, high[1], xs, zs),
            _face(0, low[0], ys, zs),
            _face(0, high[0], ys, zs),
        ]
    )
    inner_x = np.arange(low[0] + _STEP, high[0], _STEP)
    inner_y = np.arange(low[1] + _STEP, high[1], _STEP)
    inner_z = np.arange(low[2] + _STEP, high[2], _STEP)
    xx, zz = np.meshgrid(inner_x, inner_z, indexing="ij")
    along_y = np.stack(
        [
            np.stack((xx.ravel(), np.full(xx.size, inner_y[0]), zz.ravel()), axis=1),
            np.stack((xx.ravel(), np.full(xx.size, inner_y[-1]), zz.ravel()), axis=1),
        ],
        axis=1,
    )
    xx, yy = np.meshgrid(inner_x, inner_y, indexing="ij")
    along_z = np.stack(
        [
            np.stack((xx.ravel(), yy.ravel(), np.full(xx.size, inner_z[0])), axis=1),
            np.stack((xx.ravel(), yy.ravel(), np.full(xx.size, inner_z[-1])), axis=1),
        ],
        axis=1,
    )
    return surface, np.concatenate((along_y, along_z), axis=0)


def test_places_lie_on_the_medial_axis() -> None:
    surface, segments = _box((0.0, 0.0, 0.0), (4.0, 2.0, 2.0))

    places, edges, archived = extract_places(
        surface,
        segments,
        np.array([2.0, 1.0, 1.0]),
        clearance_m=0.3,
        window_radius_m=8.0,
        merge_m=0.4,
    )

    assert len(archived) == 0
    assert len(places) >= 2
    assert _pieces(len(places), edges) == 1
    assert float(places[:, 0].max() - places[:, 0].min()) > 0.8
    assert np.all(np.abs(places[:, 1] - 1.0) < 0.3)
    assert np.all(np.abs(places[:, 2] - 1.0) < 0.3)


def test_one_plane_is_not_a_skeleton() -> None:
    xs = np.arange(0.0, 3.0, _STEP)
    ys = np.arange(0.0, 3.0, _STEP)
    surface = _face(2, 0.0, xs, ys)
    xx, yy = np.meshgrid(xs[1:-1], ys[1:-1], indexing="ij")
    starts = np.stack((xx.ravel(), yy.ravel(), np.full(xx.size, 0.2)), axis=1)
    ends = np.stack((xx.ravel(), yy.ravel(), np.full(xx.size, 1.5)), axis=1)
    segments = np.stack((starts, ends), axis=1)

    places, edges, archived = extract_places(
        surface,
        segments,
        np.array([1.5, 1.5, 1.0]),
        clearance_m=0.3,
        window_radius_m=8.0,
    )

    assert len(places) == 0
    assert len(edges) == 0
    assert len(archived) == 0


def test_edge_does_not_cross_a_wall() -> None:
    left_surface, left_rays = _box((0.0, 0.0, 0.0), (4.0, 2.0, 2.0))
    right_surface, right_rays = _box((4.6, 0.0, 0.0), (8.6, 2.0, 2.0))
    ys = np.arange(0.0, 2.0 + _STEP, _STEP)
    zs = np.arange(0.0, 2.0 + _STEP, _STEP)
    wall = _face(0, 4.3, ys, zs)
    surface = np.vstack((left_surface, right_surface, wall))
    segments = np.concatenate((left_rays, right_rays), axis=0)

    places, edges, _archived = extract_places(
        surface,
        segments,
        np.array([0.9, 1.0, 1.0]),
        clearance_m=0.3,
        window_radius_m=20.0,
        merge_m=0.4,
    )

    assert len(places) >= 2
    for start, end in edges:
        left = places[start, 0] < 4.3 and places[end, 0] < 4.3
        right = places[start, 0] > 4.3 and places[end, 0] > 4.3
        assert left or right


def test_bent_free_space_is_one_graph() -> None:
    horizontal, rays_h = _box((0.0, 0.0, 0.0), (4.0, 2.0, 2.0))
    vertical, rays_v = _box((2.0, 2.0, 0.0), (4.0, 6.0, 2.0))
    surface = np.vstack((_without_joint(horizontal), _without_joint(vertical)))
    xs = np.arange(2.2, 3.8, 0.1)
    zs = np.arange(0.2, 1.8, 0.1)
    xx, zz = np.meshgrid(xs, zs, indexing="ij")
    joint = np.stack(
        (
            np.stack((xx.ravel(), np.full(xx.size, 1.5), zz.ravel()), axis=1),
            np.stack((xx.ravel(), np.full(xx.size, 2.5), zz.ravel()), axis=1),
        ),
        axis=1,
    )
    segments = np.concatenate((rays_h, rays_v, joint), axis=0)

    places, edges, _archived = extract_places(
        surface,
        segments,
        np.array([1.0, 1.0, 1.0]),
        clearance_m=0.3,
        window_radius_m=20.0,
        merge_m=0.4,
    )

    assert np.any(places[:, 0] < 1.5)
    assert np.any(places[:, 1] > 3.0)
    assert _pieces(len(places), edges) == 1


def _without_joint(points: NDArray[np.float64]) -> NDArray[np.float64]:
    opening = np.isclose(points[:, 1], 2.0) & (points[:, 0] >= 2.0) & (points[:, 0] <= 4.0)
    return points[~opening]


def _pieces(count: int, edges: NDArray[np.int32]) -> int:
    parent = list(range(count))

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for start, end in edges:
        left, right = find(int(start)), find(int(end))
        if left != right:
            parent[left] = right
    return len({find(index) for index in range(count)})


def test_places_outside_the_window_are_archived() -> None:
    surface, segments = _box((0.0, 0.0, 0.0), (16.0, 2.0, 2.0))

    places, _edges, archived = extract_places(
        surface,
        segments,
        np.array([1.0, 1.0, 1.0]),
        clearance_m=0.3,
        window_radius_m=8.0,
        merge_m=0.4,
    )

    assert len(places) >= 1
    assert len(archived) >= 1
    assert float(np.linalg.norm(places - np.array([1.0, 1.0, 1.0]), axis=1).max()) <= 8.0
    assert float(np.linalg.norm(archived - np.array([1.0, 1.0, 1.0]), axis=1).min()) > 8.0
