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

from collections.abc import Callable
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.mapping.metric.sync import SceneSync, SyncedFrame
from dimos.mapping.metric.window import (
    FIVE_HZ_STRIDE,
    Block,
    _drop_unwalkable,
    block_neighbors,
    build_window,
)

_INTRINSIC = "50 0 16 0\n0 50 16 0\n0 0 1 0\n0 0 0 1\n"


def _scene(root: Path, poses: list[str], depth_mm: int = 1000) -> None:
    (root / "intrinsic_color.txt").write_text(_INTRINSIC)
    (root / "intrinsic_depth.txt").write_text(_INTRINSIC)
    color = np.zeros((32, 32, 3), dtype=np.uint8)
    depth = np.full((32, 32), depth_mm, dtype=np.uint16)
    for index, pose in enumerate(poses):
        cv2.imwrite(str(root / f"{index:06d}-rgb.png"), color)
        cv2.imwrite(str(root / f"{index:06d}-depth.png"), depth)
        (root / f"{index:06d}.txt").write_text(pose)


def test_window_surface_sits_in_front_of_the_camera(tmp_path: Path) -> None:
    _scene(tmp_path, ["1 0 0 1\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"])

    with SceneSync(tmp_path) as scene:
        window = build_window(scene, voxel_length_m=0.05, stride=1, block_count=200)

    assert window.trajectory.tolist() == [[1.0, 0.0, 0.0]]
    assert len(window.archived_vertices) == 0
    assert abs(float(np.median(window.active_vertices[:, 0])) - 1.0) < 0.15
    assert abs(float(np.median(window.active_vertices[:, 2])) - 1.0) < 0.15


def test_after_each_frame_the_current_mesh_is_available(tmp_path: Path) -> None:
    _scene(tmp_path, ["1 0 0 1\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"])
    calls: list[tuple[int, int, int, int]] = []

    def after(
        index: int,
        total: int,
        frame: SyncedFrame,
        mesh: Callable[[], tuple[NDArray[np.float64], NDArray[np.int32], NDArray[np.float64]]],
    ) -> None:
        vertices, _triangles, colors = mesh()
        calls.append((index, total, frame.index, len(vertices)))
        assert len(colors) == len(vertices)

    with SceneSync(tmp_path) as scene:
        window = build_window(
            scene, voxel_length_m=0.05, stride=1, block_count=200, after_frame=after
        )

    assert calls == [(0, 1, 0, len(window.active_vertices))]


def test_local_mesh_reads_fused_blocks_without_the_rest_of_the_window(tmp_path: Path) -> None:
    _scene(
        tmp_path,
        ["1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n", "1 0 0 4\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"],
    )
    snapshots = []

    def after(
        index: int,
        total: int,
        frame: SyncedFrame,
        depth: NDArray[np.uint16],
        touched: set[Block],
        block_size: float,
        mesh: Callable[
            [set[Block]], tuple[NDArray[np.float64], NDArray[np.int32], NDArray[np.float64]]
        ],
    ) -> None:
        vertices, _, _ = mesh(block_neighbors(touched))
        snapshots.append(vertices)

    with SceneSync(tmp_path) as scene:
        window = build_window(
            scene, voxel_length_m=0.05, stride=1, block_count=200, after_blocks=after
        )

    assert len(snapshots) == 2
    assert np.max(snapshots[0][:, 0]) < 1.0
    assert np.min(snapshots[1][:, 0]) > 3.0
    assert set(map(tuple, np.vstack(snapshots))) == set(map(tuple, window.active_vertices))


def test_window_keeps_rgb_sampled_on_depth(tmp_path: Path) -> None:
    _scene(tmp_path, ["1 0 0 1\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"])
    color = np.zeros((32, 32, 3), dtype=np.uint8)
    color[:, :] = (0, 0, 255)
    cv2.imwrite(str(tmp_path / "000000-rgb.png"), color)

    with SceneSync(tmp_path) as scene:
        window = build_window(scene, voxel_length_m=0.05, stride=1, block_count=200)

    median = np.median(window.active_colors, axis=0)
    assert median[0] > 0.9
    assert median[1] < 0.1
    assert median[2] < 0.1


def test_blocks_past_eight_meters_move_to_the_archive(tmp_path: Path) -> None:
    _scene(
        tmp_path,
        [
            "1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n",
            "1 0 0 12\n0 1 0 0\n0 0 1 0\n0 0 0 1\n",
        ],
    )

    with SceneSync(tmp_path) as scene:
        window = build_window(scene, voxel_length_m=0.05, stride=1, block_count=400)

    assert len(window.archived_vertices) > 0
    assert float(np.median(window.archived_vertices[:, 0])) < 3.0
    assert float(np.median(window.active_vertices[:, 0])) > 8.0


def test_one_wall_has_no_skeleton(tmp_path: Path) -> None:
    # One plane has a single closest surface, so it is not a place.
    _scene(tmp_path, ["0 0 1 0\n0 1 0 0\n-1 0 0 0\n0 0 0 1\n"], depth_mm=2000)

    with SceneSync(tmp_path) as scene:
        window = build_window(
            scene,
            voxel_length_m=0.05,
            stride=1,
            block_count=200,
            clearance_m=0.3,
            place_spacing_m=0.4,
        )

    assert len(window.places) == 0
    assert len(window.edges) == 0
    assert len(window.archived_places) == 0


def test_edge_under_a_table_is_removed() -> None:
    places = np.array([[0.0, 0.0, 0.2], [1.0, 0.0, 0.2]], dtype=np.float64)
    edges = np.array([[0, 1]], dtype=np.int32)
    vertices = np.array(
        [[0.2, -0.2, 0.7], [0.8, -0.2, 0.7], [0.8, 0.2, 0.7], [0.2, 0.2, 0.7]],
        dtype=np.float64,
    )
    triangles = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32)

    kept_places, kept_edges = _drop_unwalkable(vertices, triangles, places, edges)

    assert len(kept_places) == 2
    assert kept_edges.tolist() == []


def test_open_edge_above_the_floor_stays() -> None:
    places = np.array([[0.0, 0.0, 0.2], [0.5, 0.0, 0.2]], dtype=np.float64)
    edges = np.array([[0, 1]], dtype=np.int32)
    vertices = np.array(
        [[-0.2, -0.2, 0.0], [0.8, -0.2, 0.0], [0.8, 0.2, 0.0], [-0.2, 0.2, 0.0]],
        dtype=np.float64,
    )
    triangles = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32)

    kept_places, kept_edges = _drop_unwalkable(vertices, triangles, places, edges)

    assert len(kept_places) == 2
    assert kept_edges.tolist() == [[0, 1]]


def test_five_hz_stride_keeps_every_sixth_pose(tmp_path: Path) -> None:
    poses = [f"1 0 0 {index}\n0 1 0 0\n0 0 1 0\n0 0 0 1\n" for index in range(7)]
    _scene(tmp_path, poses)

    with SceneSync(tmp_path) as scene:
        window = build_window(scene, stride=FIVE_HZ_STRIDE, voxel_length_m=0.05, block_count=400)

    assert window.trajectory[:, 0].tolist() == [0.0, 6.0]
