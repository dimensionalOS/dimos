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

import cv2
import numpy as np

from dimos.mapping.metric.surface import FIVE_HZ_STRIDE, color_on_depth, fuse_surface
from dimos.mapping.metric.sync import SceneSync

_INTRINSIC = "50 0 16 0\n0 50 16 0\n0 0 1 0\n0 0 0 1\n"


def _scene(root: Path, poses: list[str]) -> None:
    (root / "intrinsic_color.txt").write_text(_INTRINSIC)
    (root / "intrinsic_depth.txt").write_text(_INTRINSIC)
    for index, pose in enumerate(poses):
        color = np.zeros((32, 32, 3), dtype=np.uint8)
        cv2.imwrite(str(root / f"{index:06d}-rgb.png"), color)
        depth = np.full((32, 32), 1000, dtype=np.uint16)
        cv2.imwrite(str(root / f"{index:06d}-depth.png"), depth)
        (root / f"{index:06d}.txt").write_text(pose)


def test_fused_mesh_sits_in_front_of_the_camera(tmp_path: Path) -> None:
    _scene(tmp_path, ["1 0 0 1\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"])

    with SceneSync(tmp_path) as scene:
        surface = fuse_surface(scene, voxel_length_m=0.05)

    assert surface.trajectory.tolist() == [[1.0, 0.0, 0.0]]
    assert len(surface.vertices) > 0
    assert abs(float(np.median(surface.vertices[:, 0])) - 1.0) < 0.15
    assert abs(float(np.median(surface.vertices[:, 2])) - 1.0) < 0.15


def test_mesh_keeps_the_color_sampled_on_depth(tmp_path: Path) -> None:
    _scene(tmp_path, ["1 0 0 1\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"])
    color = np.zeros((32, 32, 3), dtype=np.uint8)
    color[:, :] = (0, 0, 255)
    cv2.imwrite(str(tmp_path / "000000-rgb.png"), color)

    with SceneSync(tmp_path) as scene:
        surface = fuse_surface(scene, voxel_length_m=0.05)

    median = np.median(surface.colors, axis=0)
    assert median[0] > 0.9
    assert median[1] < 0.1
    assert median[2] < 0.1


def test_color_projects_with_the_color_intrinsics() -> None:
    depth = np.zeros((4, 4), dtype=np.float32)
    depth[1, 2] = 1.0
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    color[2, 4] = (0, 255, 0)
    depth_k = np.eye(4)
    depth_k[0, 0] = depth_k[1, 1] = 10.0
    color_k = np.eye(4)
    color_k[0, 0] = color_k[1, 1] = 20.0

    rgb = color_on_depth(color, depth, depth_k, color_k)

    assert rgb[1, 2].tolist() == [0, 255, 0]
    assert rgb.sum() == 255


def test_depth_extrinsic_moves_the_sampled_pixel() -> None:
    depth = np.zeros((4, 4), dtype=np.float32)
    depth[0, 0] = 1.0
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    color[0, 1] = (255, 0, 0)
    intrinsic = np.eye(4)
    intrinsic[0, 0] = intrinsic[1, 1] = 10.0
    depth_extrinsic = np.eye(4)
    depth_extrinsic[0, 3] = 0.1

    rgb = color_on_depth(color, depth, intrinsic, intrinsic, depth_extrinsic, np.eye(4))

    assert rgb[0, 0].tolist() == [0, 0, 255]


def test_five_hz_stride_keeps_every_sixth_pose(tmp_path: Path) -> None:
    poses = [f"1 0 0 {index}\n0 1 0 0\n0 0 1 0\n0 0 0 1\n" for index in range(7)]
    _scene(tmp_path, poses)

    with SceneSync(tmp_path) as scene:
        surface = fuse_surface(scene, stride=FIVE_HZ_STRIDE, voxel_length_m=0.05)

    assert surface.trajectory[:, 0].tolist() == [0.0, 6.0]
