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
import tarfile

import cv2
import numpy as np
import pytest

from dimos.mapping.metric.sync import SCANNET_FPS, SceneSync, SkippedFrame
from dimos.msgs.sensor_msgs.Image import ImageFormat

_INTRINSIC = "1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"
_POSE = "1 0 0 1\n0 1 0 2\n0 0 1 3\n0 0 0 1\n"


def _write_frame(root: Path, index: int, *, depth: bool = True, pose: str = _POSE) -> None:
    stem = f"{index:06d}"
    color = np.zeros((2, 2, 3), dtype=np.uint8)
    color[0, 0] = (index, 0, 0)
    cv2.imwrite(str(root / f"{stem}-rgb.png"), color)
    if depth:
        depth_image = np.full((2, 2), 1000 + index, dtype=np.uint16)
        cv2.imwrite(str(root / f"{stem}-depth.png"), depth_image)
    (root / f"{stem}.txt").write_text(pose)


def _write_scene(root: Path) -> None:
    (root / "intrinsic_color.txt").write_text(_INTRINSIC)
    (root / "intrinsic_depth.txt").write_text(_INTRINSIC)


def test_pairs_color_depth_and_pose_by_frame_number(tmp_path: Path) -> None:
    _write_scene(tmp_path)
    _write_frame(tmp_path, 0)
    _write_frame(tmp_path, 1)

    with SceneSync(tmp_path) as scene:
        assert [frame.index for frame in scene.frames] == [0, 1]
        assert scene.frames[1].t == 1 / SCANNET_FPS
        assert scene.frames[0].pose.tolist() == [
            [1.0, 0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0, 2.0],
            [0.0, 0.0, 1.0, 3.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        assert scene.color(scene.frames[1]).format is ImageFormat.BGR
        assert scene.color(scene.frames[1]).data[0, 0].tolist() == [1, 0, 0]
        assert scene.depth(scene.frames[1]).format is ImageFormat.DEPTH16
        assert int(scene.depth(scene.frames[1]).data[0, 0]) == 1001
        assert scene.problems() == ()


def test_skips_a_frame_with_no_depth_and_reports_the_gap(tmp_path: Path) -> None:
    _write_scene(tmp_path)
    _write_frame(tmp_path, 0)
    _write_frame(tmp_path, 1, depth=False)
    _write_frame(tmp_path, 2)

    with SceneSync(tmp_path) as scene:
        assert [frame.index for frame in scene.frames] == [0, 2]
        assert scene.skipped == (SkippedFrame(1, "missing depth"),)
        assert scene.problems() == ("frame 1: missing depth", "frame numbers skip (1,)")


def test_frame_limit_counts_only_valid_pairs(tmp_path: Path) -> None:
    _write_scene(tmp_path)
    _write_frame(tmp_path, 0)
    _write_frame(tmp_path, 1, depth=False)
    _write_frame(tmp_path, 2)
    _write_frame(tmp_path, 3, pose="unreadable pose outside the requested prefix")

    with SceneSync(tmp_path, frame_limit=2) as scene:
        assert [frame.index for frame in scene.frames] == [0, 2]
        assert scene.skipped == (SkippedFrame(1, "missing depth"),)


def test_skips_a_non_finite_pose(tmp_path: Path) -> None:
    _write_scene(tmp_path)
    _write_frame(tmp_path, 0, pose="inf 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n")

    with SceneSync(tmp_path) as scene:
        assert scene.frames == ()
        assert scene.skipped[0].reason == "pose is not finite"
        assert scene.problems() == ("no frames", "frame 0: pose is not finite")


def test_rejects_a_pose_that_is_not_4x4(tmp_path: Path) -> None:
    _write_scene(tmp_path)
    _write_frame(tmp_path, 0, pose="1 0 0\n0 1 0\n0 0 1\n")

    with pytest.raises(ValueError, match="not a 4x4 matrix"):
        SceneSync(tmp_path)


def test_reads_the_same_layout_from_a_tar(tmp_path: Path) -> None:
    scene_dir = tmp_path / "scene"
    scene_dir.mkdir()
    _write_scene(scene_dir)
    _write_frame(scene_dir, 0)
    archive = tmp_path / "scene.tar"
    with tarfile.open(archive, "w") as tar:
        tar.add(scene_dir, arcname="scene")

    with SceneSync(archive) as scene:
        assert [frame.index for frame in scene.frames] == [0]
        assert scene.depth_intrinsic.shape == (4, 4)
        assert int(scene.depth(scene.frames[0]).data[0, 0]) == 1000
