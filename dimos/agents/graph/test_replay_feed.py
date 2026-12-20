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

import json
from pathlib import Path

import cv2
import numpy as np

from dimos.agents.graph.replay import build_index_from_replay
from dimos.agents.graph.replay_feed import iter_replay_observations

_INTRINSIC = "1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"
_POSE = "1 0 0 1\n0 1 0 2\n0 0 1 3\n0 0 0 1\n"


def _write_scene(root: Path) -> None:
    (root / "intrinsic_color.txt").write_text(_INTRINSIC)
    (root / "intrinsic_depth.txt").write_text(_INTRINSIC)
    for index in range(2):
        stem = f"{index:06d}"
        color = np.zeros((4, 4, 3), dtype=np.uint8)
        color[:, :] = (index * 40, 10, 20)
        cv2.imwrite(str(root / f"{stem}-rgb.png"), color)
        depth = np.full((4, 4), 1200, dtype=np.uint16)
        cv2.imwrite(str(root / f"{stem}-depth.png"), depth)
        (root / f"{stem}.txt").write_text(_POSE)


def _write_artifacts(root: Path) -> None:
    objects = root / "moshi-objects"
    objects.mkdir(parents=True)
    payload = {
        "records": [
            {
                "id": 0,
                "label": "oven",
                "kind": "object",
                "center": [1.0, 2.0, 3.0],
                "obs_regions": [[0, [1]], [1, [1]]],
            }
        ]
    }
    (objects / "objects.json").write_text(json.dumps(payload), encoding="utf-8")


def test_replay_feed_uses_color_pose_and_sparse_depth(tmp_path: Path) -> None:
    scene = tmp_path / "scene"
    scene.mkdir()
    artifacts = tmp_path / "episode"
    artifacts.mkdir()
    _write_scene(scene)
    _write_artifacts(artifacts)

    observations = list(
        iter_replay_observations(
            episode="synthetic",
            episode_dir=artifacts,
            scene_path=scene,
            stride=1,
            sparse_stride=2,
        )
    )
    assert len(observations) == 2
    first = observations[0]
    assert first.color is not None
    assert first.pose is not None
    assert first.sparse_depth is not None
    assert int(first.sparse_depth.data[0, 1]) == 0
    assert first.detections[0].label == "oven"
    assert first.pose.x == 1.0

    index = build_index_from_replay(
        episode="synthetic",
        episode_dir=artifacts,
        scene_path=scene,
        stride=1,
        sparse_stride=2,
    )
    hits = index.search("oven")
    assert hits[0]["label"] == "oven"
    assert index.describe(0)["center"] == [1.0, 2.0, 3.0]
    assert index.look_frames(oid=0, k=1)[0]["image_b64"]
