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

import numpy as np

from dimos.agents.graph.observation import GraphDetection
from dimos.agents.graph.png_codec import encode_png
from dimos.agents.graph.replay import build_index_from_replay
from dimos.agents.graph.replay_feed import (
    iter_replay_observations,
    iter_synthetic_observations,
)
from dimos.msgs.sensor_msgs.Image import Image

_INTRINSIC = "1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"
_POSE = "1 0 0 1\n0 1 0 2\n0 0 1 3\n0 0 0 1\n"


class _OvenSegmenter:
    def detect(self, image: Image) -> list[GraphDetection]:
        del image
        return [
            GraphDetection(
                label="oven",
                kind="object",
                uv=(1, 1),
                bbox=(0, 0, 3, 3),
            )
        ]


def _write_scene(root: Path) -> None:
    (root / "intrinsic_color.txt").write_text(_INTRINSIC)
    (root / "intrinsic_depth.txt").write_text(_INTRINSIC)
    for index in range(2):
        stem = f"{index:06d}"
        color = np.zeros((4, 4, 3), dtype=np.uint8)
        color[:, :] = (index * 40, 10, 20)
        (root / f"{stem}-rgb.png").write_bytes(encode_png(color))
        depth = np.full((4, 4), 1200, dtype=np.uint16)
        (root / f"{stem}-depth.png").write_bytes(encode_png(depth))
        (root / f"{stem}.txt").write_text(_POSE)


def _write_artifacts(root: Path) -> None:
    objects = root / "moshi-objects"
    objects.mkdir(parents=True)
    payload = {
        "records": [
            {
                "id": 0,
                "label": "cabinet",
                "kind": "object",
                "center": [9.0, 9.0, 9.0],
                "obs_regions": [[0, [1]], [1, [1]]],
            }
        ]
    }
    (objects / "objects.json").write_text(json.dumps(payload), encoding="utf-8")


def test_synthetic_observations_match_live_stream_contract() -> None:
    observations = list(
        iter_synthetic_observations(
            n_frames=2,
            detections=[
                [
                    GraphDetection(
                        label="oven", uv=(1, 1), bbox=(0, 0, 2, 2), center=[1.0, 0.0, 1.0]
                    )
                ],
                [],
            ],
        )
    )
    assert len(observations) == 2
    first = observations[0]
    assert first.color is not None
    assert first.pose is not None
    assert first.sparse_depth is not None
    assert first.color_intrinsic is not None
    assert first.detections[0].label == "oven"
    assert observations[1].detections == []


def test_replay_feed_omits_artifact_centers_by_default(tmp_path: Path) -> None:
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
    assert first.detections == []
    assert first.pose.x == 1.0


def test_segmented_graph_names_objects_without_artifact_centers(tmp_path: Path) -> None:
    scene = tmp_path / "scene"
    scene.mkdir()
    artifacts = tmp_path / "episode"
    artifacts.mkdir()
    _write_scene(scene)
    _write_artifacts(artifacts)

    index = build_index_from_replay(
        episode="synthetic",
        episode_dir=artifacts,
        scene_path=scene,
        stride=1,
        sparse_stride=2,
        segmenter=_OvenSegmenter(),
    )
    hits = index.search("oven")
    assert hits[0]["label"] == "oven"
    assert index.labels() == {"oven": 1}
    assert "cabinet" not in index.labels()
    described = index.describe(int(hits[0]["id"]))
    assert described["center"] is not None
    assert index.look_frames(oid=int(hits[0]["id"]), k=1)[0]["image_b64"]


def test_artifact_centers_remain_a_fallback(tmp_path: Path) -> None:
    scene = tmp_path / "scene"
    scene.mkdir()
    artifacts = tmp_path / "episode"
    artifacts.mkdir()
    _write_scene(scene)
    _write_artifacts(artifacts)

    index = build_index_from_replay(
        episode="synthetic",
        episode_dir=artifacts,
        scene_path=scene,
        stride=1,
        sparse_stride=2,
        use_artifact_centers=True,
    )
    hits = index.search("cabinet")
    assert hits[0]["label"] == "cabinet"
    assert index.describe(0)["center"] == [9.0, 9.0, 9.0]


def test_artifact_centers_match_original_frame_index_under_stride(tmp_path: Path) -> None:
    """obs_regions keys are ScanNet frame indices; stride must not renumber them."""
    scene = tmp_path / "scene"
    scene.mkdir()
    artifacts = tmp_path / "episode"
    artifacts.mkdir()
    _write_scene(scene)
    objects = artifacts / "moshi-objects"
    objects.mkdir(parents=True)
    # Only frame index 1 has the cabinet; with stride=2 that is the second scheduled
    # frame (indices 0,1 → keep 0). Stride-2 keeps index 0 only — use 3 frames.
    for index in range(2, 3):
        stem = f"{index:06d}"
        color = np.zeros((4, 4, 3), dtype=np.uint8)
        (scene / f"{stem}-rgb.png").write_bytes(encode_png(color))
        depth = np.full((4, 4), 1200, dtype=np.uint16)
        (scene / f"{stem}-depth.png").write_bytes(encode_png(depth))
        (scene / f"{stem}.txt").write_text(_POSE)
    (objects / "objects.json").write_text(
        json.dumps(
            {
                "records": [
                    {
                        "id": 0,
                        "label": "cabinet",
                        "kind": "object",
                        "center": [3.0, 4.0, 5.0],
                        "obs_regions": [[1, [1]]],
                    }
                ]
            }
        ),
        encoding="utf-8",
    )

    observations = list(
        iter_replay_observations(
            episode="synthetic",
            episode_dir=artifacts,
            scene_path=scene,
            stride=1,
            sparse_stride=2,
            use_artifact_centers=True,
        )
    )
    assert [obs.frame_id for obs in observations] == [0, 1, 2]
    assert observations[0].detections == []
    assert observations[1].detections[0].label == "cabinet"
    assert observations[1].detections[0].center == [3.0, 4.0, 5.0]

    strided = list(
        iter_replay_observations(
            episode="synthetic",
            episode_dir=artifacts,
            scene_path=scene,
            stride=2,
            sparse_stride=2,
            use_artifact_centers=True,
        )
    )
    # frames 0,2 kept; cabinet on original index 1 must not attach to enumerate slot 0
    assert [obs.frame_id for obs in strided] == [0, 2]
    assert all(obs.detections == [] for obs in strided)
