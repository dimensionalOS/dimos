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

from dimos.agents.graph.index import SCHEMA, GraphIndex
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    pose_stamped_from_matrix,
    sparsify_depth,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _color(ts: float) -> Image:
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    rgb[:, :] = (10, 20, 30)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def test_ingest_builds_retrieval_index_and_answers_search() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="oven", object_id=0, center=[1.0, 2.0, 0.5]),
                GraphDetection(label="chair", object_id=1, center=[0.2, 0.1, 0.4]),
            ],
        )
    )
    snapshot = index.snapshot()
    assert snapshot["schema"] == SCHEMA
    assert snapshot["stats"]["n_frames"] == 1
    assert snapshot["stats"]["n_objects"] == 2
    hits = index.call_tool("search", {"text": "oven"})
    assert hits[0]["id"] == 0
    described = index.call_tool("describe", {"id": 0})
    assert described["label"] == "oven"
    assert described["center"] == [1.0, 2.0, 0.5]
    looked = index.call_tool("look_frames", {"id": 0, "k": 1})
    assert looked[0]["frame_id"] == 0
    assert looked[0]["image_b64"]


def test_load_snapshot_answers_from_built_index() -> None:
    built = {
        "schema": SCHEMA,
        "source": {"kind": "manual"},
        "stats": {},
        "frames": [
            {
                "frame_id": 3,
                "t": 2.0,
                "caption": None,
                "objects": [7],
                "room": {"id": 0, "name": "kitchen"},
                "relations": [],
                "object_regions": {},
            }
        ],
        "objects": [
            {
                "id": 7,
                "label": "fridge",
                "kind": "object",
                "center": [0.0, 1.0, 0.8],
                "room": {"id": 0, "name": "kitchen"},
                "frames": [3],
                "relations": [],
                "views": [],
                "first_seen": 2.0,
                "last_seen": 2.0,
            }
        ],
        "visibility": [[3, 7]],
    }
    index = GraphIndex()
    index.load_snapshot(built)
    assert index.labels() == {"fridge": 1}
    assert index.describe(7)["room"]["name"] == "kitchen"


def test_nearby_same_label_detections_keep_separate_ids() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="chair", center=[0.0, 0.0, 1.0]),
                GraphDetection(label="chair", center=[0.2, 0.0, 1.0]),
            ],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_lower_resolution_depth_uses_scaled_color_intrinsics() -> None:
    index = GraphIndex()
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    depth = np.full((4, 4), 1000, dtype=np.uint16)
    color_k = np.array(
        [[8.0, 0.0, 4.0, 0.0], [0.0, 8.0, 4.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=Image.from_numpy(color, format=ImageFormat.RGB, ts=1.0),
            pose=pose,
            sparse_depth=Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=1.0),
            color_intrinsic=color_k,
            detections=[GraphDetection(label="cup", bbox=(3, 3, 5, 5))],
        )
    )
    center = index.describe(0)["center"]
    assert center[0] == pytest.approx(0.0, abs=0.15)
    assert center[1] == pytest.approx(0.0, abs=0.15)


def test_sparsify_depth_keeps_strided_samples() -> None:
    depth = np.arange(16, dtype=np.uint16).reshape(4, 4) + 1000
    image = Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=0.0)
    sparse = sparsify_depth(image, 2)
    assert int(sparse.data[0, 0]) == 1000
    assert int(sparse.data[0, 1]) == 0
    assert int(sparse.data[1, 0]) == 0
    assert int(sparse.data[2, 2]) == int(depth[2, 2])
