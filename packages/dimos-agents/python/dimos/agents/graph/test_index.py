# Copyright 2026-2027 Dimensional Inc.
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
import pytest

from dimos.agents.graph.index import SCHEMA, GraphIndex
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    lift_bbox,
    lift_bbox_box,
    pose_stamped_from_matrix,
    sparsify_depth,
)
from dimos.agents.graph.relations import build_relations
from dimos.agents.graph.segment import exclusive_bbox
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


def test_nearby_same_label_objects_stay_distinct_across_frames() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="chair", center=[0.0, 0.0, 1.0], bbox=(0, 0, 3, 3)),
                GraphDetection(label="chair", center=[0.4, 0.0, 1.0], bbox=(5, 0, 8, 3)),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=1.2,
            color=_color(1.2),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.2),
            detections=[
                GraphDetection(label="chair", center=[0.02, 0.0, 1.0], bbox=(0, 0, 3, 3)),
                GraphDetection(label="chair", center=[0.42, 0.0, 1.0], bbox=(5, 0, 8, 3)),
            ],
        )
    )
    snapshot = index.snapshot()
    assert snapshot["stats"]["n_objects"] == 2
    assert snapshot["objects"][0]["frames"] == [0, 1]
    assert snapshot["objects"][1]["frames"] == [0, 1]


def test_later_sighting_near_two_chairs_does_not_merge_them() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="chair", center=[0.0, 0.0, 1.0], bbox=(0, 0, 3, 3)),
                GraphDetection(label="chair", center=[0.4, 0.0, 1.0], bbox=(5, 0, 8, 3)),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=1.2,
            color=_color(1.2),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.2),
            detections=[
                GraphDetection(label="chair", center=[0.2, 0.0, 1.0], bbox=(2, 0, 5, 3)),
            ],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 3


def test_reseen_isolated_chair_keeps_the_same_id() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="chair", center=[0.0, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=1.2,
            color=_color(1.2),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.2),
            detections=[
                GraphDetection(label="chair", center=[0.05, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 1
    assert index.describe(0)["frames"] == [0, 1]


def test_depth_backed_boxes_do_not_merge_distant_chairs() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="chair", center=[1.0, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=1.2,
            color=_color(1.2),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.2),
            detections=[
                GraphDetection(label="chair", center=[4.0, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_reseen_boxed_chair_keeps_the_same_id_after_three_seconds() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(label="chair", center=[0.0, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=4.2,
            color=_color(4.2),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=4.2),
            detections=[
                GraphDetection(label="chair", center=[0.05, 0.0, 1.0], bbox=(1, 1, 4, 4)),
            ],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 1
    assert index.describe(0)["frames"] == [0, 1]


def test_stale_relation_apply_does_not_restore_trimmed_objects() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 0.0, 1.0],
                    box=[[0.9, -0.1, 0.9], [1.1, 0.1, 1.1]],
                )
            ],
        )
    )
    generation = index.generation()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(
                    label="table",
                    object_id=1,
                    center=[0.0, 1.0, 0.5],
                    box=[[-0.2, 0.8, 0.4], [0.2, 1.2, 0.6]],
                )
            ],
        )
    )
    assert index.apply_relations([{"type": "on", "a": 0, "b": 1}], generation=generation) == 0
    assert index.related(1) == []


def test_relation_apply_drops_edges_for_missing_objects() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0]),
                GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0]),
            ],
        )
    )
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0])],
        )
    )
    assert index.apply_relations([{"type": "on", "a": 0, "b": 1}]) == 0
    assert index.related(1) == []


def test_mark_relations_stale_hides_previous_edges() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 0.0, 1.0],
                    box=[[0.9, -0.1, 0.9], [1.1, 0.1, 1.1]],
                ),
                GraphDetection(
                    label="bowl",
                    object_id=1,
                    center=[0.0, 1.0, 1.0],
                    box=[[-0.1, 0.9, 0.9], [0.1, 1.1, 1.1]],
                ),
            ],
        )
    )
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    assert index.related(0)
    index.mark_relations_stale()
    assert index.related(0) == []
    assert index.needs_enrichment(captions=False, rooms=False) is True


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


def test_color_only_detections_associate_by_bbox_iou() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="cup", bbox=(2, 2, 6, 6))],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 1
    assert index.describe(0)["frames"] == [0, 1]


def test_color_only_detection_without_overlap_starts_a_new_object() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", bbox=(0, 0, 2, 2))],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="cup", bbox=(6, 6, 8, 8))],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_depth_return_associates_with_the_earlier_box() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=2.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5), center=[0.0, 0.0, 1.0])],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 1
    assert index.describe(0)["center"] == [0.0, 0.0, 1.0]


def test_stale_color_only_boxes_do_not_merge() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=4.5,
            color=_color(4.5),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_color_only_boxes_do_not_merge_after_an_in_place_turn() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    turned = np.eye(4, dtype=np.float64)
    turned[0, 0] = 0.0
    turned[0, 1] = -1.0
    turned[1, 0] = 1.0
    turned[1, 1] = 0.0
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(turned, ts=2.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_color_only_boxes_do_not_merge_after_a_pose_jump() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    jumped = np.eye(4, dtype=np.float64)
    jumped[0, 3] = 1.0
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(jumped, ts=2.0),
            detections=[GraphDetection(label="cup", bbox=(1, 1, 5, 5))],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_center_shift_keeps_a_relation_when_the_box_is_unchanged() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 1.0, 0.8],
                    box=[[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]],
                ),
                GraphDetection(
                    label="table",
                    object_id=1,
                    center=[1.0, 1.0, 0.5],
                    box=[[0.7, 0.7, 0.4], [1.3, 1.3, 0.7]],
                ),
            ],
        )
    )
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.02, 1.0, 0.8],
                    box=[[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]],
                )
            ],
        )
    )
    assert index.related(0) == ["cup-0 on table-1"]
    assert index.frame_summary(0)["relations"] == ["cup-0 on table-1"]
    assert index.describe(0)["box"] == [[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]]


def test_label_only_detection_survives_a_frozen_object_id() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="oven", object_id=0)],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2
    assert index.describe(0)["frames"] == [0]
    assert index.frame_summary(1)["objects"] == [1]


def test_repeated_label_only_detections_reuse_the_frozen_fallback() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    for frame_id in (1, 2, 3):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="oven", object_id=0)],
            )
        )
    snapshot = index.snapshot()
    assert snapshot["stats"]["n_objects"] == 2
    assert index.describe(0)["frames"] == [0]
    assert index.frame_summary(3)["objects"] == [1]
    assert index.describe(1)["frames"] == [1, 2, 3]


def test_frozen_fallback_does_not_take_another_detection_id() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(label="oven", object_id=0),
                GraphDetection(label="chair", object_id=1, center=[2.0, 0.0, 1.0]),
            ],
        )
    )
    snapshot = index.snapshot()
    labels = {int(obj["id"]): obj["label"] for obj in snapshot["objects"]}
    assert labels[0] == "oven"
    assert labels[1] == "chair"
    assert snapshot["stats"]["n_objects"] == 3
    assert len(snapshot["frames"][-1]["objects"]) == 2
    assert index.describe(1)["center"] == [2.0, 0.0, 1.0]
    assert index.describe(0)["label"] == "oven"
    index.ingest_observation(
        GraphObservation(
            frame_id=2,
            t=3.0,
            color=_color(3.0),
            detections=[GraphDetection(label="chair", object_id=1, center=[3.0, 0.0, 1.0])],
        )
    )
    assert index.describe(0)["label"] == "oven"
    assert index.describe(1)["label"] == "chair"
    assert index.describe(1)["center"] == [2.5, 0.0, 1.0]
    fallback_id = next(
        int(obj["id"])
        for obj in index.snapshot()["objects"]
        if obj["label"] == "oven" and int(obj["id"]) != 0
    )
    assert index.describe(fallback_id).get("center") in (None, [])


def test_center_only_detection_does_not_steal_a_reserved_id() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="chair", object_id=1, center=[2.0, 0.0, 1.0])],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(label="chair", center=[2.0, 0.0, 1.0]),
                GraphDetection(label="chair", object_id=1, center=[2.1, 0.0, 1.0]),
            ],
        )
    )
    snapshot = index.snapshot()
    assert snapshot["stats"]["n_objects"] == 2
    assert index.describe(1)["label"] == "chair"
    assert index.frame_summary(1)["objects"] == [1, 2]


def test_repeated_explicit_id_stays_one_object() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="oven", object_id=7),
                GraphDetection(label="oven", object_id=7),
            ],
        )
    )
    snapshot = index.snapshot()
    assert snapshot["stats"]["n_objects"] == 1
    assert index.labels() == {"oven": 1}
    assert index.frame_summary(0)["objects"] == [7]


def test_partial_relation_save_still_needs_enrichment_after_restore() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 1.0, 0.8],
                    box=[[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]],
                ),
                GraphDetection(
                    label="table",
                    object_id=1,
                    center=[1.0, 1.0, 0.5],
                    box=[[0.7, 0.7, 0.4], [1.3, 1.3, 0.7]],
                ),
                GraphDetection(
                    label="bowl",
                    object_id=2,
                    center=[3.0, 1.0, 0.8],
                    box=[[2.9, 0.9, 0.7], [3.1, 1.1, 0.9]],
                ),
                GraphDetection(
                    label="shelf",
                    object_id=3,
                    center=[3.0, 1.0, 0.5],
                    box=[[2.7, 0.7, 0.4], [3.3, 1.3, 0.7]],
                ),
            ],
        )
    )
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    restored = GraphIndex()
    restored.load_snapshot(index.snapshot())
    assert restored.related(0) == ["cup-0 on table-1"]
    assert restored.related(2) == []
    assert restored.needs_enrichment(captions=False, rooms=False) is True


def test_caption_pin_keeps_the_newly_arrived_frame() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    index.pin_caption_frame(0)
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    assert index.has_frame(0) is True
    assert index.has_frame(1) is True
    index.unpin_caption_frame(0)
    assert index.has_frame(0) is False
    assert index.has_frame(1) is True


def test_explicit_object_id_does_not_update_a_restored_object() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.1, 0.0, 1.0])],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2
    assert index.describe(0)["frames"] == [0]


def test_caption_pin_keeps_a_frame_until_the_write_lands() -> None:
    index = GraphIndex(max_frames=2)
    for frame_id in range(2):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
    index.pin_caption_frame(1)
    index.ingest_observation(
        GraphObservation(
            frame_id=2,
            t=3.0,
            color=_color(3.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    assert index.has_frame(1) is True
    assert index.has_frame(0) is False
    index.unpin_caption_frame(1)
    assert index.frame_count() == 2


def test_restore_does_not_merge_when_the_live_pose_stays_nearby() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[GraphDetection(label="oven", center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    nearby = np.eye(4, dtype=np.float64)
    nearby[0, 3] = 0.2
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(nearby, ts=2.0),
            detections=[GraphDetection(label="oven", center=[0.1, 0.0, 1.0])],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2
    assert index.describe(0)["frames"] == [0]


def test_restart_pose_shift_of_one_meter_does_not_merge_restored_objects() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[GraphDetection(label="oven", center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    shifted = np.eye(4, dtype=np.float64)
    shifted[0, 3] = 1.0
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(shifted, ts=2.0),
            detections=[GraphDetection(label="oven", center=[0.1, 0.0, 1.0])],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 2


def test_trim_drops_relations_that_mention_deleted_objects() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0]),
                GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0]),
            ],
        )
    )
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    assert index.related(1)
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0])],
        )
    )
    assert index.snapshot()["stats"]["n_objects"] == 1
    assert index.related(1) == []
    assert index.frame_summary(1)["relations"] == []


def test_restore_pose_jump_does_not_merge_restored_objects() -> None:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[GraphDetection(label="oven", center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    jumped = np.eye(4, dtype=np.float64)
    jumped[0, 3] = 5.0
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            pose=pose_stamped_from_matrix(jumped, ts=2.0),
            detections=[GraphDetection(label="oven", center=[0.1, 0.0, 1.0])],
        )
    )
    assert index.search("oven")
    assert index.snapshot()["stats"]["n_objects"] == 2
    assert index.describe(0)["frames"] == [0]


def test_trim_deletes_objects_with_no_remaining_frames() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0])],
        )
    )
    snapshot = index.snapshot()
    assert snapshot["stats"]["n_frames"] == 1
    assert snapshot["stats"]["n_objects"] == 1
    assert snapshot["objects"][0]["label"] == "bowl"


def test_frames_without_jpegs_do_not_keep_captions_pending() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    index.apply_rooms({0: {"id": 0, "name": "room_0"}})
    index.apply_relations([])
    assert index.needs_enrichment(captions=True, rooms=True) is False


def test_unknown_frame_does_not_return_a_leftover_jpeg() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    index.restore_jpegs({0: index.frame_jpeg_b64(0), 9: "bGVmdG92ZXI="})
    looked = index.look_frames(frame_ids=[9], k=1)
    assert looked[0]["error"] == "unknown frame_id 9"
    assert "image_b64" not in looked[0]
    assert index.frame_jpeg_b64(9) == ""


def test_relation_snapshot_reads_records_and_generation_together() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 0.0, 1.0],
                    box=[[0.9, -0.1, 0.9], [1.1, 0.1, 1.1]],
                )
            ],
        )
    )
    records, generation = index.relation_snapshot()
    assert generation == index.generation()
    assert records[0]["id"] == 0
    assert records[0]["box"] is not None


def test_restart_does_not_relate_objects_from_different_map_sessions(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(
                    label="table",
                    object_id=1,
                    center=[1.0, 1.0, 0.5],
                    box=[[0.7, 0.7, 0.4], [1.3, 1.3, 0.7]],
                )
            ],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 1.0, 0.8],
                    box=[[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]],
                )
            ],
        )
    )
    records, _generation = index.relation_snapshot()
    sessions = {int(row["id"]): int(row["map_session"]) for row in records}
    assert sessions[0] != sessions[1]
    objects_dir = tmp_path / "objects"
    places_dir = tmp_path / "places"
    objects_dir.mkdir()
    places_dir.mkdir()
    (objects_dir / "objects.json").write_text(
        json.dumps({"records": records}),
        encoding="utf-8",
    )
    summary = build_relations(objects_dir, places_dir)
    assert summary["n_edges"] == 0


def test_later_explicit_id_does_not_overwrite_a_synthetic_live_object() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="oven", object_id=0)],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=2,
            t=3.0,
            color=_color(3.0),
            detections=[GraphDetection(label="chair", object_id=1, center=[2.0, 0.0, 1.0])],
        )
    )
    snapshot = index.snapshot()
    labels = {int(obj["id"]): obj["label"] for obj in snapshot["objects"]}
    assert labels[0] == "oven"
    assert labels[1] == "oven"
    chair_id = next(oid for oid, label in labels.items() if label == "chair")
    assert chair_id != 1
    assert index.describe(1)["frames"] == [1]
    assert index.describe(1).get("center") in (None, [])
    assert index.frame_summary(2)["objects"] == [chair_id]
    index.ingest_observation(
        GraphObservation(
            frame_id=3,
            t=4.0,
            color=_color(4.0),
            detections=[GraphDetection(label="chair", object_id=1, center=[2.2, 0.0, 1.0])],
        )
    )
    assert index.describe(chair_id)["frames"] == [2, 3]
    assert index.describe(1)["label"] == "oven"


def test_repeated_remapped_explicit_id_stays_one_object() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="oven", object_id=0)],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=2,
            t=3.0,
            color=_color(3.0),
            detections=[
                GraphDetection(label="chair", object_id=1, center=[2.0, 0.0, 1.0]),
                GraphDetection(label="chair", object_id=1, center=[2.2, 0.0, 1.0]),
            ],
        )
    )
    snapshot = index.snapshot()
    labels = {int(obj["id"]): obj["label"] for obj in snapshot["objects"]}
    chair_ids = [oid for oid, label in labels.items() if label == "chair"]
    assert len(chair_ids) == 1
    assert chair_ids[0] != 1
    assert index.frame_summary(2)["objects"] == chair_ids
    assert labels[1] == "oven"


def test_unlabeled_chair_does_not_collapse_a_remapped_explicit_id() -> None:
    def _remap_index() -> GraphIndex:
        index = GraphIndex()
        index.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
            )
        )
        index.mark_restored()
        index.ingest_observation(
            GraphObservation(
                frame_id=1,
                t=2.0,
                color=_color(2.0),
                detections=[GraphDetection(label="oven", object_id=0)],
            )
        )
        index.ingest_observation(
            GraphObservation(
                frame_id=2,
                t=3.0,
                color=_color(3.0),
                detections=[GraphDetection(label="chair", object_id=1, center=[2.0, 0.0, 1.0])],
            )
        )
        return index

    unlabeled_first = _remap_index()
    unlabeled_first.ingest_observation(
        GraphObservation(
            frame_id=3,
            t=4.0,
            color=_color(4.0),
            detections=[
                GraphDetection(label="chair", center=[2.05, 0.0, 1.0]),
                GraphDetection(label="chair", object_id=1, center=[2.1, 0.0, 1.0]),
            ],
        )
    )
    explicit_first = _remap_index()
    explicit_first.ingest_observation(
        GraphObservation(
            frame_id=3,
            t=4.0,
            color=_color(4.0),
            detections=[
                GraphDetection(label="chair", object_id=1, center=[2.1, 0.0, 1.0]),
                GraphDetection(label="chair", center=[2.05, 0.0, 1.0]),
            ],
        )
    )
    assert unlabeled_first.labels()["chair"] == 2
    assert explicit_first.labels()["chair"] == 2
    assert len(unlabeled_first.frame_summary(3)["objects"]) == 2
    assert len(explicit_first.frame_summary(3)["objects"]) == 2


def test_blocked_tracker_does_not_merge_two_chairs_that_move_apart() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[0.0, 0.0, 1.0])],
        )
    )
    index.mark_restored()
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[
                GraphDetection(label="oven", object_id=0),
                GraphDetection(label="chair", object_id=10, center=[2.0, 0.0, 1.0]),
            ],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=2,
            t=3.0,
            color=_color(3.0),
            detections=[GraphDetection(label="chair", object_id=1, center=[2.05, 0.0, 1.0])],
        )
    )
    index.ingest_observation(
        GraphObservation(
            frame_id=3,
            t=4.0,
            color=_color(4.0),
            detections=[
                GraphDetection(label="chair", object_id=1, center=[0.4, 0.0, 1.0]),
                GraphDetection(label="chair", object_id=10, center=[3.6, 0.0, 1.0]),
            ],
        )
    )
    chair_ids = [int(obj["id"]) for obj in index.snapshot()["objects"] if obj["label"] == "chair"]
    assert len(chair_ids) == 2
    assert sorted(index.frame_summary(3)["objects"]) == sorted(chair_ids)


def test_edge_depth_lifts_when_the_box_includes_the_last_mask_pixel() -> None:
    depth = np.zeros((8, 8), dtype=np.uint16)
    depth[4, 4] = 1500
    image = Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=1.0)
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    color_k = np.array(
        [[8.0, 0.0, 4.0, 0.0], [0.0, 8.0, 4.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    ys = np.array([2, 3, 4])
    xs = np.array([2, 3, 4])
    bbox = exclusive_bbox(xs, ys)
    assert bbox == (2, 2, 5, 5)
    center = lift_bbox(bbox, (8, 8), image, pose, color_k, max_search=0)
    box = lift_bbox_box(bbox, (8, 8), image, pose, color_k, min_points=1, max_search=0)
    assert center is not None
    assert center[2] == pytest.approx(1.5, abs=0.01)
    assert box is not None
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            sparse_depth=image,
            color_intrinsic=color_k,
            detections=[GraphDetection(label="cup", bbox=bbox)],
        )
    )
    lifted = index.describe(0)["center"]
    assert lifted is not None
    assert lifted[2] == pytest.approx(1.5, abs=0.01)


def test_sparsify_depth_keeps_strided_samples() -> None:
    depth = np.arange(16, dtype=np.uint16).reshape(4, 4) + 1000
    image = Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=0.0)
    sparse = sparsify_depth(image, 2)
    assert int(sparse.data[0, 0]) == 1000
    assert int(sparse.data[0, 1]) == 0
    assert int(sparse.data[1, 0]) == 0
    assert int(sparse.data[2, 2]) == int(depth[2, 2])
