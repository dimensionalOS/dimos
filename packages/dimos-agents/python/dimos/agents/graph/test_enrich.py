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

from dimos.agents.graph.enrich import (
    enrich_captions,
    enrich_index,
    enrich_relations,
    enrich_rooms,
)
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.memory_store import load_memory, save_memory
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    pose_stamped_from_matrix,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _color(ts: float) -> Image:
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    rgb[:, :] = (10, 20, 30)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def _index_with_objects() -> GraphIndex:
    index = GraphIndex()
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            pose=pose,
            detections=[
                GraphDetection(
                    label="cup",
                    object_id=0,
                    center=[1.0, 1.0, 0.8],
                    box=[[0.9, 0.9, 0.7], [1.1, 1.1, 0.9]],
                    bbox=(1, 1, 3, 3),
                ),
                GraphDetection(
                    label="bowl",
                    object_id=1,
                    center=[1.0, 1.0, 0.5],
                    box=[[0.7, 0.7, 0.4], [1.3, 1.3, 0.7]],
                    bbox=(2, 2, 5, 5),
                ),
            ],
        )
    )
    return index


def test_apply_rooms_captions_relations_persist(tmp_path: Path) -> None:
    index = _index_with_objects()
    assert index.needs_enrichment() is True
    index.apply_rooms({0: {"id": 0, "name": "room_0"}, 1: {"id": 0, "name": "room_0"}})
    index.apply_captions({0: "A cup sits near a bowl."})
    n_snip = index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    assert n_snip == 1
    snap = index.snapshot()
    assert snap["frames"][0]["room"]["name"] == "room_0"
    assert snap["frames"][0]["caption"] == "A cup sits near a bowl."
    assert snap["objects"][0]["relations"]
    assert snap["stats"]["n_frames_with_caption"] == 1
    assert snap["stats"]["n_relation_edges"] == 1

    save_memory(index, tmp_path)
    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.frame_summary(0)["caption"] == "A cup sits near a bowl."
    assert restored.describe(0)["room"]["name"] == "room_0"
    assert restored.related(0)
    assert restored.frame_summary(0)["caption"] == "A cup sits near a bowl."
    assert restored.needs_enrichment(captions=True, rooms=True) is True
    enrich_relations(restored, work_dir=tmp_path)
    assert restored.related(0)
    assert restored.needs_enrichment() is False


def test_enrich_captions_uses_caption_keyframe_hook() -> None:
    index = _index_with_objects()

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        assert b64
        return f"f{i}", f"caption at {t:.1f}"

    summary = enrich_captions(index, caption_fn=fake_caption, require_api_key=False)
    assert summary["ran"] is True
    assert summary["hook"] == "caption_keyframe"
    assert summary["n_captions"] == 1
    assert index.frame_summary(0)["caption"] == "caption at 1.0"


def test_caption_failures_count_toward_the_batch_limit() -> None:
    index = GraphIndex()
    for frame_id in range(6):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[
                    GraphDetection(
                        label="cup",
                        object_id=0,
                        center=[1.0, 0.0, 1.0],
                    )
                ],
            )
        )
    calls: list[int] = []

    def failing_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        calls.append(i)
        raise RuntimeError("caption failed")

    summary = enrich_captions(
        index,
        caption_fn=failing_caption,
        require_api_key=False,
        max_frames=4,
    )
    assert summary["n_attempts"] == 4
    assert summary["n_errors"] == 4
    assert calls == [0, 1, 2, 3]
    assert index.caption_failed(0) is False
    retry: list[int] = []

    def retry_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        retry.append(i)
        return f"f{i}", f"caption {i}"

    enrich_captions(index, caption_fn=retry_caption, require_api_key=False, max_frames=4)
    assert retry == [0, 1, 2, 3]
    assert index.frame_summary(0)["caption"] == "caption 0"
    assert index.frame_summary(5)["caption"] is None


def test_captions_finish_older_retained_frames_first() -> None:
    index = GraphIndex()
    for frame_id in range(2):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
    seen: list[int] = []

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        seen.append(i)
        return f"f{i}", f"caption {i}"

    enrich_captions(index, caption_fn=fake_caption, require_api_key=False, max_frames=1)
    assert seen == [0]
    assert index.frame_summary(0)["caption"] == "caption 0"
    assert index.frame_summary(1)["caption"] is None
    enrich_captions(index, caption_fn=fake_caption, require_api_key=False, max_frames=1)
    assert seen == [0, 1]
    assert index.frame_summary(1)["caption"] == "caption 1"


def test_captions_apply_before_the_next_request() -> None:
    index = GraphIndex()
    for frame_id in range(2):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        if i == 1:
            assert index.frame_summary(0)["caption"] == "caption 0"
        return f"f{i}", f"caption {i}"

    enrich_captions(index, caption_fn=fake_caption, require_api_key=False)
    assert index.frame_summary(0)["caption"] == "caption 0"
    assert index.frame_summary(1)["caption"] == "caption 1"


def test_caption_write_lands_when_trim_runs_during_the_request() -> None:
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

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        index.ingest_observation(
            GraphObservation(
                frame_id=2,
                t=3.0,
                color=_color(3.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        assert index.has_frame(i) is True
        return f"f{i}", f"caption {i}"

    enrich_captions(
        index,
        caption_fn=fake_caption,
        require_api_key=False,
        max_frames=1,
        skip_trim_victim=True,
    )
    assert index.has_frame(1) is True
    assert index.frame_summary(1)["caption"] == "caption 1"


def test_full_bank_captions_the_oldest_frame_when_the_stream_is_paused() -> None:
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
    seen: list[int] = []

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        seen.append(i)
        return f"f{i}", f"caption {i}"

    enrich_captions(index, caption_fn=fake_caption, require_api_key=False, max_frames=1)
    assert seen == [0]
    assert index.frame_summary(0)["caption"] == "caption 0"
    assert index.needs_enrichment(captions=True, rooms=False) is True


def test_retained_frames_are_captioned_after_arrivals_stop() -> None:
    index = GraphIndex(max_frames=3)
    for frame_id in range(3):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        return f"f{i}", f"caption {i}"

    enrich_captions(
        index,
        caption_fn=fake_caption,
        require_api_key=False,
        max_frames=1,
        skip_trim_victim=True,
    )
    for _ in range(3):
        enrich_captions(index, caption_fn=fake_caption, require_api_key=False, max_frames=1)
    assert index.frame_summary(0)["caption"] == "caption 0"
    assert index.frame_summary(1)["caption"] == "caption 1"
    assert index.frame_summary(2)["caption"] == "caption 2"
    index.apply_rooms({0: {"id": 0, "name": "room_0"}})
    index.apply_relations([])
    assert index.needs_enrichment() is False


def test_full_bank_skips_the_frame_trim_will_drop() -> None:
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
    seen: list[int] = []

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        seen.append(i)
        return f"f{i}", f"caption {i}"

    enrich_captions(
        index,
        caption_fn=fake_caption,
        require_api_key=False,
        max_frames=1,
        skip_trim_victim=True,
    )
    assert seen == [1]
    assert index.frame_summary(0)["caption"] is None
    assert index.frame_summary(1)["caption"] == "caption 1"


def test_transient_caption_error_retries_the_same_frame() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    calls = {"n": 0}

    def caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("timeout")
        return f"f{i}", "caption 0"

    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    assert index.caption_failed(0) is False
    assert index.frame_summary(0)["caption"] is None
    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    assert calls["n"] == 2
    assert index.frame_summary(0)["caption"] == "caption 0"


def test_failed_caption_does_not_block_later_frames() -> None:
    index = GraphIndex()
    for frame_id in range(2):
        index.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(frame_id) + 1.0,
                color=_color(float(frame_id) + 1.0),
                detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
    calls: list[int] = []

    def caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t, b64
        calls.append(i)
        if i == 0:
            raise RuntimeError("caption failed")
        return f"f{i}", f"caption {i}"

    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    enrich_captions(index, caption_fn=caption, require_api_key=False, max_frames=1)
    assert calls == [0, 0, 0, 1]
    assert index.caption_failed(0) is True
    assert index.frame_summary(0)["caption"] is None
    assert index.frame_summary(1)["caption"] == "caption 1"
    index.apply_rooms({0: {"id": 0, "name": "room_0"}})
    index.apply_relations([])
    assert index.needs_enrichment() is False


def test_enrichment_finishes_when_captions_are_off_or_relations_are_empty() -> None:
    index = _index_with_objects()
    enrich_index(index, captions=False, rooms=True, relations=True)
    index.apply_relations([])
    assert index.needs_enrichment(captions=False) is False
    assert index.needs_enrichment(captions=True) is True


def test_skipped_rooms_do_not_keep_enrichment_busy() -> None:
    index = _index_with_objects()
    index.apply_relations([])
    assert index.needs_enrichment(captions=False, rooms=True) is True
    assert index.needs_enrichment(captions=False, rooms=False) is False


def test_enrich_captions_reports_missing_key_without_calling(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = _index_with_objects()
    monkeypatch.setattr(
        "dimos.agents.graph.captions.openai_api_key",
        lambda: None,
    )
    summary = enrich_captions(index, require_api_key=True)
    assert summary["hook"] == "caption_keyframe"
    assert summary["ran"] is False
    assert summary["reason"] == "missing_openai_api_key"
    assert index.frame_summary(0)["caption"] is None


def test_enrich_relations_cleans_owned_temp_dir(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    index = _index_with_objects()
    created: list[Path] = []

    def fake_mkdtemp(prefix: str = "tmp") -> str:
        path = tmp_path / f"{prefix}{len(created)}"
        path.mkdir()
        created.append(path)
        return str(path)

    monkeypatch.setattr("dimos.agents.graph.enrich.tempfile.mkdtemp", fake_mkdtemp)
    summary = enrich_relations(index, work_dir=None)
    assert summary["ran"] is True
    assert created
    assert all(not path.exists() for path in created)


def test_enrich_relations_runs_writer_with_boxes(tmp_path: Path) -> None:
    index = _index_with_objects()
    # Bowl under cup: cup bottom near bowl top with xy overlap → on edge.
    summary = enrich_relations(index, work_dir=tmp_path)
    assert summary["ran"] is True
    assert summary["n_boxed"] == 2
    assert summary["n_edges"] == 1
    rel_path = tmp_path / "moshi-objects" / "relations.json"
    payload = json.loads(rel_path.read_text(encoding="utf-8"))
    assert payload["edges"] == [{"type": "on", "a": 0, "b": 1}]
    assert index.related(0)


def test_enrich_rooms_stream_agnostic_no_tar() -> None:
    index = _index_with_objects()
    summary = enrich_rooms(index)
    assert summary["ran"] is True
    assert summary["backend"] == "stream"
    assert index.describe(0)["room"]["name"] == "room_0"


def test_room_ids_stay_with_the_surviving_cluster() -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="cup", object_id=0, center=[0.0, 0.0, 1.0]),
                GraphDetection(label="bowl", object_id=1, center=[8.0, 0.0, 1.0]),
            ],
        )
    )
    enrich_rooms(index)
    assert index.describe(0)["room"]["id"] == 0
    assert index.describe(1)["room"]["id"] == 1
    index.ingest_observation(
        GraphObservation(
            frame_id=1,
            t=2.0,
            color=_color(2.0),
            detections=[GraphDetection(label="bowl", object_id=1, center=[8.0, 0.0, 1.0])],
        )
    )
    enrich_rooms(index)
    assert index.describe(1)["room"]["id"] == 1
    assert index.describe(1)["room"]["name"] == "room_1"


def test_enrich_rooms_separates_distant_objects() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="cup", object_id=0, center=[0.0, 0.0, 1.0]),
                GraphDetection(label="bowl", object_id=1, center=[8.0, 0.0, 1.0]),
            ],
        )
    )
    summary = enrich_rooms(index)
    assert summary["n_rooms"] == 2
    assert index.describe(0)["room"]["name"] != index.describe(1)["room"]["name"]


def test_enrich_index_stream_rooms(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr("dimos.agents.graph.captions.openai_api_key", lambda: None)
    index = _index_with_objects()
    summary = enrich_index(
        index,
        captions=True,
        rooms=True,
        rooms_backend="stream",
        relations=True,
        work_dir=tmp_path,
        caption_fn=lambda i, t, b64: (f"f{i}", "hello"),
    )
    assert summary["rooms"]["ran"] is True
    assert summary["rooms"]["backend"] == "stream"
    assert summary["relations"]["ran"] is True
    assert summary["captions"]["ran"] is True
    assert index.frame_summary(0)["caption"] == "hello"
    assert index.describe(0)["room"]["name"] == "room_0"


def test_relations_retry_after_ingest_during_build(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    index = _index_with_objects()
    calls = {"n": 0}
    original = enrich_relations.__globals__["build_relations"]

    def _build(objects_dir: Path, places_dir: Path) -> dict[str, int]:
        calls["n"] += 1
        if calls["n"] == 1:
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
        return original(objects_dir, places_dir)

    monkeypatch.setattr("dimos.agents.graph.enrich.build_relations", _build)
    summary = enrich_relations(index, work_dir=tmp_path)
    assert calls["n"] >= 2
    assert summary["n_snippets"] >= 1
    assert index.related(0)


def test_relations_stay_visible_when_every_write_races_ingest(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    index = _index_with_objects()
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    assert index.related(0)
    calls = {"n": 0}
    original = enrich_relations.__globals__["build_relations"]

    def _build(objects_dir: Path, places_dir: Path) -> dict[str, int]:
        calls["n"] += 1
        index.ingest_observation(
            GraphObservation(
                frame_id=calls["n"],
                t=float(calls["n"] + 1),
                color=_color(float(calls["n"] + 1)),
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
        return original(objects_dir, places_dir)

    monkeypatch.setattr("dimos.agents.graph.enrich.build_relations", _build)
    summary = enrich_relations(index, work_dir=tmp_path)
    assert calls["n"] == 3
    assert summary["n_edges"] == index.snapshot()["stats"]["n_relation_edges"]
    assert index.related(0)
    assert index.needs_enrichment(captions=False, rooms=False) is True


def test_expanded_support_box_hides_the_previous_relation(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    index = _index_with_objects()
    index.apply_relations([{"type": "on", "a": 0, "b": 1}])
    assert index.related(0)
    calls = {"n": 0}
    original = enrich_relations.__globals__["build_relations"]

    def _build(objects_dir: Path, places_dir: Path) -> dict[str, int]:
        calls["n"] += 1
        index.ingest_observation(
            GraphObservation(
                frame_id=calls["n"],
                t=float(calls["n"] + 1),
                color=_color(float(calls["n"] + 1)),
                detections=[
                    GraphDetection(
                        label="bowl",
                        object_id=1,
                        center=[1.0, 1.0, 0.5],
                        box=[[0.2, 0.2, 0.1], [1.8, 1.8, 0.9]],
                    )
                ],
            )
        )
        return original(objects_dir, places_dir)

    monkeypatch.setattr("dimos.agents.graph.enrich.build_relations", _build)
    summary = enrich_relations(index, work_dir=tmp_path)
    assert calls["n"] == 3
    assert index.related(1) == []
    assert summary["n_edges"] == 0
    assert index.needs_enrichment(captions=False, rooms=False) is True


def test_missing_jpeg_is_skipped_without_blocking_other_captions() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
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

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        del t
        assert b64
        return f"f{i}", f"caption {i}"

    summary = enrich_captions(index, caption_fn=fake_caption, require_api_key=False)
    assert summary["n_captions"] == 1
    assert index.frame_summary(0)["caption"] is None
    assert index.frame_summary(1)["caption"] == "caption 1"
    index.apply_rooms({0: {"id": 0, "name": "room_0"}, 1: {"id": 0, "name": "room_0"}})
    index.apply_relations([])
    assert index.needs_enrichment() is False
