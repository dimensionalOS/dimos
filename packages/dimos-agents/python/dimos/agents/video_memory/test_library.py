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

from dimos.agents.video_memory.captions import SegmentWindow
from dimos.agents.video_memory.config import VideoMemoryLibraryConfig
from dimos.agents.video_memory.library import VideoMemoryLibrary
from dimos.agents.video_memory.lookup import retrieve_for_question
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _image(ts: float, value: int) -> Image:
    rgb = np.full((12, 16, 3), value, dtype=np.uint8)
    rgb[2:6, 2:6] = min(255, value + 40)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def _caption(window: SegmentWindow) -> dict[str, object]:
    start_s = window["start_s"]
    name = "red mug" if start_s < 1.0 else "blue chair"
    return {
        "summary": f"{name} on the table",
        "scene": "kitchen",
        "entries": [{"kind": "object", "name": name, "detail": "visible", "times": [start_s]}],
    }


def test_library_samples_segments_and_finds_a_captioned_object(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        retrieve_k=4,
        look_frames_max=2,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(8):
        library.ingest_image(_image(config.seconds(index), 20 + index))
    library.finish()

    snapshot = library.snapshot()
    assert snapshot["config"]["fps"] == 2.0
    assert snapshot["config"]["long_side"] == 16
    assert len(snapshot["frames"]) == 8
    assert snapshot["segments"][0]["summary"].startswith("red mug")
    hits = library.search("red mug")
    assert hits[0]["id"] == 0
    looked = library.look_frames(frame_ids=hits[0]["keyframes"], k=2)
    assert looked[0]["image_b64"]
    assert looked[0]["t"] == snapshot["frames"][looked[0]["frame_id"]]["t"]

    restored = VideoMemoryLibrary(config, tmp_path, persist=True)
    assert restored.restore() is True
    again = restored.search("blue chair")
    assert again[0]["summary"].startswith("blue chair")
    assert library.search("spaceship") == []
    assert library.resident_jpeg_bytes() == 0
    assert restored.resident_jpeg_bytes() == 0


def test_retrieve_uses_config_look_limit(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=4.0,
        long_side=16,
        keyframe_group=1,
        keyframes_per_segment=1,
        retrieve_k=3,
        look_frames_max=1,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(4):
        library.ingest_image(_image(config.seconds(index), 30 + index))
    library.finish()
    payload = retrieve_for_question(library, "red mug")
    assert payload["look_frames_max"] == 1
    assert payload["retrieve_k"] == 3
    assert len(payload["frames"]) == 1
    assert payload["frames"][0]["t"] == config.seconds(int(payload["frames"][0]["frame_id"]))
    assert payload["images"]
    assert payload["backend"] == "hash"
    assert payload["fused"]
    assert payload["keyword"] or payload["text"] or payload["image"]


def test_retrieve_includes_a_segment_closed_after_the_first_query(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        retrieve_k=4,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(4):
        library.ingest_image(_image(config.seconds(index), 20 + index))
    first = library.retrieve("red mug")
    assert first["fused"] == [0]
    for index in range(4, 8):
        library.ingest_image(_image(config.seconds(index), 40 + index))
    second = library.retrieve("blue chair")
    assert 1 in second["fused"]
    assert second["segments"][0]["summary"].startswith("blue chair")


def test_restore_continues_the_timeline_when_recording_resumes(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(4):
        library.ingest_image(_image(config.seconds(index), 20 + index))
    library.finish()

    restored = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    assert restored.restore() is True
    for index in range(4):
        restored.ingest_image(_image(config.seconds(index), 60 + index))
    restored.finish()

    snapshot = restored.snapshot()
    times = [frame["t"] for frame in snapshot["frames"]]
    assert times == sorted(times)
    assert times[-1] > times[3]
    new_segment = snapshot["segments"][-1]
    assert min(new_segment["frames"]) >= 4
    assert 0 not in new_segment["frames"]


def test_segment_bounds_follow_duration_and_keep_leading_frames(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=4,
        keyframes_per_segment=8,
        segment_s=1.0,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(6):
        library.ingest_image(_image(config.seconds(index), 10 + index * 10))
    library.finish()
    segments = library.snapshot()["segments"]
    assert segments[0]["start_s"] == 0.0
    assert segments[0]["frames"][0] == 0
    assert segments[0]["end_s"] - segments[0]["start_s"] <= 1.0 + config.frame_interval_s
    assert len(segments) >= 2


def test_keyword_search_ranks_the_closest_caption_first(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=1,
        keyframes_per_segment=1,
        retrieve_k=1,
        embed_backend="hash",
    )

    def caption(window: SegmentWindow) -> dict[str, object]:
        names = ["desk", "red mug on desk", "red mug"]
        name = names[min(int(window["segment_id"]), 2)]
        return {
            "summary": name,
            "scene": "office",
            "entries": [{"kind": "object", "name": name, "detail": "visible", "times": [0]}],
        }

    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=caption)
    for index in range(3):
        library.ingest_image(_image(config.seconds(index), 30 + index))
    library.finish()
    hits = library.search("red mug on desk", k=1)
    assert hits[0]["summary"] == "red mug on desk"


def test_restore_rebuilds_vectors_when_the_hash_width_changes(tmp_path: Path) -> None:
    stored = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
        hash_dim=64,
    )
    library = VideoMemoryLibrary(stored, tmp_path, persist=True, captioner=_caption)
    for index in range(4):
        library.ingest_image(_image(stored.seconds(index), 20 + index))
    library.finish()

    current = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
        hash_dim=32,
    )
    restored = VideoMemoryLibrary(current, tmp_path, persist=True)
    assert restored.restore() is True
    payload = restored.retrieve("red mug")
    assert payload["fused"]
    assert payload["backend"] == "hash"


def test_look_frames_with_an_empty_id_list_returns_no_frames(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=1,
        keyframes_per_segment=1,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    library.ingest_image(_image(0.0, 20))
    library.finish()
    assert library.look_frames(frame_ids=[], k=2) == []
    assert library.look_frames(k=1)[0]["frame_id"] == 0


def test_retrieve_before_the_first_segment_returns_no_frames(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    library.ingest_image(_image(0.0, 20))
    library.ingest_image(_image(0.5, 30))
    payload = retrieve_for_question(library, "red mug")
    assert payload["segments"] == []
    assert payload["frames"] == []
    assert payload["images"] == []


def test_restore_indexes_frames_that_were_never_finished(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    for index in range(3):
        library.ingest_image(_image(config.seconds(index), 20 + index))
    assert library.snapshot()["complete"] is False
    assert library.snapshot()["segments"] == []

    restored = VideoMemoryLibrary(config, tmp_path, persist=True, captioner=_caption)
    assert restored.restore() is True
    assert restored.snapshot()["complete"] is False
    restored.finish()
    snapshot = restored.snapshot()
    assert snapshot["complete"] is True
    assert snapshot["segments"]
    assert snapshot["segments"][0]["frames"] == [0, 1, 2]
    assert restored.search("red mug")
