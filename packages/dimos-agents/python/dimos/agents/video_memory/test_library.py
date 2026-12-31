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
