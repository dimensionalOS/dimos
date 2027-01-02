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

from collections.abc import Iterator
import json
from pathlib import Path

import numpy as np
import pytest

from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.agents.video_memory.modules.skills import VideoMemorySkillContainer
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


class _Memory:
    def __init__(self, builder: VideoMemoryBuilder) -> None:
        self._builder = builder

    def library_snapshot(self) -> str:
        return self._builder.library_snapshot()

    def search_memory(self, text: str, k: int = 0) -> str:
        return self._builder.search_memory(text, k=k)

    def look_memory_frames(self, frame_ids: list[int] | None = None, k: int = 0) -> str:
        return self._builder.look_memory_frames(frame_ids=frame_ids, k=k)

    def frame_jpeg_b64(self, frame_id: int) -> str:
        return self._builder.frame_jpeg_b64(frame_id)

    def retrieve_question(self, question: str) -> str:
        return self._builder.retrieve_question(question)


@pytest.fixture
def skills(tmp_path: Path) -> Iterator[VideoMemorySkillContainer]:
    builder = VideoMemoryBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        fps=2.0,
        long_side=16,
        keyframe_group=1,
        keyframes_per_segment=1,
        embed_backend="hash",
    )
    module = VideoMemorySkillContainer()
    try:
        rgb = np.zeros((8, 8, 3), dtype=np.uint8)
        rgb[:, :] = (9, 8, 7)
        builder.ingest_image(Image.from_numpy(rgb, format=ImageFormat.RGB, ts=0.0))
        builder.finish_library()
        module._memory = _Memory(builder)
        yield module
    finally:
        module.stop()
        builder.stop()


def test_search_memory_skill_returns_json_hits(skills: VideoMemorySkillContainer) -> None:
    hits = json.loads(skills.search_memory("segment"))
    assert hits[0]["id"] == 0


def test_look_frames_skill_returns_image_content(skills: VideoMemorySkillContainer) -> None:
    result = skills.look_frames(frame_ids=[0], k=1)
    encoded = result.agent_encode()
    assert result.metadata["frames"][0]["frame_id"] == 0
    assert any(
        item.get("type") == "image" and item.get("mimeType") == "image/jpeg" and item.get("data")
        for item in encoded
    )


def test_retrieve_and_look_returns_frames_for_the_question(
    skills: VideoMemorySkillContainer,
) -> None:
    result = skills.retrieve_and_look("what is on the table")
    encoded = result.agent_encode()
    assert result.images
    assert result.metadata["frames"][0]["frame_id"] == 0
    assert any(item.get("type") == "image" for item in encoded)


def test_retrieve_and_look_returns_no_frames_when_lookup_is_empty(tmp_path: Path) -> None:
    builder = VideoMemoryBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
    )
    module = VideoMemorySkillContainer()
    try:
        rgb = np.zeros((8, 8, 3), dtype=np.uint8)
        builder.ingest_image(Image.from_numpy(rgb, format=ImageFormat.RGB, ts=0.0))
        module._memory = _Memory(builder)
        result = module.retrieve_and_look("what is on the table")
        assert result.images == []
        assert result.metadata["frames"] == []
        assert result.message == "No frames matched the question"
    finally:
        module.stop()
        builder.stop()
