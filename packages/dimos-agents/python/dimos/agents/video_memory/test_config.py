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

import pytest

from dimos.agents.video_memory.captions import caption_prompt, enforce_caption
from dimos.agents.video_memory.config import (
    VideoMemoryLibraryConfig,
    load_library_config,
)


def test_seconds_and_frame_ids_follow_the_config_fps() -> None:
    config = VideoMemoryLibraryConfig(fps=4.0)
    assert config.seconds(8) == 2.0
    assert config.frame_at(2.0) == 8


def test_caption_prompt_reads_limits_from_config() -> None:
    config = VideoMemoryLibraryConfig(max_entries=7, summary_max_words=11, segment_s=6.0)
    prompt = caption_prompt(config)
    assert "up to 7 items" in prompt
    assert "at most 11 English words" in prompt
    assert "6-second segment" in prompt


def test_enforce_caption_truncates_to_config_limits() -> None:
    config = VideoMemoryLibraryConfig(max_entries=2, summary_max_words=3)
    caption, marks = enforce_caption(
        {
            "summary": "one two three four five",
            "scene": "room",
            "entries": [
                {"name": "a", "times": [0]},
                {"name": "b", "times": ["bad", 1.5]},
                {"name": "c", "times": [2]},
            ],
        },
        config,
    )
    assert caption["summary"] == "one two three"
    assert [entry["name"] for entry in caption["entries"]] == ["a", "b"]
    assert caption["entries"][1]["times"] == [1.5]
    assert marks == ["summary_truncated", "entries_truncated", "times_marked"]


def test_load_library_config_reads_nested_extract_and_caption(tmp_path: Path) -> None:
    path = tmp_path / "build-config.json"
    path.write_text(
        json.dumps(
            {
                "extract": {"fps": 5, "long_side": 320, "jpeg_quality": 70, "keyframe_group": 2},
                "caption": {
                    "segment_s": 4,
                    "keyframes_per_segment": 2,
                    "max_entries": 6,
                    "summary_max_words": 9,
                    "times_unit": "seconds",
                },
                "lookup": {
                    "retrieve_k": 3,
                    "look_frames_max": 2,
                    "look_budget": 5,
                    "rrf_offset": 7,
                },
                "index": {
                    "text_model": "local/text-encoder",
                    "image_model": "local/image-encoder",
                    "embed_backend": "hash",
                    "text_max_length": 32,
                    "image_query_max_length": 16,
                    "vector_file": "index.npz",
                },
            }
        ),
        encoding="utf-8",
    )
    config = load_library_config(path)
    assert config.fps == 5
    assert config.long_side == 320
    assert config.max_entries == 6
    assert config.retrieve_k == 3
    assert config.look_frames_max == 2
    assert config.rrf_offset == 7
    assert config.text_model == "local/text-encoder"
    assert config.image_model == "local/image-encoder"
    assert config.embed_backend == "hash"
    assert config.text_max_length == 32
    assert config.image_query_max_length == 16
    assert config.vector_file == "index.npz"


def test_zero_rrf_offset_is_rejected() -> None:
    with pytest.raises(ValueError, match="rrf_offset must be positive"):
        VideoMemoryLibraryConfig(rrf_offset=0)


def test_fts_tokenize_rejects_sql_punctuation() -> None:
    with pytest.raises(ValueError, match="fts_tokenize"):
        VideoMemoryLibraryConfig(fts_tokenize="porter'; drop table docs;--")
