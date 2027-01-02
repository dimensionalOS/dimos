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

"""Library knobs for the videos-only memory path. Every numeric limit lives here."""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace
import json
from pathlib import Path
import re
from typing import Any, Literal

_FTS_TOKENIZE = re.compile(r"^[A-Za-z0-9_]+(?: [A-Za-z0-9_]+)*$")


@dataclass(frozen=True)
class VideoMemoryLibraryConfig:
    """One library's extract, caption, index, and lookup settings."""

    fps: float = 2.0
    long_side: int = 768
    jpeg_quality: int = 88
    keyframe_group: int = 4
    extract_tool: str = "pyav"
    segment_s: float = 8.0
    keyframes_per_segment: int = 4
    max_entries: int = 20
    summary_max_words: int = 50
    times_unit: str = "seconds"
    retrieve_k: int = 40
    look_frames_max: int = 8
    look_budget: int = 24
    rrf_offset: int = 10
    fts_tokenize: str = "porter unicode61"
    text_model: str = "Qwen/Qwen3-Embedding-0.6B"
    image_model: str = "google/siglip-base-patch16-224"
    text_max_length: int = 128
    image_query_max_length: int = 64
    vector_file: str = "vectors.npz"
    embed_backend: Literal["auto", "local", "hash"] = "auto"
    hash_dim: int = 64

    def __post_init__(self) -> None:
        if self.fps <= 0:
            raise ValueError("fps must be positive")
        if self.long_side <= 0:
            raise ValueError("long_side must be positive")
        if self.keyframe_group <= 0:
            raise ValueError("keyframe_group must be positive")
        if self.keyframes_per_segment <= 0:
            raise ValueError("keyframes_per_segment must be positive")
        if self.segment_s <= 0:
            raise ValueError("segment_s must be positive")
        if self.max_entries <= 0:
            raise ValueError("max_entries must be positive")
        if self.summary_max_words <= 0:
            raise ValueError("summary_max_words must be positive")
        if self.times_unit != "seconds":
            raise ValueError("times_unit must be seconds")
        if self.embed_backend not in {"auto", "local", "hash"}:
            raise ValueError("embed_backend must be auto, local, or hash")
        if self.hash_dim <= 0:
            raise ValueError("hash_dim must be positive")
        if self.rrf_offset <= 0:
            raise ValueError("rrf_offset must be positive")
        if self.text_max_length <= 0:
            raise ValueError("text_max_length must be positive")
        if self.image_query_max_length <= 0:
            raise ValueError("image_query_max_length must be positive")
        if not _FTS_TOKENIZE.fullmatch(self.fts_tokenize):
            raise ValueError("fts_tokenize must be a space-separated tokenizer name")

    @property
    def frame_interval_s(self) -> float:
        return 1.0 / self.fps

    def seconds(self, frame_id: int) -> float:
        return float(frame_id) / self.fps

    def frame_at(self, seconds: float) -> int:
        return round(float(seconds) * self.fps)

    def to_mapping(self) -> dict[str, Any]:
        return asdict(self)

    def with_overrides(self, **kwargs: Any) -> VideoMemoryLibraryConfig:
        allowed = {item.name for item in fields(self)}
        updates = {
            key: value for key, value in kwargs.items() if key in allowed and value is not None
        }
        return replace(self, **updates) if updates else self


DEFAULT_LIBRARY_CONFIG = VideoMemoryLibraryConfig()


def library_config_from_mapping(data: dict[str, Any]) -> VideoMemoryLibraryConfig:
    """Read a nested DAY1-style mapping or a flat mapping into one config."""
    extract = dict(data.get("extract") or {})
    caption = dict(data.get("caption") or {})
    lookup = dict(data.get("lookup") or {})
    index = dict(data.get("index") or {})
    flat = {
        item.name: data[item.name] for item in fields(VideoMemoryLibraryConfig) if item.name in data
    }
    merged: dict[str, Any] = {
        "fps": extract.get("fps", flat.get("fps")),
        "long_side": extract.get("long_side", flat.get("long_side")),
        "jpeg_quality": extract.get("jpeg_quality", flat.get("jpeg_quality")),
        "keyframe_group": extract.get("keyframe_group", flat.get("keyframe_group")),
        "extract_tool": extract.get("tool", extract.get("extract_tool", flat.get("extract_tool"))),
        "segment_s": caption.get("segment_s", flat.get("segment_s")),
        "keyframes_per_segment": caption.get(
            "keyframes_per_segment", flat.get("keyframes_per_segment")
        ),
        "max_entries": caption.get("max_entries", flat.get("max_entries")),
        "summary_max_words": caption.get("summary_max_words", flat.get("summary_max_words")),
        "times_unit": caption.get("times_unit", flat.get("times_unit")),
        "retrieve_k": lookup.get("retrieve_k", flat.get("retrieve_k")),
        "look_frames_max": lookup.get("look_frames_max", flat.get("look_frames_max")),
        "look_budget": lookup.get("look_budget", flat.get("look_budget")),
        "rrf_offset": lookup.get("rrf_offset", flat.get("rrf_offset")),
        "fts_tokenize": index.get("fts_tokenize", flat.get("fts_tokenize")),
        "text_model": index.get("text_model", flat.get("text_model")),
        "image_model": index.get("image_model", flat.get("image_model")),
        "text_max_length": index.get("text_max_length", flat.get("text_max_length")),
        "image_query_max_length": index.get(
            "image_query_max_length", flat.get("image_query_max_length")
        ),
        "vector_file": index.get("vector_file", flat.get("vector_file")),
        "embed_backend": index.get("embed_backend", flat.get("embed_backend")),
        "hash_dim": index.get("hash_dim", flat.get("hash_dim")),
    }
    return DEFAULT_LIBRARY_CONFIG.with_overrides(**merged)


def load_library_config(path: str | Path) -> VideoMemoryLibraryConfig:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"library config must be an object: {path}")
    return library_config_from_mapping(payload)


def library_note(
    config: VideoMemoryLibraryConfig, *, complete: bool, segments: int
) -> dict[str, Any]:
    return {
        "complete": complete,
        "segments": segments,
        "entry_max": config.max_entries,
        "summary_max_words": config.summary_max_words,
        "times_unit": config.times_unit,
        "extract_tool": config.extract_tool,
        "fps": config.fps,
        "long_side": config.long_side,
        "jpeg_quality": config.jpeg_quality,
        "keyframe_group": config.keyframe_group,
        "segment_s": config.segment_s,
        "keyframes_per_segment": config.keyframes_per_segment,
        "retrieve_k": config.retrieve_k,
        "look_frames_max": config.look_frames_max,
        "look_budget": config.look_budget,
        "fts_tokenize": config.fts_tokenize,
        "text_model": config.text_model,
        "image_model": config.image_model,
        "text_max_length": config.text_max_length,
        "image_query_max_length": config.image_query_max_length,
        "vector_file": config.vector_file,
        "embed_backend": config.embed_backend,
        "rrf_offset": config.rrf_offset,
    }
