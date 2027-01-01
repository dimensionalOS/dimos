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

"""Persist and rank text and image vectors for videos-only memory."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray


def save_vectors(
    directory: Path,
    filename: str,
    *,
    text: NDArray[np.float32],
    img: NDArray[np.float32],
    text_segments: list[int],
    img_frames: list[int],
    backend: str,
    text_model: str,
    image_model: str,
) -> Path:
    path = directory / filename
    np.savez(
        path,
        text=text,
        img=img,
        text_segments=np.asarray(text_segments, dtype=np.int32),
        img_frames=np.asarray(img_frames, dtype=np.int32),
        backend=np.asarray(backend),
        text_model=np.asarray(text_model),
        image_model=np.asarray(image_model),
    )
    return path


def load_vectors(directory: Path, filename: str) -> dict[str, Any] | None:
    path = directory / filename
    if not path.is_file():
        return None
    payload = np.load(path, allow_pickle=False)
    return {
        "text": np.asarray(payload["text"], dtype=np.float32),
        "img": np.asarray(payload["img"], dtype=np.float32),
        "text_segments": [int(value) for value in payload["text_segments"].tolist()],
        "img_frames": [int(value) for value in payload["img_frames"].tolist()],
        "backend": str(payload["backend"].tolist()),
        "text_model": str(payload["text_model"].tolist()),
        "image_model": str(payload["image_model"].tolist()),
    }


def rank_by_query(
    matrix: NDArray[np.float32],
    query: NDArray[np.float32],
) -> list[int]:
    if matrix.size == 0 or query.size == 0:
        return []
    query_vec = np.asarray(query, dtype=np.float32).reshape(-1)
    scores = matrix @ query_vec
    return [int(index) for index in np.argsort(-scores)]


def first_segments(order: list[int], segment_of: list[int]) -> list[int]:
    seen: list[int] = []
    for index in order:
        if index < 0 or index >= len(segment_of):
            continue
        segment_id = int(segment_of[index])
        if segment_id not in seen:
            seen.append(segment_id)
    return seen


def fuse_rankings(rankings: list[list[int]], offset: int, limit: int) -> list[int]:
    if offset <= 0:
        raise ValueError("rrf offset must be positive")
    scores: dict[int, float] = {}
    for ranking in rankings:
        for rank, segment_id in enumerate(ranking):
            scores[segment_id] = scores.get(segment_id, 0.0) + 1.0 / (offset + rank)
    ordered = sorted(scores, key=lambda segment_id: (-scores[segment_id], segment_id))
    return ordered[:limit]
