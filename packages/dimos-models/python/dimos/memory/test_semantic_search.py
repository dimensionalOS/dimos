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

"""Regression tests for SemanticSearch.search peak selection."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest

from dimos.memory.semantic_search import SemanticSearch
from dimos.memory.store.memory import MemoryStore
from dimos.memory.type.embedding import Embedding


def _emb(vec: list[float]) -> Embedding:
    values = np.array(vec, dtype=np.float32)
    values /= np.linalg.norm(values) + 1e-10
    return Embedding(vector=values)


class _FixedQueryModel:
    def embed_text(self, query: str) -> Embedding:
        del query
        return _emb([1.0, 0.0, 0.0])


@pytest.fixture
def searcher() -> Iterator[SemanticSearch]:
    store = MemoryStore()
    module = SemanticSearch()
    module.model = _FixedQueryModel()  # type: ignore[assignment]
    module.embeddings = store.stream("color_image_embedded", str)
    try:
        yield module
    finally:
        module.stop()
        store.stop()


def _record(
    module: SemanticSearch,
    name: str,
    ts: float,
    vec: list[float],
    x: float,
) -> None:
    assert module.embeddings is not None
    module.embeddings.append(name, ts=ts, pose=(x, 0.0, 0.0), embedding=_emb(vec))


def test_search_returns_the_strongest_temporal_peak(searcher: SemanticSearch) -> None:
    _record(searcher, "early-weak", 1.0, [0.2, 0.98, 0.0], x=1.0)
    _record(searcher, "middle-strong", 2.0, [0.99, 0.1, 0.0], x=2.0)
    _record(searcher, "late-weak", 3.0, [0.3, 0.95, 0.0], x=3.0)
    _record(searcher, "later-weak", 8.0, [0.25, 0.97, 0.0], x=8.0)
    _record(searcher, "latest-weak", 9.0, [0.15, 0.99, 0.0], x=9.0)

    pose = searcher.search("chair")

    assert pose.position.x == 2.0
    assert pose.ts == 2.0


def test_search_keeps_a_strongest_match_at_the_end_of_the_recording(
    searcher: SemanticSearch,
) -> None:
    _record(searcher, "early-weak", 1.0, [0.2, 0.98, 0.0], x=1.0)
    _record(searcher, "middle-weak", 2.0, [0.3, 0.95, 0.0], x=2.0)
    _record(searcher, "later-weak", 3.0, [0.25, 0.97, 0.0], x=3.0)
    _record(searcher, "end-strong", 4.0, [0.99, 0.1, 0.0], x=4.0)

    pose = searcher.search("chair")

    assert pose.position.x == 4.0
    assert pose.ts == 4.0


def test_search_returns_the_stronger_of_two_matches(searcher: SemanticSearch) -> None:
    _record(searcher, "weak", 1.0, [0.2, 0.98, 0.0], x=1.0)
    _record(searcher, "strong", 2.0, [1.0, 0.0, 0.0], x=2.0)

    pose = searcher.search("chair")

    assert pose.position.x == 2.0
    assert pose.ts == 2.0


def test_search_raises_when_nothing_is_recorded(searcher: SemanticSearch) -> None:
    with pytest.raises(LookupError, match="No matching observation"):
        searcher.search("chair")
