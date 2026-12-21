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

"""EmbedImages and EmbedText: streams in, embedded observations out."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest

from dimos.memory.store.memory import MemoryStore
from dimos.memory.type.embedding import Embedding
from dimos.memory.type.observation import EmbeddedObservation


@pytest.fixture
def memory_store() -> Iterator[MemoryStore]:
    with MemoryStore() as store:
        yield store


class _MockEmbeddingModel:
    """Fake EmbeddingModel that returns deterministic unit vectors."""

    device = "cpu"

    def embed(self, *images):
        vecs = []
        for img in images:
            rng = np.random.default_rng(hash(str(img)) % 2**32)
            v = rng.standard_normal(8).astype(np.float32)
            v /= np.linalg.norm(v)
            vecs.append(Embedding(vector=v))
        return vecs if len(vecs) > 1 else vecs[0]

    def embed_text(self, *texts):
        vecs = []
        for text in texts:
            rng = np.random.default_rng(hash(text) % 2**32)
            v = rng.standard_normal(8).astype(np.float32)
            v /= np.linalg.norm(v)
            vecs.append(Embedding(vector=v))
        return vecs if len(vecs) > 1 else vecs[0]


class TestEmbedTransformers:
    def test_embed_images_produces_embedded_observations(self, memory_store) -> None:
        from dimos.memory.embed import EmbedImages

        model = _MockEmbeddingModel()
        s = memory_store.stream("imgs", str)
        s.append("img1", ts=1.0)
        s.append("img2", ts=2.0)

        results = s.transform(EmbedImages(model)).to_list()
        assert len(results) == 2
        for obs in results:
            assert isinstance(obs, EmbeddedObservation)
            assert isinstance(obs.embedding, Embedding)
            assert obs.embedding.to_numpy().shape == (8,)

    def test_embed_text_produces_embedded_observations(self, memory_store) -> None:
        from dimos.memory.embed import EmbedText

        model = _MockEmbeddingModel()
        s = memory_store.stream("logs", str)
        s.append("motor fault", ts=1.0)
        s.append("all clear", ts=2.0)

        results = s.transform(EmbedText(model)).to_list()
        assert len(results) == 2
        for obs in results:
            assert isinstance(obs, EmbeddedObservation)
            assert isinstance(obs.embedding, Embedding)

    def test_embed_preserves_data(self, memory_store) -> None:
        from dimos.memory.embed import EmbedText

        model = _MockEmbeddingModel()
        s = memory_store.stream("logs", str)
        s.append("hello", ts=1.0)

        result = s.transform(EmbedText(model)).first()
        assert result.data == "hello"

    def test_embed_then_search(self, memory_store) -> None:
        from dimos.memory.embed import EmbedText

        model = _MockEmbeddingModel()
        s = memory_store.stream("logs", str)
        for i in range(10):
            s.append(f"log entry {i}", ts=float(i))

        embedded = s.transform(EmbedText(model))
        # Get the embedding for the first item, then search for similar
        first_emb = embedded.first().embedding
        results = embedded.search(first_emb, k=3).to_list()
        assert len(results) == 3
        # First result should be the exact match
        assert results[0].similarity is not None
        assert results[0].similarity > 0.99

    def test_embed_batching(self, memory_store) -> None:
        from dimos.memory.embed import EmbedText

        call_sizes: list[int] = []

        class _TrackingModel(_MockEmbeddingModel):
            def embed_text(self, *texts):
                call_sizes.append(len(texts))
                return super().embed_text(*texts)

        model = _TrackingModel()
        s = memory_store.stream("logs", str)
        for i in range(5):
            s.append(f"entry {i}")

        list(s.transform(EmbedText(model, batch_size=2)))
        # 5 items with batch_size=2 → 3 calls (2, 2, 1)
        assert call_sizes == [2, 2, 1]
