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

"""Tests for BlobStore integration with MemoryStore/Backend."""

from __future__ import annotations

from contextlib import closing
import sqlite3
from typing import TYPE_CHECKING

import numpy as np
import pytest

from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.observationstore.memory import ListObservationStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.embedding import Embedding
from dimos.memory.type.observation import _UNLOADED
from dimos.memory.vectorstore.memory import MemoryVectorStore
from dimos.memory.vectorstore.sqlite import SqliteVectorStore

if TYPE_CHECKING:
    from collections.abc import Iterator
    from pathlib import Path


def _emb(vec: list[float]) -> Embedding:
    v = np.array(vec, dtype=np.float32)
    v /= np.linalg.norm(v) + 1e-10
    return Embedding(vector=v)


@pytest.fixture
def bs(tmp_path: Path) -> Iterator[FileBlobStore]:
    blob_store = FileBlobStore(root=str(tmp_path / "blobs"))
    blob_store.start()
    yield blob_store
    blob_store.stop()


@pytest.fixture
def store(bs: FileBlobStore) -> Iterator[MemoryStore]:
    with MemoryStore(blob_store=bs) as s:
        yield s


def test_external_sqlite_blobs_replay_after_reopen(tmp_path: Path) -> None:
    metadata = tmp_path / "recording.db"
    payloads = tmp_path / "payloads.db"
    with SqliteStore(path=metadata) as store:
        stream = store.stream("payload", str, blob_store=SqliteBlobStore(path=str(payloads)))
        stream.append("first", ts=1.0)
        stream.append("second", ts=2.0)

    with SqliteStore(path=metadata, must_exist=True) as store:
        assert [o.data for o in store.streams.payload.order_by("ts")] == ["first", "second"]


def test_read_only_store_preserves_external_sqlite_files(tmp_path: Path) -> None:
    recording = tmp_path / "recording.db"
    blobs, vectors = tmp_path / "blobs.db", tmp_path / "vectors.db"
    query = _emb([1.0, 0.0])
    with SqliteStore(path=recording) as store:
        store.stream(
            "notes",
            str,
            blob_store=SqliteBlobStore(path=str(blobs)),
            vector_store=SqliteVectorStore(path=str(vectors)),
        ).append("north", ts=1.0, embedding=query)
    for path in (blobs, vectors):
        with closing(sqlite3.connect(path)) as db:
            db.execute("PRAGMA journal_mode=DELETE")
    original = [path.read_bytes() for path in (blobs, vectors)]

    with SqliteStore(path=recording, read_only=True) as store:
        assert store.streams.notes.search(query, k=1).first().data == "north"
    assert [path.read_bytes() for path in (blobs, vectors)] == original

    blobs.unlink()
    with (
        SqliteStore(path=recording, read_only=True) as store,
        pytest.raises(sqlite3.OperationalError),
    ):
        store.streams.notes.count()
    assert not blobs.exists()


class TestBlobStoreIntegration:
    def test_append_stores_in_blobstore(self, bs: FileBlobStore, store: MemoryStore) -> None:
        s = store.stream("data", bytes)
        s.append(b"hello", ts=1.0)

        # Blob was written to the file store
        raw = bs.get("data", 0)
        assert len(raw) > 0

    def test_lazy_data_not_loaded_until_access(self, store: MemoryStore) -> None:
        s = store.stream("data", str)
        obs = s.append("payload", ts=1.0)

        # Data replaced with sentinel after append
        assert isinstance(obs._data, type(_UNLOADED))
        assert obs._loader is not None

    def test_lazy_data_loads_correctly(self, store: MemoryStore) -> None:
        s = store.stream("data", str)
        s.append("payload", ts=1.0)

        result = s.first()
        assert result.data == "payload"

    def test_load_decodes_without_caching(self, store: MemoryStore) -> None:
        s = store.stream("data", str)
        s.append("payload", ts=1.0)

        stored = s.first()
        assert stored.load() == "payload"
        assert isinstance(s.first()._data, type(_UNLOADED))

    def test_vector_search_does_not_decode_the_stored_payload(self, store: MemoryStore) -> None:
        s = store.stream("vecs", str)
        s.append("payload", ts=1.0, embedding=_emb([1.0, 0.0]))

        (hit,) = list(s.search(_emb([1.0, 0.0])))
        assert hit.data == "payload"
        assert hit.similarity == pytest.approx(1.0)
        assert isinstance(s.first()._data, type(_UNLOADED))

    def test_eager_preloads_data(self, bs: FileBlobStore) -> None:
        with MemoryStore(blob_store=bs, eager_blobs=True) as store:
            s = store.stream("data", str)
            s.append("payload", ts=1.0)

            # Iterating with eager_blobs triggers load
            results = s.to_list()
            assert len(results) == 1
            # Data should be loaded (not _UNLOADED)
            assert not isinstance(results[0]._data, type(_UNLOADED))
            assert results[0].data == "payload"

    def test_per_stream_eager_override(self, store: MemoryStore) -> None:
        # Default: lazy
        lazy_stream = store.stream("lazy", str)
        lazy_stream.append("lazy-val", ts=1.0)

        # Override: eager
        eager_stream = store.stream("eager", str, eager_blobs=True)
        eager_stream.append("eager-val", ts=1.0)

        lazy_results = lazy_stream.to_list()
        eager_results = eager_stream.to_list()

        # Lazy: data stays unloaded until accessed
        assert lazy_results[0].data == "lazy-val"

        # Eager: data pre-loaded during iteration
        assert not isinstance(eager_results[0]._data, type(_UNLOADED))
        assert eager_results[0].data == "eager-val"

    def test_no_blobstore_unchanged(self) -> None:
        with MemoryStore() as store:
            s = store.stream("data", str)
            obs = s.append("inline", ts=1.0)

            # Without blob store, data stays inline
            assert obs._data == "inline"
            assert obs._loader is None
            assert obs.data == "inline"

    def test_blobstore_with_vector_search(self, bs: FileBlobStore) -> None:
        from dimos.memory.vectorstore.memory import MemoryVectorStore

        vs = MemoryVectorStore()
        with MemoryStore(blob_store=bs, vector_store=vs) as store:
            s = store.stream("vecs", str)
            s.append("north", ts=1.0, embedding=_emb([0, 1, 0]))
            s.append("east", ts=2.0, embedding=_emb([1, 0, 0]))
            s.append("south", ts=3.0, embedding=_emb([0, -1, 0]))

            # Vector search triggers lazy load via obs.derive(data=obs.data, ...)
            results = s.search(_emb([0, 1, 0]), k=2).to_list()
            assert len(results) == 2
            assert results[0].data == "north"
            assert results[0].similarity > 0.99

    def test_search_rolling_window(self) -> None:
        # hits evicted from the window are skipped
        with MemoryStore(vector_store=MemoryVectorStore()) as store:
            s = store.stream(
                "window",
                str,
                observation_store=ListObservationStore(name="window", max_size=2),
                blob_store=MemoryBlobStore(max_items=2),
            )
            for i, name in enumerate(["a", "b", "c", "d"]):
                s.append(name, ts=float(i), embedding=_emb([1, 0, 0]))

            results = s.search(_emb([1, 0, 0]), k=4).to_list()
            assert sorted(r.data for r in results) == ["c", "d"]

    def test_blobstore_with_text_search(self, store: MemoryStore) -> None:
        s = store.stream("logs", str)
        s.append("motor fault", ts=1.0)
        s.append("temperature ok", ts=2.0)

        # Text search triggers lazy load via str(obs.data)
        results = s.search_text("motor").to_list()
        assert len(results) == 1
        assert results[0].data == "motor fault"

    def test_multiple_appends_get_unique_blobs(self, store: MemoryStore) -> None:
        s = store.stream("multi", str)
        s.append("first", ts=1.0)
        s.append("second", ts=2.0)
        s.append("third", ts=3.0)

        results = s.to_list()
        assert [r.data for r in results] == ["first", "second", "third"]

    def test_fetch_preserves_metadata(self, store: MemoryStore) -> None:
        s = store.stream("meta", str)
        s.append("val", ts=42.0, tags={"kind": "info"})

        result = s.first()
        assert result.ts == 42.0
        assert result.tags == {"kind": "info"}
        assert result.data == "val"
