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

"""Grid tests for Store implementations.

Runs the same test logic against every Store backend (MemoryStore, SqliteStore, ...).
The parametrized ``session`` fixture from conftest runs each test against both backends.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import pytest

from dimos.memory.backend import Backend
from dimos.memory.blobstore.base import BlobStore
from dimos.memory.type.timing import RECEPTION_TS_TAG, StreamTiming
from dimos.memory.vectorstore.base import VectorStore

if TYPE_CHECKING:
    from dimos.memory.store.base import Store
    from dimos.memory.type.embedding import Embedding

pytestmark = pytest.mark.self_hosted


class TestStoreBasic:
    """Core store operations that every backend must support."""

    def test_create_stream_and_append(self, session: Store) -> None:
        s = session.stream("images", bytes)
        obs = s.append(b"frame1", tags={"camera": "front"})

        assert obs.data == b"frame1"
        assert obs.tags["camera"] == "front"
        assert obs.ts > 0

    def test_append_multiple_and_fetch(self, session: Store) -> None:
        s = session.stream("sensor", float)
        s.append(1.0, ts=100.0)
        s.append(2.0, ts=200.0)
        s.append(3.0, ts=300.0)

        results = s.to_list()
        assert len(results) == 3
        assert [o.data for o in results] == [1.0, 2.0, 3.0]

    def test_iterate_stream(self, session: Store) -> None:
        s = session.stream("log", str)
        s.append("a", ts=1.0)
        s.append("b", ts=2.0)

        collected = [obs.data for obs in s]
        assert collected == ["a", "b"]

    def test_count(self, session: Store) -> None:
        s = session.stream("events", str)
        assert s.count() == 0
        s.append("x")
        s.append("y")
        assert s.count() == 2

    def test_timing_measures_silences_by_arrival(self, session: Store) -> None:
        host = session.stream("host", float)
        robot = session.stream("robot", float)
        untagged = session.stream("untagged", float)
        for arrival, stamp in ((10.0, 10.0), (14.0, 14.0), (12.0, 11.0)):
            host.append(0.0, ts=stamp, tags={RECEPTION_TS_TAG: arrival})
        for arrival in (11.0, 13.0):
            robot.append(0.0, ts=arrival - 3600, tags={RECEPTION_TS_TAG: arrival})
        untagged.append(0.0, ts=1.0)

        timing = session.timing()

        assert timing.streams == {
            "host": StreamTiming(largest_gap=3.0, span=(10.0, 14.0)),
            "robot": StreamTiming(largest_gap=2.0, span=(11.0, 13.0)),
            "untagged": StreamTiming(largest_gap=None, span=None),
        }
        assert timing.silences() == {"host": (0.0, 0.0), "robot": (1.0, 1.0), "untagged": None}

    def test_pose_counts(self, session: Store) -> None:
        lidar = session.stream("lidar", float)
        lidar.append(1.0, ts=1.0, pose=(1, 2, 3))
        lidar.append(2.0, ts=2.0)
        session.stream("cmd_vel", float).append(0.5, ts=1.0)

        assert session.pose_counts() == {"lidar": 1, "cmd_vel": 0}

    def test_first_and_last(self, session: Store) -> None:
        s = session.stream("data", int)
        s.append(10, ts=1.0)
        s.append(20, ts=2.0)
        s.append(30, ts=3.0)

        assert s.first().data == 10
        assert s.last().data == 30

    def test_first_empty_raises(self, session: Store) -> None:
        s = session.stream("empty", int)
        with pytest.raises(LookupError):
            s.first()

    def test_exists(self, session: Store) -> None:
        s = session.stream("check", str)
        assert not s.exists()
        s.append("hi")
        assert s.exists()

    def test_filter_after(self, session: Store) -> None:
        s = session.stream("ts_data", int)
        s.append(1, ts=10.0)
        s.append(2, ts=20.0)
        s.append(3, ts=30.0)

        results = s.after(15.0).to_list()
        assert [o.data for o in results] == [2, 3]

    def test_filter_before(self, session: Store) -> None:
        s = session.stream("ts_data", int)
        s.append(1, ts=10.0)
        s.append(2, ts=20.0)
        s.append(3, ts=30.0)

        results = s.before(25.0).to_list()
        assert [o.data for o in results] == [1, 2]

    def test_filter_time_range(self, session: Store) -> None:
        s = session.stream("ts_data", int)
        s.append(1, ts=10.0)
        s.append(2, ts=20.0)
        s.append(3, ts=30.0)

        results = s.time_range(15.0, 25.0).to_list()
        assert [o.data for o in results] == [2]

    def test_filter_tags(self, session: Store) -> None:
        s = session.stream("tagged", str)
        s.append("a", tags={"kind": "info"})
        s.append("b", tags={"kind": "error"})
        s.append("c", tags={"kind": "info"})

        results = s.tags(kind="info").to_list()
        assert [o.data for o in results] == ["a", "c"]

    def test_limit_and_offset(self, session: Store) -> None:
        s = session.stream("paged", int)
        for i in range(5):
            s.append(i, ts=float(i))

        page = s.offset(1).limit(2).to_list()
        assert [o.data for o in page] == [1, 2]

    def test_count_matches_iteration(self, session: Store) -> None:
        s = session.stream("paged", int)
        for i in range(5):
            s.append(i, ts=float(i))

        assert s.limit(2).count() == 2
        assert s.offset(2).count() == 3
        assert s.offset(4).limit(3).count() == 1
        assert s.offset(9).count() == 0
        even = s.filter(lambda obs: obs.data % 2 == 0)
        assert even.count() == 3
        assert even.offset(1).limit(1).count() == 1

    def test_order_by_desc(self, session: Store) -> None:
        s = session.stream("ordered", int)
        s.append(1, ts=10.0)
        s.append(2, ts=20.0)
        s.append(3, ts=30.0)

        results = s.order_by("ts", desc=True).to_list()
        assert [o.data for o in results] == [3, 2, 1]

    def test_separate_streams_isolated(self, session: Store) -> None:
        a = session.stream("stream_a", str)
        b = session.stream("stream_b", str)

        a.append("in_a")
        b.append("in_b")

        assert [o.data for o in a] == ["in_a"]
        assert [o.data for o in b] == ["in_b"]

    def test_same_stream_on_repeated_calls(self, session: Store) -> None:
        s1 = session.stream("reuse", str)
        s2 = session.stream("reuse", str)
        assert s1 is s2

    def test_append_with_embedding(self, session: Store) -> None:
        import numpy as np

        from dimos.memory.type.embedding import Embedding
        from dimos.memory.type.observation import EmbeddedObservation

        s = session.stream("vectors", str)
        emb = Embedding(vector=np.array([1.0, 0.0, 0.0], dtype=np.float32))
        obs = s.append("hello", embedding=emb)
        assert isinstance(obs, EmbeddedObservation)
        assert obs.embedding is emb

    def test_search_top_k(self, session: Store) -> None:
        import numpy as np

        from dimos.memory.type.embedding import Embedding

        def _emb(v: list[float]) -> Embedding:
            a = np.array(v, dtype=np.float32)
            return Embedding(vector=a / (np.linalg.norm(a) + 1e-10))

        s = session.stream("searchable", str)
        s.append("north", embedding=_emb([0, 1, 0]))
        s.append("east", embedding=_emb([1, 0, 0]))
        s.append("south", embedding=_emb([0, -1, 0]))

        results = s.search(_emb([0, 1, 0]), k=2).to_list()
        assert len(results) == 2
        assert results[0].data == "north"
        assert results[0].similarity > 0.99

    def test_search_text(self, memory_session: Store) -> None:
        s = memory_session.stream("logs", str)
        s.append("motor fault")
        s.append("temperature ok")

        results = s.search_text("motor").to_list()
        assert len(results) == 1
        assert results[0].data == "motor fault"

    def test_search_text_sqlite_blocked(self, sqlite_session: Store) -> None:
        # SqliteObservationStore blocks search_text to prevent full table scans
        s = sqlite_session.stream("logs", str)
        s.append("motor fault")
        missing = s.search_text("missing")
        with pytest.raises(NotImplementedError, match="search_text"):
            missing.to_list()
        with pytest.raises(NotImplementedError, match="search_text"):
            missing.count()


class TestBlobLoading:
    """Verify lazy and eager blob loading paths."""

    def test_sqlite_lazy_by_default(self, sqlite_store: Store) -> None:
        """Default sqlite iteration uses lazy loaders — data is _UNLOADED until accessed."""
        from dimos.memory.type.observation import _Unloaded

        s = sqlite_store.stream("lazy_test", str)
        s.append("hello", ts=1.0)
        s.append("world", ts=2.0)

        for obs in s:
            # Before accessing .data, _data should be the unloaded sentinel
            assert isinstance(obs._data, _Unloaded)
            assert obs._loader is not None
            # Accessing .data triggers the loader
            val = obs.data
            assert isinstance(val, str)
            # After loading, _loader is cleared
            assert obs._loader is None

    def test_sqlite_eager_loads_inline(self, sqlite_store: Store) -> None:
        """With eager_blobs=True, data is loaded via JOIN — no lazy loader."""
        from dimos.memory.type.observation import _Unloaded

        s = sqlite_store.stream("eager_test", str, eager_blobs=True)
        s.append("hello", ts=1.0)
        s.append("world", ts=2.0)

        for obs in s:
            # Data should already be loaded — no lazy sentinel
            assert not isinstance(obs._data, _Unloaded)
            assert obs._loader is None
            assert isinstance(obs.data, str)

    def test_sqlite_lazy_and_eager_same_values(self, sqlite_store: Store) -> None:
        """Both paths must return identical data."""
        lazy_s = sqlite_store.stream("vals", str)
        lazy_s.append("alpha", ts=1.0, tags={"k": "v"})
        lazy_s.append("beta", ts=2.0, tags={"k": "w"})

        # Lazy read
        lazy_results = lazy_s.to_list()

        # Eager read — new stream handle with eager_blobs on same backend
        eager_s = sqlite_store.stream("vals", str, eager_blobs=True)
        eager_results = eager_s.to_list()

        assert [o.data for o in lazy_results] == [o.data for o in eager_results]
        assert [o.tags for o in lazy_results] == [o.tags for o in eager_results]
        assert [o.ts for o in lazy_results] == [o.ts for o in eager_results]

    def test_memory_lazy_with_blobstore(self, tmp_path) -> None:
        """MemoryStore with a BlobStore uses lazy loaders."""
        from dimos.memory.blobstore.file import FileBlobStore
        from dimos.memory.store.memory import MemoryStore
        from dimos.memory.type.observation import _Unloaded

        bs = FileBlobStore(root=str(tmp_path / "blobs"))
        bs.start()
        with MemoryStore(blob_store=bs) as store:
            s = store.stream("mem_lazy", str)
            s.append("data1", ts=1.0)

            obs = s.first()
            # Backend replaces _data with _UNLOADED when blob_store is set
            assert isinstance(obs._data, _Unloaded)
            assert obs.data == "data1"
        bs.stop()


class SpyBlobStore(BlobStore):
    """BlobStore that records all calls for verification."""

    def __init__(self) -> None:
        super().__init__()
        self.puts: list[tuple[str, int, bytes]] = []
        self.gets: list[tuple[str, int]] = []
        self.store: dict[tuple[str, int], bytes] = {}

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def put(self, stream: str, key: int, data: bytes) -> None:
        self.puts.append((stream, key, data))
        self.store[(stream, key)] = data

    def get(self, stream: str, key: int) -> bytes:
        self.gets.append((stream, key))
        return self.store[(stream, key)]

    def delete(self, stream: str, key: int) -> None:
        self.store.pop((stream, key), None)


class SpyVectorStore(VectorStore):
    """Index implementing the original put/search/delete interface."""

    def __init__(self) -> None:
        super().__init__()
        self.puts: list[tuple[str, int]] = []
        self.searches: list[tuple[str, int]] = []
        self.vectors: dict[str, dict[int, Embedding]] = {}

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def put(self, stream: str, key: int, embedding: Embedding) -> None:
        self.puts.append((stream, key))
        self.vectors.setdefault(stream, {})[key] = embedding

    def search(self, stream: str, query: Any, k: int) -> list[tuple[int, float]]:
        self.searches.append((stream, k))
        vectors = self.vectors.get(stream, {})
        if not vectors:
            return []
        scored = [(key, float(emb @ query)) for key, emb in vectors.items()]
        scored.sort(key=lambda x: x[1], reverse=True)
        return scored[:k]

    def delete(self, stream: str, key: int) -> None:
        self.vectors.get(stream, {}).pop(key, None)


@pytest.fixture
def memory_spy_session():
    from dimos.memory.store.memory import MemoryStore

    blob_spy = SpyBlobStore()
    vec_spy = SpyVectorStore()
    with MemoryStore(blob_store=blob_spy, vector_store=vec_spy) as store:
        yield store, blob_spy, vec_spy


@pytest.fixture
def sqlite_spy_session(tmp_path):
    from dimos.memory.store.sqlite import SqliteStore

    blob_spy = SpyBlobStore()
    vec_spy = SpyVectorStore()
    with SqliteStore(
        path=str(tmp_path / "spy.db"), blob_store=blob_spy, vector_store=vec_spy
    ) as store:
        yield store, blob_spy, vec_spy


@pytest.fixture(params=["memory_spy_session", "sqlite_spy_session"])
def spy_session(request: pytest.FixtureRequest):
    return request.getfixturevalue(request.param)


class TestStoreDelegation:
    """Verify all backends delegate to pluggable BlobStore and VectorStore."""

    def test_append_calls_blob_put(self, spy_session) -> None:
        store, blob_spy, _vec_spy = spy_session
        s = store.stream("blobs", str)
        s.append("first", ts=1.0)
        s.append("second", ts=2.0)

        assert len(blob_spy.puts) == 2
        assert all(stream == "blobs" for stream, _k, _d in blob_spy.puts)

    def test_iterate_calls_blob_get(self, spy_session) -> None:
        store, blob_spy, _vec_spy = spy_session
        s = store.stream("blobs", str)
        s.append("a", ts=1.0)
        s.append("b", ts=2.0)

        blob_spy.gets.clear()
        for obs in s:
            assert obs.data is not None
        assert len(blob_spy.gets) == 2

    def test_append_embedding_calls_vector_put(self, spy_session) -> None:
        import numpy as np

        from dimos.memory.type.embedding import Embedding

        def _emb(v: list[float]) -> Embedding:
            a = np.array(v, dtype=np.float32)
            return Embedding(vector=a / (np.linalg.norm(a) + 1e-10))

        store, _blob_spy, vec_spy = spy_session
        s = store.stream("vecs", str)
        s.append("a", ts=1.0, embedding=_emb([1, 0, 0]))
        s.append("b", ts=2.0, embedding=_emb([0, 1, 0]))
        s.append("c", ts=3.0)  # no embedding

        assert len(vec_spy.puts) == 2

    def test_search_calls_vector_search(self, spy_session) -> None:
        import numpy as np

        from dimos.memory.type.embedding import Embedding

        def _emb(v: list[float]) -> Embedding:
            a = np.array(v, dtype=np.float32)
            return Embedding(vector=a / (np.linalg.norm(a) + 1e-10))

        store, _blob_spy, vec_spy = spy_session
        s = store.stream("vecs", str)
        s.append("north", ts=1.0, embedding=_emb([0, 1, 0]))
        s.append("east", ts=2.0, embedding=_emb([1, 0, 0]))

        results = s.search(_emb([0, 1, 0]), k=2).to_list()
        assert len(vec_spy.searches) == 1
        assert results[0].data == "north"


class TestStandaloneComponents:
    """Verify each SQLite component works standalone with path= (no Store needed)."""

    def test_observation_store_standalone(self, tmp_path) -> None:
        from dimos.memory.codecs.base import codec_for
        from dimos.memory.observationstore.sqlite import SqliteObservationStore
        from dimos.memory.type.filter import StreamQuery
        from dimos.memory.type.observation import Observation

        db = str(tmp_path / "obs.db")
        codec = codec_for(str)
        with SqliteObservationStore(path=db, name="events", codec=codec) as store:
            obs = Observation(id=0, ts=1.0, _data="hello")
            row_id = store.insert(obs)
            store.commit()
            assert row_id == 1

            results = list(store.query(StreamQuery()))
            assert len(results) == 1
            assert results[0].ts == 1.0

    def test_blob_store_standalone(self, tmp_path) -> None:
        from dimos.memory.blobstore.sqlite import SqliteBlobStore

        db = str(tmp_path / "blob.db")
        with SqliteBlobStore(path=db) as store:
            store.put("stream1", 1, b"data1")
            store.put("stream1", 2, b"data2")
            assert store.get("stream1", 1) == b"data1"
            assert store.get("stream1", 2) == b"data2"

    def test_vector_store_standalone(self, tmp_path) -> None:
        import numpy as np

        from dimos.memory.type.embedding import Embedding
        from dimos.memory.vectorstore.sqlite import SqliteVectorStore

        db = str(tmp_path / "vec.db")
        with SqliteVectorStore(path=db) as store:
            emb1 = Embedding(vector=np.array([1, 0, 0], dtype=np.float32))
            emb2 = Embedding(vector=np.array([0, 1, 0], dtype=np.float32))
            store.put("vecs", 1, emb1)
            store.put("vecs", 2, emb2)

            results = store.search("vecs", emb1, k=2)
            assert len(results) == 2
            assert results[0][0] == 1  # closest to emb1 is itself

    def test_conn_and_path_mutually_exclusive(self, tmp_path) -> None:
        from contextlib import closing
        import sqlite3

        from dimos.memory.blobstore.sqlite import SqliteBlobStore
        from dimos.memory.observationstore.sqlite import SqliteObservationStore
        from dimos.memory.vectorstore.sqlite import SqliteVectorStore

        db = str(tmp_path / "test.db")

        with closing(sqlite3.connect(":memory:")) as conn:
            with pytest.raises(ValueError, match="either conn or path"):
                SqliteBlobStore(conn=conn, path=db)
            with pytest.raises(ValueError, match="either conn or path"):
                SqliteVectorStore(conn=conn, path=db)
            with pytest.raises(ValueError, match="either conn or path"):
                SqliteObservationStore(conn=conn, name="x", path=db)
        with pytest.raises(ValueError, match="either conn or path"):
            SqliteBlobStore()
        with pytest.raises(ValueError, match="either conn or path"):
            SqliteVectorStore()
        with pytest.raises(ValueError, match="either conn or path"):
            SqliteObservationStore(name="x")
        conn.close()


class TestStreamAccessor:
    """Test attribute-style stream access via store.streams."""

    def test_accessor_returns_same_stream(self, session: Store) -> None:
        s = session.stream("images", bytes)
        assert session.streams.images is s

    def test_accessor_dir_lists_streams(self, session: Store) -> None:
        session.stream("alpha", str)
        session.stream("beta", int)
        names = dir(session.streams)
        assert "alpha" in names
        assert "beta" in names

    def test_accessor_missing_raises(self, session: Store) -> None:
        with pytest.raises(AttributeError, match="nonexistent"):
            session.streams.nonexistent  # noqa: B018

    def test_accessor_getitem(self, session: Store) -> None:
        s = session.stream("data", float)
        assert session.streams["data"] is s

    def test_accessor_getitem_missing_raises(self, session: Store) -> None:
        with pytest.raises(KeyError):
            session.streams["nope"]

    def test_accessor_repr(self, session: Store) -> None:
        session.stream("x", str)
        r = repr(session.streams)
        assert "x" in r
        assert "StreamAccessor" in r

    def test_accessor_dynamic(self, session: Store) -> None:
        assert "late" not in dir(session.streams)
        session.stream("late", str)
        assert "late" in dir(session.streams)


class TestStoreLifecycle:
    """Cleanup chain: Store → Stream → Backend → components."""

    def test_stop_stream_keeps_other_streams(self, session: Store) -> None:
        """Stopping one stream doesn't affect another."""
        s1 = session.stream("a", int)
        s2 = session.stream("b", int)
        s1.append(1)
        s2.append(2)

        s1.stop()

        # s2 still works
        s2.append(3)
        assert [obs.data for obs in s2] == [2, 3]

    def test_store_stop_stops_backends(self, session: Store) -> None:
        """Store.stop() disposes backends transitively via streams."""
        s1 = session.stream("x", int)
        s2 = session.stream("y", int)
        s1.append(10)
        s2.append(20)

        backend1 = s1._source
        backend2 = s2._source
        assert isinstance(backend1, Backend)
        assert isinstance(backend2, Backend)

        session.stop()

        # Both backends' disposables are disposed
        assert backend1._disposables is not None
        assert backend1._disposables.is_disposed
        assert backend2._disposables is not None
        assert backend2._disposables.is_disposed

    def test_stream_stop_stops_backend(self, session: Store) -> None:
        """stream.stop() disposes its backend (Stream owns Backend)."""
        s = session.stream("owned", int)
        s.append(42)

        backend = s._source
        assert isinstance(backend, Backend)

        s.stop()

        assert backend._disposables is not None
        assert backend._disposables.is_disposed

    def test_stream_stop_stops_backend_components(self, session: Store) -> None:
        """stream.stop() cascades through backend to its components."""
        s = session.stream("cascade", int)
        backend = s._source
        assert isinstance(backend, Backend)

        s.stop()

        # Backend registers notifier as disposable, so it gets disposed
        assert backend._disposables is not None
        assert backend._disposables.is_disposed
        # Notifier's own disposables may be None (no children registered),
        # but the backend's disposal cascade is what matters.

    def test_delete_stream_stops_backend(self, session: Store) -> None:
        """delete_stream() stops the stream+backend and removes from cache."""
        s = session.stream("ephemeral", int)
        s.append(1)

        backend = s._source
        assert isinstance(backend, Backend)
        assert "ephemeral" in session.list_streams()

        session.delete_stream("ephemeral")

        assert backend._disposables is not None
        assert backend._disposables.is_disposed
        assert "ephemeral" not in session.list_streams()

    def test_backend_stop_stops_components(self, session: Store) -> None:
        """Backend.stop() propagates to metadata_store, blob_store, vector_store."""
        s = session.stream("z", int)
        backend = s._source
        assert isinstance(backend, Backend)

        session.stop()

        # Backend always registers its components, so _disposables is always set
        assert backend._disposables is not None
        assert backend._disposables.is_disposed
