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

"""Concrete composite Backend that orchestrates ObservationStore + BlobStore + VectorStore + Notifier."""

from __future__ import annotations

from collections import deque
from contextlib import contextmanager, nullcontext
from dataclasses import replace
from functools import cache
import heapq
from itertools import islice
from typing import TYPE_CHECKING, Any, Generic, TypeVar

from dimos.core.resource import CompositeResource
from dimos.memory.codecs.base import Codec, codec_id
from dimos.memory.notifier.subject import SubjectNotifier
from dimos.memory.type.filter import PredicateFilter
from dimos.memory.type.observation import _UNLOADED

if TYPE_CHECKING:
    from collections.abc import Iterator

    from reactivex.abc import DisposableBase

    from dimos.memory.blobstore.base import BlobStore
    from dimos.memory.buffer import BackpressureBuffer
    from dimos.memory.notifier.base import Notifier
    from dimos.memory.observationstore.base import ObservationStore
    from dimos.memory.type.filter import StreamQuery
    from dimos.memory.type.observation import Observation
    from dimos.memory.vectorstore.base import VectorStore

T = TypeVar("T")


@contextmanager
def closing_rows(rows: Iterator[Observation[T]]) -> Iterator[Iterator[Observation[T]]]:
    """Release a cursor even if an exception traceback keeps its filters alive."""
    try:
        yield rows
    finally:
        close = getattr(rows, "close", None)
        if callable(close):
            close()


def timestamp_bounds(
    rows: Iterator[Observation[Any]], order: StreamQuery | None = None
) -> tuple[float, float]:
    """Reduce a finite view, optionally applying a pending timestamp or ID sort and page."""
    times = (row.ts for row in rows)
    if order is not None and (order.offset_val or order.limit_val is not None):
        # Keep only metadata, never the frames captured by each observation's loader.
        # Earlier rows win ID ties in both directions, as in StreamQuery.apply.
        offset = order.offset_val or 0
        sign = 1 if order.order_desc else -1
        by_id = order.order_field == "id"
        ranks = (
            (sign * ((row.id or 0) if by_id else row.ts), -index, row.ts)
            for index, row in enumerate(rows)
        )
        if order.limit_val is None:
            # Every row displaced from the skipped prefix belongs to the suffix.
            try:
                skipped = islice(ranks, offset)
            except ValueError:
                # A full sort evaluates its input before slicing validates the offset.
                deque(ranks, maxlen=0)
                raise
            prefix = list(skipped)
            heapq.heapify(prefix)
            times = (heapq.heappushpop(prefix, rank)[2] for rank in ranks)
        else:
            page = heapq.nlargest(offset + order.limit_val, ranks)
            times = (
                timestamp for _, _, timestamp in islice(islice(page, offset, None), order.limit_val)
            )
    try:
        low = high = next(times)
    except StopIteration:
        raise LookupError("No matching observation") from None
    for timestamp in times:
        low = min(low, timestamp)
        high = max(high, timestamp)
    return low, high


class Backend(CompositeResource, Generic[T]):
    """Orchestrates metadata, blob, vector, and live stores for one stream.
    (encode → insert → store blob → index vector → notify) lives here,
    """

    def __init__(
        self,
        *,
        metadata_store: ObservationStore[T],
        codec: Codec[Any],
        data_type: type = object,
        blob_store: BlobStore | None = None,
        vector_store: VectorStore | None = None,
        notifier: Notifier[T] | None = None,
        eager_blobs: bool = False,
    ) -> None:
        super().__init__()
        self.metadata_store = self.register_disposable(metadata_store)
        self.codec = codec
        self.data_type = data_type
        if issubclass(data_type, (int, float)):
            # As in append(), every payload of this type is stored inline.
            metadata_store.inline_type = data_type
        self.blob_store = self.register_disposable(blob_store) if blob_store else None
        self.vector_store = self.register_disposable(vector_store) if vector_store else None
        self.notifier: Notifier[T] = self.register_disposable(notifier or SubjectNotifier())
        self.eager_blobs = eager_blobs

    def start(self) -> None:
        self.metadata_store.start()
        if self.blob_store is not None:
            self.blob_store.start()
        if self.vector_store is not None:
            self.vector_store.start()

    @property
    def name(self) -> str:
        return self.metadata_store.name

    def size_bytes(self) -> int | None:
        """Total stored payload bytes for this stream, or None if not cheaply knowable."""
        if self.blob_store is not None:
            return self.blob_store.size_bytes(self.name)
        return self.metadata_store.size_bytes()

    def _make_loader(self, row_id: int) -> Any:
        bs = self.blob_store
        if bs is None:
            raise RuntimeError("BlobStore required but not configured")
        name, codec = self.name, self.codec

        def loader() -> Any:
            raw = bs.get(name, row_id)
            return codec.decode(raw)

        return loader

    def append(self, obs: Observation[T]) -> Observation[T]:
        # Materialize lazy payloads (e.g. from with_pose()/tag()/derived
        # streams) in place — validation and encoding below read obs._data,
        # and we must encode it to store anyway.
        payload = obs.data

        # Validate payload type matches stream type
        if self.data_type is not object and not isinstance(payload, self.data_type):
            raise TypeError(
                f"Stream expects {self.data_type.__qualname__}, got {type(payload).__qualname__}"
            )
        obs.data_type = self.data_type

        # Encode payload before any locking (avoids holding locks during IO)
        encoded: bytes | None = None
        if self.blob_store is not None and self.metadata_store.inline_value(payload) is None:
            encoded = self.codec.encode(payload)

        # One transaction per append: hold the store's lock from insert to commit/rollback.
        with getattr(self.metadata_store, "transaction_lock", nullcontext()):
            try:
                # Insert metadata, get assigned id
                row_id = self.metadata_store.insert(obs)
                obs.id = row_id

                if encoded is not None:
                    assert self.blob_store is not None
                    self.blob_store.put(self.name, row_id, encoded)
                    # Replace inline data with lazy loader
                    obs._data = _UNLOADED
                    obs._loader = self._make_loader(row_id)

                # Store embedding vector
                if self.vector_store is not None:
                    emb = getattr(obs, "embedding", None)
                    if emb is not None:
                        self.vector_store.put(self.name, row_id, emb)

                # Commit if the metadata store supports it (e.g. SqliteObservationStore)
                if hasattr(self.metadata_store, "commit"):
                    self.metadata_store.commit()
            except BaseException:
                if hasattr(self.metadata_store, "rollback"):
                    self.metadata_store.rollback()
                raise

        self.notifier.notify(obs)
        return obs

    def iterate(self, query: StreamQuery) -> Iterator[Observation[T]]:
        if query.search_vec is not None and query.live_buffer is not None:
            raise TypeError("Cannot combine .search() with .live() — search is a batch operation.")
        buf = query.live_buffer
        if buf is not None:
            sub = self.notifier.subscribe(buf)
            return self._iterate_live(query, buf, sub)
        return self._iterate_snapshot(query)

    def _attach_loaders(
        self, it: Iterator[Observation[T]], *, defer_blobs: bool = False
    ) -> Iterator[Observation[T]]:
        """Attach lazy blob loaders and data_type to observations from the metadata store."""
        if self.blob_store is None:
            for obs in it:
                obs.data_type = self.data_type
                yield obs
            return
        for obs in it:
            obs.data_type = self.data_type
            if obs._loader is None and isinstance(obs._data, type(_UNLOADED)):
                obs._loader = self._make_loader(obs.id)
            if defer_blobs and obs._loader is not None:
                # An eager join normally returns a single decoded object for load() and data.
                obs._loader = cache(obs._loader)
            yield obs

    def _iterate_snapshot(
        self, query: StreamQuery, *, defer_blobs: bool = False
    ) -> Iterator[Observation[T]]:
        self.metadata_store.warn_if_unposed(query)
        if query.search_vec is not None and self.vector_store is not None:
            yield from self._vector_search(query)
            return

        store = self.metadata_store
        # Only a deferred join needs a cached loader. External predicates see lazy rows.
        defer_join = defer_blobs and store.joins_blobs
        rows = store.query_for_bounds(query) if defer_join else store.query(query)
        with closing_rows(rows):
            observations = self._attach_loaders(rows, defer_blobs=defer_join)
            # Apply Python post-filters after loaders are attached (so obs.data works).
            python_filters = getattr(store, "_pending_python_filters", None)
            if python_filters:
                pending_query = getattr(store, "_pending_query", None)
                observations = (
                    observation
                    for observation in observations
                    if all(post_filter.matches(observation) for post_filter in python_filters)
                )
                if pending_query and pending_query.offset_val:
                    observations = islice(observations, pending_query.offset_val, None)
                if pending_query and pending_query.limit_val is not None:
                    observations = islice(observations, pending_query.limit_val)

            if self.eager_blobs and self.blob_store is not None and not defer_blobs:
                for observation in observations:
                    observation.data  # noqa: B018 -- eagerly trigger the lazy blob loader
                    yield observation
            else:
                yield from observations

    def _vector_search(self, query: StreamQuery) -> Iterator[Observation[T]]:
        vs = self.vector_store
        assert vs is not None and query.search_vec is not None

        hits = vs.search(self.name, query.search_vec, query.search_k)
        if not hits:
            return

        ids = [h[0] for h in hits]
        obs_list = list(self._attach_loaders(iter(self.metadata_store.fetch_by_ids(ids))))
        obs_by_id = {obs.id: obs for obs in obs_list}

        # Preserve VectorStore ranking order
        ranked: list[Observation[T]] = []
        for obs_id, sim in hits:
            match = obs_by_id.get(obs_id)
            if match is None:
                continue
            if not all(f.matches(match) for f in query.filters):
                continue
            ranked.append(match.derive_lazy(embedding=query.search_vec, similarity=sim))

        # Apply remaining query ops (filters already applied; skip vector search)
        rest = replace(query, search_vec=None, search_k=None, filters=())
        yield from rest.apply(iter(ranked))

    def _iterate_live(
        self,
        query: StreamQuery,
        buf: BackpressureBuffer[Observation[T]],
        sub: DisposableBase,
    ) -> Iterator[Observation[T]]:
        from dimos.memory.buffer import ClosedError

        eager = self.eager_blobs and self.blob_store is not None

        try:
            # Backfill phase
            last_id = -1
            for obs in self._iterate_snapshot(query):
                last_id = max(last_id, obs.id)
                yield obs

            # Live tail
            filters = query.filters
            while True:
                obs = buf.take()
                if obs.id <= last_id:
                    continue
                last_id = obs.id
                if filters and not all(f.matches(obs) for f in filters):
                    continue
                if eager:
                    obs.data  # noqa: B018 -- eagerly trigger the lazy blob loader
                yield obs
        except (ClosedError, StopIteration):
            pass
        finally:
            sub.dispose()

    def query_time_range(self, query: StreamQuery) -> tuple[float, float]:
        if query.search_vec is None:
            # Only an unpaged selection has the same members in either order.
            if (
                query.limit_val is None
                and not query.offset_val
                and query.order_field in (None, "ts", "id")
                and query.search_text is None
                and any(isinstance(item, PredicateFilter) for item in query.filters)
                and self.metadata_store.can_seek_time(query)
            ):

                def endpoint(descending: bool) -> float:
                    ordered = replace(query, order_field="ts", order_desc=descending, limit_val=1)
                    return timestamp_bounds(self._iterate_snapshot(ordered, defer_blobs=True))[0]

                return endpoint(False), endpoint(True)

            bounds = self.metadata_store.native_time_range(query)
            if bounds is not None:
                return bounds
        return timestamp_bounds(self._iterate_snapshot(query, defer_blobs=True))

    def count(self, query: StreamQuery) -> int:
        if query.search_vec:
            return sum(1 for _ in self.iterate(query))
        if any(isinstance(f, PredicateFilter) for f in query.filters):
            # As for bounds, only the predicate needs access to payloads.
            return sum(1 for _ in self._iterate_snapshot(query, defer_blobs=True))
        self.metadata_store.warn_if_unposed(query)
        return self.metadata_store.count(query)

    def serialize(self) -> dict[str, Any]:
        """Serialize the fully-resolved backend config to a dict."""
        return {
            "data_type": f"{self.data_type.__module__}.{self.data_type.__qualname__}",
            "codec_id": codec_id(self.codec),
            "eager_blobs": self.eager_blobs,
            "metadata_store": self.metadata_store.serialize()
            if hasattr(self.metadata_store, "serialize")
            else None,
            "blob_store": self.blob_store.serialize() if self.blob_store else None,
            "vector_store": self.vector_store.serialize() if self.vector_store else None,
            "notifier": self.notifier.serialize(),
        }
