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

from __future__ import annotations

from collections import namedtuple
from dataclasses import replace
from functools import cache
from math import isfinite
import sys
import time
from typing import TYPE_CHECKING, Any, Generic, cast, overload
import warnings

if sys.version_info >= (3, 13):
    from typing import TypeVar
else:
    from typing_extensions import TypeVar

from dimos.core.resource import CompositeResource
from dimos.memory.backend import Backend
from dimos.memory.buffer import BackpressureBuffer, KeepLast
from dimos.memory.transform import FnIterTransformer, FnTransformer, Transformer
from dimos.memory.type.filter import (
    AfterFilter,
    AtFilter,
    BeforeFilter,
    Filter,
    NearFilter,
    PredicateFilter,
    StreamQuery,
    TagsFilter,
    TimeRangeFilter,
)
from dimos.memory.type.observation import _UNLOADED, EmbeddedObservation, Observation
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.utils.human import human_bytes
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator

    import reactivex
    from reactivex.abc import DisposableBase, ObserverBase

    from dimos.models.embedding.base import Embedding

T = TypeVar("T")
R = TypeVar("R")
O = TypeVar("O", bound=Observation[Any], default=Observation[T])
logger = setup_logger()


@cache
def _pair_class(field_a: str, field_b: str) -> type:
    """Cached ``AlignedPair`` namedtuple with fields named after the two streams.

    ``rename=True`` so any non-identifier or duplicate name degrades to ``_0`` /
    ``_1`` rather than raising — index access (``pair[0]``) always works.
    """
    return namedtuple("AlignedPair", [field_a, field_b], rename=True)  # type: ignore[misc]


def _nearest_align_iter(
    primary_iter: Iterator[Observation[Any]],
    secondary_iter: Iterator[Observation[Any]],
    tolerance: float,
    pair_class: type,
) -> Iterator[Observation[Any]]:
    """Streaming two-pointer nearest-ts merge over ts-ascending iterators.

    The secondary cursor catches up to each primary; the nearest secondary is
    whichever of the two bracketing it (the last one at/before ``p`` or the
    first one after) is closer. O(1) state — only those two are held, never a
    window — so it streams over arbitrarily long (including live) inputs.
    """
    secondary = iter(secondary_iter)
    prev: Observation[Any] | None = None  # last secondary with ts <= p.ts
    nxt: Observation[Any] | None = next(secondary, None)  # first secondary after prev

    for p in primary_iter:
        # Advance the cursor until `nxt` sits past `p`; `prev` trails just behind.
        while nxt is not None and nxt.ts < p.ts:
            prev = nxt
            nxt = next(secondary, None)

        # Nearest is the closer of the two bracketing secondaries.
        if prev is None:
            best = nxt
        elif nxt is None:
            best = prev
        else:
            best = prev if (p.ts - prev.ts) <= (nxt.ts - p.ts) else nxt

        if best is not None and abs(best.ts - p.ts) <= tolerance:
            yield p.derive(data=pair_class(p, best))


class Stream(CompositeResource, Generic[T, O]):
    """Lazy, pull-based stream over observations.

    Every filter/transform method returns a new Stream — no computation
    happens until iteration. Backends handle query application for stored
    data; transform sources apply filters as Python predicates.

    Implements CompositeResource so subscriptions created via ``.subscribe()``
    are tracked and disposed on ``stop()``.

    An *unbound* stream (``Stream()``) records a chain of transforms
    without a real source. Use ``.chain()`` to apply it to a bound stream::

        pipeline = Stream().transform(VoxelMapTransformer()).map(postprocess)
        store.stream("lidar", PointCloud2).live().chain(pipeline)
    """

    def __init__(
        self,
        source: Backend[T] | Stream[Any, Any] | None = None,
        *,
        transform: Transformer[Any, T] | None = None,
        query: StreamQuery = StreamQuery(),
    ) -> None:
        super().__init__()
        self._source = source
        if source is not None:
            self.register_disposable(source)
        self._transform = transform
        self._query = query

    def stop(self) -> None:
        buf = self._query.live_buffer
        if buf is not None:
            buf.close()
        super().stop()

    def __str__(self) -> str:
        # Walk the source chain to collect (xf, query) pairs
        chain: list[tuple[Any, StreamQuery]] = []
        current: Any = self
        while isinstance(current, Stream):
            chain.append((current._transform, current._query))
            current = current._source
        chain.reverse()  # innermost first

        # current is the Backend (or None for unbound)
        if current is None:
            result = "Stream(unbound)"
        else:
            name = getattr(current, "name", "?")
            result = f'Stream("{name}")'

        for xf, query in chain:
            if xf is not None:
                result += f" -> {xf}"
            q_str = str(query)
            if q_str:
                result += f" | {q_str}"

        return result

    @property
    def name(self) -> str | None:
        """Backing stream's name (``None`` if unbound), inherited through transforms."""
        current: Any = self
        while isinstance(current, Stream):
            current = current._source
        return None if current is None else cast("str", current.name)

    @property
    def data_type(self) -> type | None:
        """Backing stream's payload type (``None`` if unbound), inherited through transforms."""
        current: Any = self
        while isinstance(current, Stream):
            current = current._source
        return None if current is None else cast("type", current.data_type)

    def is_live(self) -> bool:
        """True if this stream (or any ancestor in the chain) is in live mode."""
        if self._query.live_buffer is not None:
            return True
        if isinstance(self._source, Stream):
            return self._source.is_live()
        return False

    def __iter__(self) -> Iterator[O]:
        if self._source is None:
            raise TypeError(
                "Cannot iterate an unbound stream. Use .chain() to apply it to a real stream first."
            )
        if isinstance(self._source, Stream):
            return self._iter_transform()
        # Backend handles all query application (including live if requested)
        return cast("Iterator[O]", self._source.iterate(self._query))

    def _iter_transform(self) -> Iterator[O]:
        """Iterate a transform source, applying query filters in Python."""
        assert isinstance(self._source, Stream) and self._transform is not None
        it = self._transform(iter(self._source))
        if any(isinstance(f, NearFilter) for f in self._query.filters):
            it = self._warn_if_unposed_transform(it)
        return cast("Iterator[O]", self._query.apply(it, live=self.is_live()))

    def _warn_if_unposed_transform(self, it: Iterator[Observation[T]]) -> Iterator[Observation[T]]:
        """Check transformed observations as they pass through, warning only at exhaustion."""
        seen = False
        has_pose = False
        for obs in it:
            seen = True
            has_pose = has_pose or obs.pose_tuple is not None
            yield obs
        if seen and not has_pose:
            warnings.warn(
                f"Transformed stream {self.name!r} has no attached poses, so near() "
                "cannot return results. Attach poses before applying near().",
                stacklevel=1,
            )

    def _replace_query(self, **overrides: Any) -> Stream[T, O]:
        return Stream(
            self._source, transform=self._transform, query=replace(self._query, **overrides)
        )

    def _with_filter(self, f: Filter) -> Stream[T, O]:
        return self._replace_query(filters=(*self._query.filters, f))

    def after(self, t: float) -> Stream[T, O]:
        return self._with_filter(AfterFilter(t))

    def before(self, t: float) -> Stream[T, O]:
        return self._with_filter(BeforeFilter(t))

    def time_range(self, t1: float, t2: float) -> Stream[T, O]:
        """Select observations between absolute epoch seconds, including both bounds.

        Returns a query stream, not an observation. Use ``range_time`` for
        offsets relative to this stream's first observation.
        """
        return self._with_filter(TimeRangeFilter(t1, t2))

    def at(self, t: float, tolerance: float = 1.0) -> Stream[T, O]:
        """Select every observation within ``tolerance`` seconds of epoch time ``t``.

        Both tolerance bounds are inclusive. Returns a query stream rather
        than the nearest observation; ``first()`` selects its first match.
        """
        return self._with_filter(AtFilter(t, tolerance))

    def at_relative(self, t: float, tolerance: float = 1.0) -> Stream[T, O]:
        """Like ``at``, with seconds from this stream's current first observation.

        Existing filters affect the origin. The result is a query stream.
        """
        t0 = self.first().ts
        return self.at(t0 + t, tolerance=tolerance)

    def near(self, pose: Any, radius: float) -> Stream[T, O]:
        # Accept Pose/PoseStamped (any object with `.position`), Vector3,
        # numpy arrays, or (x, y, z) tuples — Vector3() handles the rest.
        if hasattr(pose, "position"):
            pose = pose.position
        return self._with_filter(NearFilter(Vector3(pose), radius))

    def tags(self, **tags: Any) -> Stream[T, O]:
        return self._with_filter(TagsFilter(tags))

    def order_by(self, field: str, desc: bool = False) -> Stream[T, O]:
        return self._replace_query(order_field=field, order_desc=desc)

    def limit(self, k: int) -> Stream[T, O]:
        return self._replace_query(limit_val=k)

    def offset(self, n: int) -> Stream[T, O]:
        return self._replace_query(offset_val=n)

    # Windowing helpers — None on either bound means unbounded on that side.
    # Index helpers (``*_seek``) count observations; time helpers (``*_time``)
    # are relative to the first observation; ``*_timestamp`` is absolute epoch.
    def from_seek(self, i: int | None) -> Stream[T, O]:
        """Window by index: drop the first ``i`` observations."""
        return self if i is None else self.offset(i)

    def to_seek(self, i: int | None) -> Stream[T, O]:
        """Window by index: keep the first ``i`` observations."""
        return self if i is None else self.limit(i)

    def range_seek(self, start: int | None, stop: int | None) -> Stream[T, O]:
        """Window by index: observations ``[start, stop)``."""
        s = self if start is None else self.offset(start)
        return s if stop is None else s.limit(stop - (start or 0))

    def from_time(self, seconds: float | None) -> Stream[T, O]:
        """Keep observations from ``seconds`` after the first (relative)."""
        if seconds is None:
            return self
        try:
            t0 = self.first().ts
        except LookupError:
            return self  # already empty → empty window, not a crash
        return self.after(t0 + seconds)

    def to_time(self, seconds: float | None) -> Stream[T, O]:
        """Keep ``seconds`` of observations from the current start (relative duration)."""
        if seconds is None:
            return self
        try:
            t0 = self.first().ts
        except LookupError:
            return self
        return self.before(t0 + seconds)

    def range_time(self, start: float | None, stop: float | None) -> Stream[T, O]:
        """Select observations strictly between offsets from this stream's first.

        Offsets are seconds, not epoch timestamps. Each provided bound is
        exclusive. Existing filters affect the first observation and hence
        the origin. Returns a query stream; use ``time_range`` for epoch bounds.
        """
        if start is None and stop is None:
            return self
        try:
            t0 = self.first().ts
        except LookupError:
            return self
        s = self if start is None else self.after(t0 + start)
        return s if stop is None else s.before(t0 + stop)

    def from_timestamp(self, ts: float | None) -> Stream[T, O]:
        """Keep observations after absolute epoch ``ts``."""
        return self if ts is None else self.after(ts)

    def to_timestamp(self, ts: float | None) -> Stream[T, O]:
        """Keep observations up to absolute epoch ``ts``."""
        return self if ts is None else self.before(ts)

    def search(self, query: Embedding, k: int | None = None) -> Stream[T, EmbeddedObservation[T]]:
        """Rank observations by cosine similarity to *query*.

        Returns a stream whose observations are :class:`EmbeddedObservation`
        with ``.similarity`` populated.

        If *k* is omitted, unbounded backends return all scored hits and
        bounded backends (e.g. sqlite-vec) apply their own default cap.
        """
        new_q = StreamQuery(
            filters=self._query.filters,
            order_field=self._query.order_field,
            order_desc=self._query.order_desc,
            limit_val=self._query.limit_val,
            offset_val=self._query.offset_val,
            live_buffer=self._query.live_buffer,
            search_vec=query,
            search_k=k,
            search_text=self._query.search_text,
        )
        return Stream(self._source, transform=self._transform, query=new_q)

    def search_text(self, text: str) -> Stream[T, O]:
        """Filter observations whose data contains *text*.

        ListObservationStore does case-insensitive substring match;
        SqliteObservationStore (future) pushes down to FTS5.
        """
        return self._replace_query(search_text=text)

    def filter(self, pred: Callable[[O], bool]) -> Stream[T, O]:
        """Filter by arbitrary predicate on the full Observation."""
        return self._with_filter(PredicateFilter(cast("Callable[[Observation[Any]], bool]", pred)))

    def tap(self, fn: Callable[[O], Any]) -> Stream[T, O]:
        """Call *fn* on each observation without changing it."""

        def _tap(upstream: Iterator[Observation[T]]) -> Iterator[Observation[T]]:
            for obs in upstream:
                fn(cast("O", obs))
                yield obs

        return cast("Stream[T, O]", self.transform(FnIterTransformer(_tap)))

    def scan_data(self, state: Any, fn: Callable[[Any, O], tuple[Any, R]]) -> Stream[R]:
        """Stateful map: ``fn(state, obs) -> (new_state, new_data)``.

        Each observation is yielded with ``.data`` replaced by ``new_data``.
        """

        def _scan(upstream: Iterator[Observation[T]]) -> Iterator[Observation[R]]:
            s = state
            for obs in upstream:
                s, val = fn(s, cast("O", obs))
                yield obs.derive(data=val)

        return self.transform(FnIterTransformer(_scan))

    def map(self, fn: Callable[[O], Observation[R]]) -> Stream[R]:
        """Map each observation to a new observation (possibly of a new data type)."""
        return self.transform(FnTransformer(lambda obs: fn(cast("O", obs))))

    def map_data(self, fn: Callable[[O], R]) -> Stream[R]:
        """Transform each observation's data via callable."""
        return self.transform(FnTransformer(lambda obs: obs.derive(data=fn(cast("O", obs)))))

    def transform(
        self,
        xf: Transformer[T, R] | Callable[[Iterator[Observation[T]]], Iterator[Observation[R]]],
    ) -> Stream[R]:
        """Wrap this stream with a transformer. Returns a new lazy Stream.

        Accepts a ``Transformer`` subclass or a bare callable / generator
        function with the same ``Iterator[Obs] → Iterator[Obs]`` signature::

            def detect(upstream):
                for obs in upstream:
                    yield obs.derive(data=run_detector(obs.data))

            images.transform(detect).save(detections)
        """
        if not isinstance(xf, Transformer):
            xf = FnIterTransformer(xf)
        return Stream(source=self, transform=xf, query=StreamQuery())

    def align(self, other: Stream[Any, Any], *, tolerance: float) -> Stream[Any]:
        """Pair each observation with the nearest-in-time one from *other*.

        The primary (``self``) drives; for each primary the nearest secondary
        within ``|Δts| <= tolerance`` is paired, others are skipped. The merge
        is a single forward pass that assumes **both streams iterate in
        ascending ts** — true for live streams (arrival order) and for stored
        streams in insertion order; prepend ``.order_by("ts")`` on a side whose
        iteration order isn't chronological. Source-agnostic: stored,
        transformed, and live streams all work (a live side simply never ends).

        The output ``Observation`` carries the primary's ``ts``, ``pose``,
        ``tags``. ``obs.data`` is an ``AlignedPair`` namedtuple whose fields are
        named after each side's stream (e.g. ``pair.lidar`` / ``pair.odom``),
        with ``pair[0]`` / ``pair[1]`` index access always available. Each
        field is the full :class:`Observation` from that side. Field names fall
        back to ``primary`` / ``secondary`` when a stream is unnamed or both
        share a name.
        """
        field_a, field_b = self.name, other.name
        if not field_a or not field_b or field_a == field_b:
            field_a, field_b = "primary", "secondary"
        pair_class = _pair_class(field_a, field_b)

        def _align(upstream: Iterator[Observation[Any]]) -> Iterator[Observation[Any]]:
            return _nearest_align_iter(upstream, iter(other), tolerance, pair_class)

        return self.transform(FnIterTransformer(_align))

    def live(self, buffer: BackpressureBuffer[Observation[Any]] | None = None) -> Stream[T, O]:
        """Return a stream whose iteration never ends — backfill then live tail.

        All backends support live mode via their built-in ``Notifier``.
        Call .live() before .transform(), not after.

        Default buffer: KeepLast(). The backend handles subscription, dedup,
        and backpressure — how it does so is its business.
        """
        if isinstance(self._source, Stream) or self._source is None:
            raise TypeError(
                "Cannot call .live() on a transform/unbound stream. "
                "Call .live() on the source stream, then .transform()."
            )
        buf = buffer if buffer is not None else KeepLast()
        return self._replace_query(live_buffer=buf)

    def save(self, target: Stream[T, O]) -> Stream[T, O]:
        """Lazy pass-through that appends each observation to *target*'s backend.

        Iteration drives both the passthrough and the appends — pick a terminal
        (``.drain()`` sync, ``.drain_thread()`` background, ``.to_list()``,
        ``for obs in ...``).
        """
        if isinstance(target._source, Stream) or target._source is None:
            raise TypeError(
                "Cannot save to a transform/unbound stream. Target must be backend-backed."
            )
        backend = target._source

        def _save(upstream: Iterator[Observation[T]]) -> Iterator[Observation[T]]:
            for obs in upstream:
                backend.append(obs)
                yield obs

        return cast("Stream[T, O]", self.transform(FnIterTransformer(_save)))

    def to_list(self) -> list[O]:
        """Materialize all observations into a list."""
        if self.is_live():
            raise TypeError(
                ".to_list() on a live stream would block forever. "
                "Use .drain() or .save(target) instead."
            )
        return list(self)

    def _iter_metadata(self) -> Iterator[Observation[T]]:
        """Stored replay rows. Leave payload I/O to the consumer, even for eager streams."""
        if not isinstance(self._source, Backend) or self.is_live():
            raise TypeError("Metadata selection requires a stored snapshot")
        return self._source._iterate_snapshot(self._query, metadata_only=True)

    def first(self) -> O:
        """Return the first matching observation."""
        it = iter(self.limit(1))
        try:
            return next(it)
        except StopIteration:
            raise LookupError("No matching observation") from None

    def closest(self, timestamp: float, tolerance: float = 1.0) -> O:
        """Nearest observation in this stream view within tolerance, preferring earlier timestamps on ties."""
        if self.is_live():
            raise TypeError(".closest() requires a finite stream")
        query = self._query
        paginated = (
            query.limit_val is not None
            or bool(query.offset_val)
            or (query.search_vec is not None and query.search_k is not None)
        )
        # Pushing the time window into a paged query would change which rows occupy the page.
        filters = query.filters if paginated else (*query.filters, AtFilter(timestamp, tolerance))
        candidates = self._replace_query(filters=filters, nearest=(timestamp, tolerance))
        best: O | None = None
        best_key: tuple[float, float] | None = None
        it = iter(candidates)
        try:
            for obs in it:
                distance = abs(obs.ts - timestamp)
                if not (isfinite(distance) and distance <= tolerance):
                    continue
                if distance == 0:
                    best = obs
                    break
                key = (distance, obs.ts)
                if best_key is None or key < best_key:
                    best_key = key
                    best = obs
        finally:
            close = getattr(it, "close", None)
            if close is not None:
                close()
        if best is None:
            raise LookupError("No matching observation")
        if isinstance(self._source, Backend):
            self._source.materialize_nearest(best, query)
        return best

    def last(self) -> O:
        """Return the last matching observation (by timestamp)."""
        return self.order_by("ts", desc=True).first()

    def count(self) -> int:
        """Count matching observations."""
        if self._source is not None and not isinstance(self._source, Stream):
            return self._source.count(self._query)
        if self.is_live():
            raise TypeError(".count() on a live transform stream would block forever.")
        return sum(1 for _ in self)

    def exists(self) -> bool:
        """Check if any matching observation exists."""
        return next(iter(self.limit(1)), None) is not None

    def get_time_range(self) -> tuple[float, float]:
        """Return (min_ts, max_ts) for matching observations."""
        first = self.first()
        last = self.last()
        return (first.ts, last.ts)

    def prepare_repeat(self, obs: O) -> Callable[[], T] | None:
        """Install and return a zero-IO payload reloader on *obs* when backed by stored bytes."""
        source = self._source
        if isinstance(source, Backend) and source.blob_store is not None:
            if isinstance(obs._data, (int, float)):
                return None
            bs, name, codec, row_id = source.blob_store, source.name, source.codec, obs.id
            raw_cache: list[bytes] = []

            def load_cached() -> T:
                if not raw_cache:
                    raw_cache.append(bs.get(name, row_id))
                return cast("T", codec.decode(raw_cache[0]))

            if isinstance(obs._data, type(_UNLOADED)):
                obs._loader = load_cached
            return load_cached
        loader = obs._loader
        repeat_loader = getattr(loader, "repeat_loader", None)
        if repeat_loader is not None:
            obs._loader = repeat_loader()
        return obs._loader

    def size_bytes(self) -> int | None:
        """Total stored payload bytes, or None if unknown or the query narrows the stream."""
        q = self._query
        narrowed = (
            q.filters
            or q.limit_val is not None
            or q.offset_val
            or q.search_vec is not None
            or q.search_text is not None
        )
        if narrowed:
            return None
        if isinstance(self._source, Backend):
            return self._source.size_bytes()
        return None

    def summary(self) -> str:
        """Return a short human-readable summary: count, time range, avg frequency, size."""
        from datetime import datetime, timezone

        sz = self.size_bytes()
        size = f", {human_bytes(sz)}" if sz is not None else ""

        n = self.count()
        if n == 0:
            return f"{self}: empty"

        t0, t1 = self.get_time_range()
        fmt = "%Y-%m-%d %H:%M:%S"
        dt0 = datetime.fromtimestamp(t0, tz=timezone.utc).strftime(fmt)
        dt1 = datetime.fromtimestamp(t1, tz=timezone.utc).strftime(fmt)
        dur = t1 - t0
        hz = f", {(n - 1) / dur:.2f} Hz" if dur > 0 else ""
        return f"{self}: {n} items, {dt0} to {dt1} ({dur:.1f}s{hz}{size})"

    def materialize(self) -> Stream[T, O]:
        """Materialize into memory and return a replayable stream.

        Useful when you need to iterate the same results multiple times
        without re-running the upstream query. Payloads are loaded eagerly.
        The returned observations get new IDs; the source observations keep
        theirs, so copy source IDs into tags first when provenance matters.
        """
        from dimos.memory.store.memory import MemoryStore

        mem = MemoryStore()
        target = cast("Stream[T, O]", mem.stream("materialize"))
        copies = cast("Stream[T, O]", self.map(lambda obs: obs.derive_lazy()))
        copies.save(target).drain()
        return target

    def run(self) -> int:
        return self.drain()

    def drain(self) -> int:
        """Consume all observations, discarding results. Returns count consumed.

        Use for side-effect pipelines (e.g. live embed-and-store) where you
        don't need to collect results in memory.
        """
        n = 0
        for _ in self:
            n += 1
        return n

    def drain_thread(self) -> DisposableBase:
        """Drain this stream on the dimos thread pool; returns a disposable.

        A drain has no consumer to surface an iteration error, so it logs -
        a dead pipeline must not die silently.
        """
        return self.subscribe(
            lambda _: None,
            on_error=lambda e: logger.error("drain_thread() pipeline died: %s", e, exc_info=e),
        )

    def observable(self) -> reactivex.Observable[O]:
        """Convert this stream to an RxPY Observable.

        Iteration is scheduled on the dimos thread pool so subscribe() never
        blocks the calling thread.
        """
        import reactivex
        import reactivex.operators as ops

        from dimos.utils.threadpool import get_scheduler

        return reactivex.from_iterable(self).pipe(
            ops.subscribe_on(get_scheduler()),
        )

    def subscribe(
        self,
        on_next: Callable[[O], None] | ObserverBase[O] | None = None,
        on_error: Callable[[Exception], None] | None = None,
        on_completed: Callable[[], None] | None = None,
    ) -> DisposableBase:
        """Subscribe to this stream as an RxPY Observable.

        The subscription is tracked and disposed when this stream is stopped.
        """
        return self.register_disposable(
            self.observable().subscribe(  # type: ignore[call-overload]
                on_next=on_next,
                on_error=on_error,
                on_completed=on_completed,
            )
        )

    def chain(self, other: Stream[R, Any]) -> Stream[R]:
        """Append operations from an unbound stream to this stream.

        Extracts the transform/filter chain from *other* (which must be
        unbound) and replays it on top of ``self``::

            pipeline = Stream().transform(VoxelMapTransformer()).map(postprocess)
            store.stream("lidar").live().chain(pipeline)
        """
        ops: list[tuple[Transformer[Any, Any] | None, StreamQuery]] = []
        current: Stream[Any, Any] | None | Any = other
        found_root = False
        while isinstance(current, Stream):
            ops.append((current._transform, current._query))
            if current._source is None:
                found_root = True
                break
            current = current._source
        if not found_root:
            raise TypeError("Can only chain an unbound stream (created with Stream())")

        # Validate no unsupported query fields in the unbound chain
        for _, query in ops:
            if query.search_vec is not None or query.search_text is not None:
                raise TypeError("search() / search_text() cannot be used on unbound streams")
            if query.live_buffer is not None:
                raise TypeError("live() cannot be used on unbound streams")

        result: Stream[Any, Any] = self
        for xf, query in reversed(ops):
            if xf is not None:
                result = result.transform(xf)
            for f in query.filters:
                result = result._with_filter(f)
            if query.limit_val is not None:
                result = result.limit(query.limit_val)
            if query.offset_val is not None and query.offset_val != 0:
                result = result.offset(query.offset_val)
            if query.order_field is not None:
                result = result.order_by(query.order_field, desc=query.order_desc)
        return cast("Stream[R]", result)

    @overload
    def append(
        self,
        payload: T,
        *,
        ts: float | None = ...,
        pose: Any | None = ...,
        tags: dict[str, Any] | None = ...,
        embedding: None = None,
    ) -> Observation[T]: ...
    @overload
    def append(
        self,
        payload: T,
        *,
        ts: float | None = ...,
        pose: Any | None = ...,
        tags: dict[str, Any] | None = ...,
        embedding: Embedding,
    ) -> EmbeddedObservation[T]: ...
    def append(
        self,
        payload: T,
        *,
        ts: float | None = None,
        pose: Any | None = None,
        tags: dict[str, Any] | None = None,
        embedding: Embedding | None = None,
    ) -> Observation[T]:
        """Append to the backing store. Only works if source is a Backend.

        Returns :class:`EmbeddedObservation` when *embedding* is provided,
        else a plain :class:`Observation`.
        """
        if isinstance(self._source, Stream) or self._source is None:
            raise TypeError(
                "Cannot append to a transform/unbound stream. Append to the source stream."
            )
        _ts = ts if ts is not None else time.time()
        _tags = tags or {}
        if embedding is not None:
            obs: Observation[T] = EmbeddedObservation(
                id=-1,
                ts=_ts,
                pose=pose,
                tags=_tags,
                _data=payload,
                embedding=embedding,
            )
        else:
            obs = Observation(id=-1, ts=_ts, pose=pose, tags=_tags, _data=payload)
        return self._source.append(obs)
