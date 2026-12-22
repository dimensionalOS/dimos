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

from contextlib import closing
from functools import partial
from itertools import chain
import json
from math import isnan, nan
import re
import sqlite3
import threading
from typing import TYPE_CHECKING, Any, TypeVar
import warnings

from pydantic import Field, model_validator

from dimos.memory.codecs.base import Codec
from dimos.memory.observationstore.base import ObservationStore, ObservationStoreConfig
from dimos.memory.type.filter import (
    AfterFilter,
    AtFilter,
    BeforeFilter,
    NearFilter,
    StreamQuery,
    TagsFilter,
    TimeRangeFilter,
)
from dimos.memory.type.observation import _UNLOADED, Observation, PoseTuple
from dimos.memory.utils.sqlite import conn_lock, open_disposable_sqlite_connection

if TYPE_CHECKING:
    from collections.abc import Generator, Iterator

    from dimos.memory.type.filter import Filter

T = TypeVar("T")

_IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def _reconstruct_pose(
    x: float | None,
    y: float | None,
    z: float | None,
    qx: float | None,
    qy: float | None,
    qz: float | None,
    qw: float | None,
) -> PoseTuple | None:
    if x is None:
        return None
    assert y is not None and z is not None
    assert qx is not None and qy is not None and qz is not None and qw is not None
    return (x, y, z, qx, qy, qz, qw)


def _compile_filter(f: Filter, stream: str, prefix: str = "") -> tuple[str, list[Any]] | None:
    """Compile a filter to SQL WHERE clause. Returns None for non-pushable filters.

    ``stream`` is the raw stream name (for R*Tree table references).
    ``prefix`` is a column qualifier (e.g. ``"meta."`` for JOIN queries).
    """
    if isinstance(f, AfterFilter):
        return (f"{prefix}ts > ?", [f.t])
    if isinstance(f, BeforeFilter):
        return (f"{prefix}ts < ?", [f.t])
    if isinstance(f, TimeRangeFilter):
        return (f"{prefix}ts >= ? AND {prefix}ts <= ?", [f.t1, f.t2])
    if isinstance(f, AtFilter):
        return (f"ABS({prefix}ts - ?) <= ?", [f.t, f.tolerance])
    if isinstance(f, TagsFilter):
        clauses = []
        params: list[Any] = []
        for k, v in f.tags.items():
            if not _IDENT_RE.match(k):
                raise ValueError(f"Invalid tag key: {k!r}")
            clauses.append(f"json_extract({prefix}tags, '$.{k}') = ?")
            params.append(v)
        return (" AND ".join(clauses), params)
    if isinstance(f, NearFilter):
        cx, cy, cz = f.position.x, f.position.y, f.position.z
        r = f.radius
        # R*Tree bounding-box pre-filter + exact squared-distance check
        rtree_sql = (
            f'{prefix}id IN (SELECT id FROM "{stream}_rtree" '
            f"WHERE x_min >= ? AND x_max <= ? "
            f"AND y_min >= ? AND y_max <= ? "
            f"AND z_min >= ? AND z_max <= ?)"
        )
        dist_sql = (
            f"(({prefix}pose_x - ?) * ({prefix}pose_x - ?) + "
            f"({prefix}pose_y - ?) * ({prefix}pose_y - ?) + "
            f"({prefix}pose_z - ?) * ({prefix}pose_z - ?) <= ?)"
        )
        return (
            f"{rtree_sql} AND {dist_sql}",
            [
                cx - r,
                cx + r,
                cy - r,
                cy + r,
                cz - r,
                cz + r,  # R*Tree bbox
                cx,
                cx,
                cy,
                cy,
                cz,
                cz,
                r * r,  # squared distance
            ],
        )
    # PredicateFilter — not pushable
    return None


def _compile_from(
    query: StreamQuery, table: str, *, join_blob: bool
) -> tuple[str, list[Any], list[Filter]]:
    """Use the same rows for iteration, timestamp bounds and counts."""
    if query.search_text is not None:
        raise NotImplementedError("search_text is not supported by SqliteObservationStore")

    source = f'FROM "{table}"'
    where_parts: list[str] = []
    if join_blob:
        # A stream can contain both inline numbers and blob-backed payloads.
        source += f' AS meta LEFT JOIN "{table}_blob" AS blob ON blob.id = meta.id'
        where_parts.append("(meta.value IS NOT NULL OR blob.id IS NOT NULL)")

    params: list[Any] = []
    python_filters: list[Filter] = []

    for query_filter in query.filters:
        compiled = _compile_filter(query_filter, table, "meta." if join_blob else "")
        if compiled is not None:
            sql_part, sql_params = compiled
            where_parts.append(sql_part)
            params.extend(sql_params)
        else:
            python_filters.append(query_filter)

    where = " WHERE " + " AND ".join(where_parts) if where_parts else ""
    return source + where, params, python_filters


def _compile_query(
    query: StreamQuery,
    table: str,
    *,
    join_blob: bool = False,
    timestamps_only: bool = False,
) -> tuple[str, list[Any], list[Filter]]:
    """Compile a StreamQuery to SQL.

    Returns (sql, params, python_filters) where python_filters must be
    applied as post-filters in Python.
    """
    source, params, python_filters = _compile_from(query, table, join_blob=join_blob)
    prefix = "meta." if join_blob else ""
    if join_blob:
        columns = (
            "meta.id, meta.ts, meta.value, meta.pose_x, meta.pose_y, meta.pose_z, "
            "meta.pose_qx, meta.pose_qy, meta.pose_qz, meta.pose_qw, json(meta.tags), blob.data"
        )
    else:
        columns = (
            "id, ts, value, pose_x, pose_y, pose_z, pose_qx, pose_qy, pose_qz, pose_qw, json(tags)"
        )

    if query.order_field and not _IDENT_RE.match(query.order_field):
        raise ValueError(f"Invalid order_field: {query.order_field!r}")
    if timestamps_only:
        columns = f"{prefix}ts"
        if query.limit_val is None and not query.offset_val:
            # Validate other order columns, but do not sort an unpaged selection.
            if query.order_field and query.order_field not in ("id", "ts"):
                columns += f", {prefix}{query.order_field}"
            return f"SELECT {columns} {source}", params, python_filters
    sql = f"SELECT {columns} {source}"

    # ORDER BY
    if query.order_field:
        direction = "DESC" if query.order_desc else "ASC"
        sql += f" ORDER BY {prefix}{query.order_field} {direction}"
    else:
        sql += f" ORDER BY {prefix}id ASC"

    # Only push LIMIT/OFFSET to SQL when there are no Python post-filters
    if not python_filters:
        if query.limit_val is not None:
            if query.offset_val:
                sql += f" LIMIT {query.limit_val} OFFSET {query.offset_val}"
            else:
                sql += f" LIMIT {query.limit_val}"
        elif query.offset_val:
            sql += f" LIMIT -1 OFFSET {query.offset_val}"

    return (sql, params, python_filters)


def _locked_rows(
    lock: threading.RLock, cur: sqlite3.Cursor
) -> Generator[tuple[Any, ...], None, None]:
    """Yield rows lazily, holding ``lock`` only while fetching ``cur.arraysize`` rows."""

    def fetch_page() -> list[tuple[Any, ...]]:
        with lock:
            return cur.fetchmany()

    try:
        yield from chain.from_iterable(iter(fetch_page, []))
    finally:
        with lock:
            cur.close()


class SqliteObservationStoreConfig(ObservationStoreConfig):
    conn: sqlite3.Connection | None = Field(default=None, exclude=True)
    name: str = ""
    codec: Codec[Any] | None = Field(default=None, exclude=True)
    blob_store_conn_match: bool = Field(default=False, exclude=True)
    page_size: int = 256
    path: str | None = None

    @model_validator(mode="after")
    def _conn_xor_path(self) -> SqliteObservationStoreConfig:
        if self.conn is not None and self.path is not None:
            raise ValueError("Specify either conn or path, not both")
        if self.conn is None and self.path is None:
            raise ValueError("Specify either conn or path")
        return self


class SqliteObservationStore(ObservationStore[T]):
    """SQLite-backed metadata store for a single stream (table).

    Handles only metadata storage and query pushdown.
    Blob/vector/live orchestration is handled by Backend.

    Supports two construction modes:

    - ``SqliteObservationStore(conn=conn, name="x", codec=...)`` — borrows an externally-managed connection.
    - ``SqliteObservationStore(path="file.db", name="x", codec=...)`` — opens and owns its own connection.
    """

    config: SqliteObservationStoreConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._conn: sqlite3.Connection = self.config.conn  # type: ignore[assignment]  # set in start() if None
        self._path = self.config.path
        self._name = self.config.name
        self._codec = self.config.codec
        self._blob_store_conn_match = self.config.blob_store_conn_match
        self._page_size = self.config.page_size
        # Reentrant per-connection lock. Same RLock is shared with the
        # SqliteBlobStore / SqliteVectorStore / RegistryStore that borrow
        # the same connection, so cross-store conn access is also serialized.
        self._lock = conn_lock(self._conn) if self._conn is not None else threading.RLock()
        self._tag_indexes: set[str] = set()
        # Per-thread scratch for python-side post-filter handoff to Backend.
        self._tls = threading.local()

    def start(self) -> None:
        if self._conn is None:
            assert self._path is not None
            disposable, self._conn = open_disposable_sqlite_connection(self._path)
            self.register_disposable(disposable)
            self._lock = conn_lock(self._conn)
        self._ensure_tables()

    def _ensure_tables(self) -> None:
        """Create the metadata table and R*Tree index if they don't exist."""
        with self._lock:
            self._conn.execute(
                f'CREATE TABLE IF NOT EXISTS "{self._name}" ('
                "    id      INTEGER PRIMARY KEY AUTOINCREMENT,"
                "    ts      REAL    NOT NULL,"
                "    value   NUMERIC,"
                "    pose_x  REAL, pose_y REAL, pose_z REAL,"
                "    pose_qx REAL, pose_qy REAL, pose_qz REAL, pose_qw REAL,"
                "    tags    BLOB    DEFAULT (jsonb('{}'))"
                ")"
            )
            self._conn.execute(
                f'CREATE VIRTUAL TABLE IF NOT EXISTS "{self._name}_rtree" USING rtree('
                "    id,"
                "    x_min, x_max,"
                "    y_min, y_max,"
                "    z_min, z_max"
                ")"
            )
            self._conn.commit()

    @property
    def name(self) -> str:
        return self._name

    @property
    def transaction_lock(self) -> threading.RLock:
        return self._lock

    @property
    def joins_blobs(self) -> bool:
        return self._blob_store_conn_match and self.inline_type is None

    def _needs_blob_join(self, query: StreamQuery | None = None) -> bool:
        if not self.joins_blobs:
            return False
        # The first blob write creates the table. Never cache its
        # absence: a later query on this same stream may need the join.
        with self._lock:
            if self._conn.execute(
                "SELECT 1 FROM sqlite_master WHERE type = 'table' AND name = ?",
                (f"{self._name}_blob",),
            ).fetchone():
                return True

            # Missing storage is still an error for rows that require a blob.
            # Use the original join in that case so SQLite reports the error.
            source = f'FROM "{self._name}"'
            params: list[Any] = []
            if query is not None:
                source, params, _ = _compile_from(query, self._name, join_blob=False)
            sql = f"SELECT 1 FROM (SELECT value {source}) WHERE value IS NULL LIMIT 1"
            return self._conn.execute(sql, params).fetchone() is not None

    def _make_loader(self, row_id: int, blob_store: Any) -> Any:
        name = self._name
        codec = self._codec
        assert codec is not None, "codec is required for data loading"

        def loader() -> Any:
            raw = blob_store.get(name, row_id)
            return codec.decode(raw)

        return loader

    def _row_to_obs(
        self, row: tuple[Any, ...], *, has_blob: bool = False, defer_decode: bool = False
    ) -> Observation[T]:
        if has_blob:
            row_id, ts, value, px, py, pz, qx, qy, qz, qw, tags_json, blob_data = row
        else:
            row_id, ts, value, px, py, pz, qx, qy, qz, qw, tags_json = row
            blob_data = None

        pose = _reconstruct_pose(px, py, pz, qx, qy, qz, qw)
        tags = json.loads(tags_json) if tags_json else {}

        # Scalar data stored inline in value column
        if value is None and self.inline_type is not None and issubclass(self.inline_type, float):
            # SQLite binds NaN as NULL. Only float streams (including subclasses) can
            # restore it unambiguously, since mixed streams use NULL for blobs.
            try:
                value = self.inline_type(nan)
            except TypeError:
                # A subclass may require extra constructor arguments. The inline
                # column holds only the numeric value, so restore that directly.
                value = float.__new__(self.inline_type, nan)
        if value is not None:
            return Observation(id=row_id, ts=ts, pose_tuple=pose, tags=tags, _data=value)

        if has_blob and blob_data is not None:
            assert self._codec is not None, "codec is required for data loading"
            if defer_decode:
                return Observation(
                    id=row_id,
                    ts=ts,
                    pose_tuple=pose,
                    tags=tags,
                    _loader=partial(self._codec.decode, blob_data),
                )
            data = self._codec.decode(blob_data)
            return Observation(id=row_id, ts=ts, pose_tuple=pose, tags=tags, _data=data)

        return Observation(
            id=row_id,
            ts=ts,
            pose_tuple=pose,
            tags=tags,
            _data=_UNLOADED,
        )

    def _ensure_tag_indexes(self, tags: dict[str, Any]) -> None:
        for key in tags:
            if key not in self._tag_indexes and _IDENT_RE.match(key):
                self._conn.execute(
                    f'CREATE INDEX IF NOT EXISTS "{self._name}_tag_{key}" '
                    f"ON \"{self._name}\"(json_extract(tags, '$.{key}'))"
                )
                self._tag_indexes.add(key)

    def inline_value(self, payload: object) -> int | float | None:
        # SQLite binds NaN as NULL. In a mixed stream that also denotes a blob.
        if self.inline_type is None and isinstance(payload, float) and isnan(payload):
            return None
        return super().inline_value(payload)

    def insert(self, obs: Observation[T]) -> int:
        pose = obs.pose_tuple
        tags_json = json.dumps(obs.tags) if obs.tags else "{}"
        value = self.inline_value(obs._data)

        with self._lock:
            if obs.tags:
                self._ensure_tag_indexes(obs.tags)
            if pose:
                px, py, pz, qx, qy, qz, qw = pose
            else:
                px = py = pz = qx = qy = qz = qw = None  # type: ignore[assignment]

            cur = self._conn.execute(
                f'INSERT INTO "{self._name}" (ts, value, pose_x, pose_y, pose_z, pose_qx, pose_qy, pose_qz, pose_qw, tags) '
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, jsonb(?))",
                (obs.ts, value, px, py, pz, qx, qy, qz, qw, tags_json),
            )
            row_id = cur.lastrowid
            assert row_id is not None

            # R*Tree spatial index
            if pose:
                self._conn.execute(
                    f'INSERT INTO "{self._name}_rtree" (id, x_min, x_max, y_min, y_max, z_min, z_max) '
                    "VALUES (?, ?, ?, ?, ?, ?, ?)",
                    (row_id, px, px, py, py, pz, pz),
                )

            # Do NOT commit here — Backend calls commit() after blob/vector writes

        return row_id

    def commit(self) -> None:
        with self._lock:
            self._conn.commit()

    def rollback(self) -> None:
        with self._lock:
            self._conn.rollback()

    def warn_if_unposed(self, q: StreamQuery) -> None:
        if not any(isinstance(f, NearFilter) for f in q.filters):
            return
        with self._lock:
            unposed = self._conn.execute(
                f'SELECT EXISTS(SELECT 1 FROM "{self._name}") '
                f'AND NOT EXISTS(SELECT 1 FROM "{self._name}_rtree")'
            ).fetchone()[0]
        if unposed:
            # No stacklevel reaches the caller: the depth differs per query path.
            warnings.warn(
                f"Stream {self._name!r} has no attached poses, so near() cannot return results. "
                f"Run dimos map pose-fill <recording.db> --target {self._name} "
                "--pose-source <pose stream> to write a posed copy.",
                stacklevel=1,
            )

    @property
    def _pending_python_filters(self) -> list[Any]:
        return getattr(self._tls, "python_filters", [])

    @property
    def _pending_query(self) -> StreamQuery | None:
        return getattr(self._tls, "query", None)

    def query_for_bounds(self, query: StreamQuery) -> Iterator[Observation[T]]:
        return self.query(query, defer_blobs=True)

    def can_seek_time(self, query: StreamQuery) -> bool:
        if not self.joins_blobs:
            return self.inline_type is None
        # Tag and spatial lookups can drive the join in a different order.
        if any(isinstance(item, (TagsFilter, NearFilter)) for item in query.filters):
            return False
        # A full index starting with ts can serve both directions without
        # sorting joined payloads twice. Recheck it in case the schema changed.
        with self._lock:
            index = self._conn.execute(
                "SELECT 1 FROM pragma_index_list(?) AS idx "
                "JOIN pragma_index_xinfo(idx.name) AS col ON col.seqno = 0 "
                "WHERE idx.partial = 0 AND col.name = 'ts' AND col.coll = 'BINARY' LIMIT 1",
                (self._name,),
            ).fetchone()
        return index is not None

    def query(self, q: StreamQuery, *, defer_blobs: bool = False) -> Iterator[Observation[T]]:
        # Defer decoding, but keep the joined bytes so a predicate reading data
        # does not issue a second SELECT for every observation.
        has_blob = self._needs_blob_join(q)
        sql, params, python_filters = _compile_query(q, self._name, join_blob=has_blob)

        def observations() -> Iterator[Observation[T]]:
            # Backend can reject a post-filter slice before requesting any rows.
            # Closing an unstarted generator would never release an eager cursor.
            with self._lock:
                cursor = self._conn.execute(sql, params)
                # Joined rows carry blob bytes, so fetch them one at a time.
                cursor.arraysize = 1 if has_blob else self._page_size

            # Decode failures can retain this frame through their traceback.
            # Close the cursor now, before a replay error handler stops the store.
            with closing(_locked_rows(self._lock, cursor)) as rows:
                for row in rows:
                    yield self._row_to_obs(row, has_blob=has_blob, defer_decode=defer_blobs)

        # Don't apply python post-filters here — Backend._attach_loaders must
        # run first so that obs.data works for PredicateFilter etc.
        # Stored per-thread so concurrent query() calls don't clobber each other.
        self._tls.python_filters = python_filters
        self._tls.query = q

        return observations()

    def native_time_range(self, query: StreamQuery) -> tuple[float, float] | None:
        paged = query.limit_val is not None or bool(query.offset_val)
        if paged and query.order_field not in (None, "id", "ts"):
            return None  # Ties on other keys can select different timestamps.
        sql, params, python_filters = _compile_query(
            query, self._name, join_blob=self._needs_blob_join(query), timestamps_only=True
        )
        if python_filters:
            return None
        self.warn_if_unposed(query)
        if paged:
            sql = f"SELECT MIN(ts), MAX(ts) FROM ({sql})"
        else:
            # SQLite can seek a timestamp index for each extremum separately.
            sql = f"SELECT (SELECT MIN(ts) FROM ({sql})), (SELECT MAX(ts) FROM ({sql}))"
            params *= 2
        with self._lock:
            low, high = self._conn.execute(sql, params).fetchone()
        if low is None:
            raise LookupError("No matching observation")
        return low, high

    def count(self, q: StreamQuery) -> int:
        if q.search_vec:
            # Delegate to Backend for vector-aware counting
            raise NotImplementedError("count with search_vec must go through Backend")

        source, params, python_filters = _compile_from(
            q, self._name, join_blob=self._needs_blob_join(q)
        )
        if python_filters:
            # They may read obs.data, which needs the loaders Backend attaches.
            raise NotImplementedError("count with Python filters must go through Backend")

        with self._lock:
            row = self._conn.execute(f"SELECT COUNT(*) {source}", params).fetchone()
        n = int(row[0]) if row else 0
        # SQLite treats a negative OFFSET as zero and a negative LIMIT as unbounded.
        if q.offset_val is not None and q.offset_val > 0:
            n = max(0, n - q.offset_val)
        if q.limit_val is not None and q.limit_val >= 0:
            n = min(n, q.limit_val)
        return n

    def fetch_by_ids(self, ids: list[int]) -> list[Observation[T]]:
        if not ids:
            return []
        join = self._needs_blob_join()
        placeholders = ",".join("?" * len(ids))
        source, _, _ = _compile_query(StreamQuery(), self._name, join_blob=join)
        sql = f"SELECT * FROM ({source}) WHERE id IN ({placeholders})"

        with self._lock:
            rows = self._conn.execute(sql, ids).fetchall()
        return [self._row_to_obs(r, has_blob=join) for r in rows]

    def stop(self) -> None:
        super().stop()
