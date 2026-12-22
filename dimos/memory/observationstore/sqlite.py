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
    TagsFilter,
    TimeRangeFilter,
)
from dimos.memory.type.observation import _UNLOADED, Observation, PoseTuple
from dimos.memory.utils.sqlite import conn_lock, open_disposable_sqlite_connection

if TYPE_CHECKING:
    from collections.abc import Generator, Iterator

    from dimos.memory.type.filter import Filter, StreamQuery

T = TypeVar("T")

_IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


class _UnreadableRow(Observation[T]):
    """Keep the sort key usable even if replay replaces the blob loader for a loop."""

    def __init__(self, row_id: int, ts: float, pose: PoseTuple | None, error: Exception) -> None:
        super().__init__(id=row_id, ts=ts, pose_tuple=pose)
        self._error = error

    @property
    def data(self) -> T:
        raise self._error

    def load(self) -> T:
        raise self._error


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


def _compile_where(
    query: StreamQuery, table: str, prefix: str = ""
) -> tuple[str, list[Any], list[Filter]]:
    if query.search_text is not None:
        raise NotImplementedError("search_text is not supported by SqliteObservationStore")

    where_parts: list[str] = []
    params: list[Any] = []
    python_filters: list[Filter] = []

    for f in query.filters:
        compiled = _compile_filter(f, table, prefix)
        if compiled is not None:
            sql_part, sql_params = compiled
            where_parts.append(sql_part)
            params.extend(sql_params)
        else:
            python_filters.append(f)

    where = " WHERE " + " AND ".join(where_parts) if where_parts else ""
    return where, params, python_filters


def _compile_query(
    query: StreamQuery,
    table: str,
    *,
    join_blob: bool = False,
    stable: bool = False,
) -> tuple[str, list[Any], list[Filter]]:
    """Compile a StreamQuery to SQL.

    Returns (sql, params, python_filters) where python_filters must be
    applied as post-filters in Python.
    """
    prefix = "meta." if join_blob else ""
    where, params, python_filters = _compile_where(query, table, prefix)
    if join_blob:
        source = f'"{table}" AS meta JOIN "{table}_blob" AS blob ON blob.id = meta.id'
        columns = "meta.id, meta.ts, meta.value, meta.pose_x, meta.pose_y, meta.pose_z, meta.pose_qx, meta.pose_qy, meta.pose_qz, meta.pose_qw, json(meta.tags), blob.data"
    else:
        source = f'"{table}"'
        tags = "json(tags)"
        if stable and not python_filters:
            # Keep malformed JSON and invalid UTF-8 from aborting an entire fetchmany().
            # Accept SQLite's JSON5 text (2) and strictly validated JSONB (8).
            tags = "CASE WHEN json_valid(tags, 10) THEN CAST(json(tags) AS BLOB) END"
        columns = (
            f"id, ts, value, pose_x, pose_y, pose_z, pose_qx, pose_qy, pose_qz, pose_qw, {tags}"
        )
    select = f"SELECT {columns} FROM {source}"

    if query.order_field:
        if not _IDENT_RE.match(query.order_field):
            raise ValueError(f"Invalid order_field: {query.order_field!r}")
        direction = "DESC" if query.order_desc else "ASC"
        order_by = f"{prefix}{query.order_field} {direction}"
        if stable and query.order_field == "ts":
            order_by += f", {prefix}id ASC"
    else:
        order_by = f"{prefix}id ASC"

    # Only push LIMIT/OFFSET to SQL when there are no Python post-filters
    limit_clause = ""
    if not python_filters:
        if query.limit_val is not None:
            limit_clause = (
                f" LIMIT {query.limit_val} OFFSET {query.offset_val}"
                if query.offset_val
                else f" LIMIT {query.limit_val}"
            )
        elif query.offset_val:
            limit_clause = f" LIMIT -1 OFFSET {query.offset_val}"

    if (
        query.nearest is not None
        and not python_filters
        and not limit_clause
        and query.search_vec is None
    ):
        # Seek an exact hit first. Both lookups use the view's join for eligibility,
        # but only the outer SELECT reads the winning payload.
        target_ts, tolerance = query.nearest
        tie_order = order_by if query.order_field in (None, "id") else f"{order_by}, {prefix}id ASC"
        exact_tie = f"{prefix}id ASC" if query.order_field == "ts" else tie_order
        exact_where = f"{where} AND {prefix}ts = ?" if where else f" WHERE {prefix}ts = ?"
        exact = f"SELECT {prefix}id FROM {source}{exact_where} ORDER BY {exact_tie} LIMIT 1"
        if tolerance == 0:
            return f"{select} WHERE {prefix}id = ({exact})", [*params, target_ts], []
        ranked = (
            f"SELECT {prefix}id FROM {source}{where} "
            f"ORDER BY ABS({prefix}ts - ?), {prefix}ts, {tie_order} LIMIT 1"
        )
        return (
            f"{select} WHERE {prefix}id = COALESCE(({exact}), ({ranked}))",
            [*params, target_ts, *params, target_ts],
            [],
        )

    return f"{select}{where} ORDER BY {order_by}{limit_clause}", params, python_filters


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


def _compile_count(
    query: StreamQuery,
    table: str,
) -> tuple[str, list[Any], list[Filter]]:
    """Compile a StreamQuery to a COUNT SQL query."""
    where, params, python_filters = _compile_where(query, table)
    sql = f'SELECT COUNT(*) FROM "{table}"' + where
    return (sql, params, python_filters)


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
    def _join_blobs(self) -> bool:
        return self._blob_store_conn_match

    def _make_loader(self, row_id: int, blob_store: Any) -> Any:
        name = self._name
        codec = self._codec
        assert codec is not None, "codec is required for data loading"

        def loader() -> Any:
            raw = blob_store.get(name, row_id)
            return codec.decode(raw)

        return loader

    def _row_to_obs(
        self,
        row: tuple[Any, ...],
        *,
        has_blob: bool = False,
        defer_decode: bool = False,
        replay: bool = False,
    ) -> Observation[T]:
        if has_blob:
            row_id, ts, value, px, py, pz, qx, qy, qz, qw, tags_json, blob_data = row
        else:
            row_id, ts, value, px, py, pz, qx, qy, qz, qw, tags_json = row
            blob_data = None

        pose = _reconstruct_pose(px, py, pz, qx, qy, qz, qw)
        try:
            if replay:
                try:
                    tags_json = tags_json.decode() if tags_json is not None else None
                except UnicodeDecodeError:
                    tags_json = None
                if tags_json is None:
                    # Only a damaged row needs a separate read for SQLite's original error.
                    with self._lock:
                        tags_json = self._conn.execute(
                            f'SELECT json(tags) FROM "{self._name}" WHERE id = ?', (row_id,)
                        ).fetchone()[0]
            tags = json.loads(tags_json) if tags_json else {}
            if replay and (tags_json is None or not isinstance(tags, dict)):
                raise sqlite3.OperationalError("Expected an object for observation tags")
        except (sqlite3.OperationalError, ValueError, RecursionError) as error:
            if not replay:
                raise
            return _UnreadableRow(row_id, ts, pose, error)

        # Scalar data stored inline in value column
        if value is not None:
            return Observation(id=row_id, ts=ts, pose_tuple=pose, tags=tags, _data=value)

        if has_blob and blob_data is not None:
            codec = self._codec
            assert codec is not None, "codec is required for data loading"
            if defer_decode:
                return Observation(
                    id=row_id,
                    ts=ts,
                    pose_tuple=pose,
                    tags=tags,
                    _data=_UNLOADED,
                    _loader=partial(codec.decode, blob_data),
                )
            data = codec.decode(blob_data)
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

    def insert(self, obs: Observation[T]) -> int:
        pose = obs.pose_tuple
        tags_json = json.dumps(obs.tags) if obs.tags else "{}"
        value = obs._data if isinstance(obs._data, (int, float)) else None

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

    def query(self, q: StreamQuery) -> Iterator[Observation[T]]:
        return self._query(q, metadata_only=False)

    def _query_metadata(self, q: StreamQuery) -> Iterator[Observation[T]]:
        """Keep rows with missing blobs so replay can report them at their timestamps."""
        return self._query(q, metadata_only=True)

    def _query(self, q: StreamQuery, *, metadata_only: bool) -> Iterator[Observation[T]]:
        join = self._join_blobs and not metadata_only
        sql, params, python_filters = _compile_query(
            q, self._name, join_blob=join, stable=metadata_only
        )

        # Every cursor step runs under the connection lock, so rows stream lazily
        # without two threads stepping the shared connection at once.
        with self._lock:
            cur = self._conn.execute(sql, params)
            # Joined rows carry blob bytes, so fetch them one at a time.
            cur.arraysize = 1 if join else self._page_size

        defer = q.nearest is not None

        def observations() -> Iterator[Observation[T]]:
            # Decode failures can retain this frame through their traceback.
            # Close the cursor now, before a replay error handler stops the store.
            with closing(_locked_rows(self._lock, cur)) as rows:
                for row in rows:
                    yield self._row_to_obs(
                        row,
                        has_blob=join,
                        defer_decode=defer,
                        replay=metadata_only and not python_filters,
                    )

        # Don't apply python post-filters here — Backend._attach_loaders must
        # run first so that obs.data works for PredicateFilter etc.
        # Stored per-thread so concurrent query() calls don't clobber each other.
        self._tls.python_filters = python_filters
        self._tls.query = q

        return observations()

    def count(self, q: StreamQuery) -> int:
        if q.search_vec:
            # Delegate to Backend for vector-aware counting
            raise NotImplementedError("count with search_vec must go through Backend")

        sql, params, python_filters = _compile_count(q, self._name)
        if python_filters:
            # They may read obs.data, which needs the loaders Backend attaches.
            raise NotImplementedError("count with Python filters must go through Backend")

        with self._lock:
            row = self._conn.execute(sql, params).fetchone()
        n = int(row[0]) if row else 0
        if q.offset_val:
            n = max(0, n - q.offset_val)
        if q.limit_val is not None:
            n = min(n, q.limit_val)
        return n

    def fetch_by_ids(self, ids: list[int]) -> list[Observation[T]]:
        if not ids:
            return []
        join = self._join_blobs
        placeholders = ",".join("?" * len(ids))
        if join:
            sql = (
                f"SELECT meta.id, meta.ts, meta.value, meta.pose_x, meta.pose_y, meta.pose_z, "
                f"meta.pose_qx, meta.pose_qy, meta.pose_qz, meta.pose_qw, json(meta.tags), blob.data "
                f'FROM "{self._name}" AS meta '
                f'JOIN "{self._name}_blob" AS blob ON blob.id = meta.id '
                f"WHERE meta.id IN ({placeholders})"
            )
        else:
            sql = (
                f"SELECT id, ts, value, pose_x, pose_y, pose_z, "
                f"pose_qx, pose_qy, pose_qz, pose_qw, json(tags) "
                f'FROM "{self._name}" WHERE id IN ({placeholders})'
            )

        with self._lock:
            rows = self._conn.execute(sql, ids).fetchall()
        return [self._row_to_obs(r, has_blob=join) for r in rows]

    def stop(self) -> None:
        super().stop()
