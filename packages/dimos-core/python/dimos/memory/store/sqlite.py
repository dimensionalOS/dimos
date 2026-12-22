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

from math import isfinite
import os
from pathlib import Path
import sqlite3
from typing import Annotated, Any

from pydantic import BeforeValidator

from dimos.memory.backend import Backend
from dimos.memory.blobstore.base import BlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.codecs.base import (
    canonical_payload_module,
    codec_from_id,
    codec_id,
    resolve_payload_type,
)
from dimos.memory.errors import InvalidDatasetError
from dimos.memory.observationstore.sqlite import SqliteObservationStore
from dimos.memory.registry import RegistryStore, deserialize_component, qual
from dimos.memory.store.base import Store, StoreConfig
from dimos.memory.utils.sqlite import (
    close_sqlite_connection,
    conn_lock,
    open_disposable_sqlite_connection,
    read_only_sqlite_uri,
)
from dimos.memory.utils.validation import validate_identifier
from dimos.memory.vectorstore.base import VectorStore
from dimos.memory.vectorstore.sqlite import SqliteVectorStore
from dimos.utils.data import is_packaged_data


class SqliteStoreConfig(StoreConfig):
    """Config for SQLite-backed store."""

    path: Annotated[
        str, BeforeValidator(lambda v: os.fspath(v) if isinstance(v, os.PathLike) else v)
    ] = "memory.db"
    page_size: int = 256
    must_exist: bool = False
    read_only: bool = False


class SqliteStore(Store):
    """Store backed by a SQLite database file."""

    config: SqliteStoreConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        if self.config.path != ":memory:" and is_packaged_data(self.config.path):
            self.config.read_only = True
        if (self.config.must_exist or self.config.read_only) and not os.path.exists(
            self.config.path
        ):
            raise FileNotFoundError(
                f"SQLite database not found: {os.path.abspath(self.config.path)}"
            )
        if not self.config.must_exist and not self.config.read_only:
            parent = os.path.dirname(self.config.path)
            if parent:
                os.makedirs(parent, exist_ok=True)
        self._registry_conn = self._open_connection()
        self._registry_lock = conn_lock(self._registry_conn)
        self._stopped = False
        try:
            self._registry = RegistryStore(
                conn=self._registry_conn,
                read_only_path=self.config.path if self.config.read_only else None,
            )
        except sqlite3.Error:
            self.stop()
            raise

    def _open_connection(self, path: str | None = None) -> sqlite3.Connection:
        """Open a connection respecting the store's access mode."""
        disposable, connection = open_disposable_sqlite_connection(
            self.config.path if path is None else path, read_only=self.config.read_only
        )
        self.register_disposable(disposable)
        return connection

    def _restore_storage(
        self,
        stored: dict[str, Any] | None,
        sqlite_type: type[SqliteBlobStore] | type[SqliteVectorStore],
        conn: sqlite3.Connection,
    ) -> Any:
        if stored is None:
            return sqlite_type(conn=conn)
        if stored["class"] == qual(sqlite_type):
            path = stored.get("config", {}).get("path")
            if path is None:
                return sqlite_type(conn=conn)
            if self.config.read_only:
                return sqlite_type(conn=self._open_connection(path))
        return deserialize_component(stored)

    def _assemble_backend(self, name: str, stored: dict[str, Any]) -> Backend[Any]:
        """Reconstruct a Backend from a stored config dict."""
        payload_module = stored["payload_module"]
        codec = codec_from_id(stored["codec_id"], payload_module)
        data_type = resolve_payload_type(payload_module)
        eager_blobs = stored.get("eager_blobs", False)
        page_size = stored.get("page_size", self.config.page_size)

        backend_conn = self._open_connection()

        bs = self._restore_storage(stored.get("blob_store"), SqliteBlobStore, backend_conn)
        vs = self._restore_storage(stored.get("vector_store"), SqliteVectorStore, backend_conn)

        notifier_data = stored.get("notifier")
        if notifier_data is not None:
            notifier = deserialize_component(notifier_data)
        else:
            from dimos.memory.notifier.subject import SubjectNotifier

            notifier = SubjectNotifier()

        blob_store_conn_match = isinstance(bs, SqliteBlobStore) and bs._conn is backend_conn

        metadata_store: SqliteObservationStore[Any] = SqliteObservationStore(
            conn=backend_conn,
            name=name,
            codec=codec,
            blob_store_conn_match=blob_store_conn_match and eager_blobs,
            page_size=page_size,
        )
        backend: Backend[Any] = Backend(
            metadata_store=metadata_store,
            codec=codec,
            data_type=data_type,
            blob_store=bs,
            vector_store=vs,
            notifier=notifier,
            eager_blobs=eager_blobs,
        )
        return backend

    @staticmethod
    def _serialize_backend(
        backend: Backend[Any], payload_module: str, page_size: int
    ) -> dict[str, Any]:
        """Serialize a backend's config for registry storage."""
        cfg: dict[str, Any] = {
            "payload_module": payload_module,
            "codec_id": codec_id(backend.codec),
            "eager_blobs": backend.eager_blobs,
            "page_size": page_size,
        }
        if backend.blob_store is not None:
            cfg["blob_store"] = backend.blob_store.serialize()
        if backend.vector_store is not None:
            cfg["vector_store"] = backend.vector_store.serialize()
        cfg["notifier"] = backend.notifier.serialize()
        return cfg

    def _create_backend(
        self, name: str, payload_type: type[Any] | None = None, **config: Any
    ) -> Backend[Any]:
        validate_identifier(name)

        stored = self._registry.get(name)

        if stored is not None:
            # Load path: validate type, assemble from stored config
            if payload_type is not None and qual(payload_type) != canonical_payload_module(
                stored["payload_module"]
            ):
                raise ValueError(
                    f"Stream {name!r} was created with type {stored['payload_module']}, "
                    f"but opened with {qual(payload_type)}"
                )
            return self._assemble_backend(name, stored)

        # Create path: inject conn-shared defaults, then delegate to base
        if payload_type is None:
            raise TypeError(f"Stream {name!r} does not exist yet — payload_type is required")

        backend_conn = self._open_connection()

        # Inject conn-shared instances unless user provided overrides
        if not isinstance(config.get("blob_store"), BlobStore):
            config["blob_store"] = SqliteBlobStore(conn=backend_conn)
        if not isinstance(config.get("vector_store"), VectorStore):
            config["vector_store"] = SqliteVectorStore(conn=backend_conn)

        # Resolve codec early — needed for SqliteObservationStore
        codec = self._resolve_codec(payload_type, config.get("codec"))
        config["codec"] = codec

        # Create SqliteObservationStore with conn-sharing
        bs = config["blob_store"]
        blob_conn_match = isinstance(bs, SqliteBlobStore) and bs._conn is backend_conn
        eager_blobs = config.get("eager_blobs", False)
        obs_store: SqliteObservationStore[Any] = SqliteObservationStore(
            conn=backend_conn,
            name=name,
            codec=codec,
            blob_store_conn_match=blob_conn_match and eager_blobs,
            page_size=config.pop("page_size", self.config.page_size),
        )
        config["observation_store"] = obs_store

        backend = super()._create_backend(name, payload_type, **config)

        # Persist to registry
        payload_module = f"{payload_type.__module__}.{payload_type.__qualname__}"
        self._registry.put(
            name,
            self._serialize_backend(
                backend, payload_module, config["observation_store"].config.page_size
            ),
        )

        return backend

    def list_streams(self) -> list[str]:
        db_names = set(self._registry.list_streams())
        return sorted(db_names | set(self._streams.keys()))

    @staticmethod
    def read_observation_times(path: Path) -> dict[str, list[float]]:
        """Sorted seconds from a closed recording, without opening payload backends."""
        try:
            conn = sqlite3.connect(read_only_sqlite_uri(path, immutable=True), uri=True)
            try:
                registry = RegistryStore(conn=conn, read_only_path=str(path))
                names = registry.list_streams()
                if not all(isinstance(name, str) for name in names):
                    raise InvalidDatasetError(f"Invalid stream name in {path}: expected text")
                names.sort()
                times: dict[str, list[float]] = {}
                for name in names:
                    validate_identifier(name)
                    times[name] = []
                    for (ts,) in conn.execute(f'SELECT ts FROM "{name}" ORDER BY ts'):
                        if not isinstance(ts, (int, float)) or not isfinite(ts):
                            raise InvalidDatasetError(f"Invalid timestamp in stream {name!r}")
                        times[name].append(ts)
                return times
            finally:
                close_sqlite_connection(conn)
        except (sqlite3.Error, ValueError) as exc:
            raise InvalidDatasetError(str(exc)) from exc

    def pose_counts(self) -> dict[str, int]:
        """Observations with an attached pose, per stream."""
        with self._registry_lock:
            return {
                name: self._registry_conn.execute(
                    f'SELECT COUNT(*) FROM "{name}_rtree"'
                ).fetchone()[0]
                for name in self._registry.list_streams()
            }

    def raw_schemas(self) -> dict[str, str | None]:
        return {}

    def delete_stream(self, name: str) -> None:
        super().delete_stream(name)
        with self._registry_lock:
            if self._stopped:
                return
            self._registry_conn.execute(f'DROP TABLE IF EXISTS "{name}"')
            self._registry_conn.execute(f'DROP TABLE IF EXISTS "{name}_blob"')
            self._registry_conn.execute(f'DROP TABLE IF EXISTS "{name}_vec"')
            self._registry_conn.execute(f'DROP TABLE IF EXISTS "{name}_rtree"')
        self._registry.delete(name)

    def stop(self) -> None:
        super().stop()
        with self._registry_lock:
            if self._stopped:
                return
            self._stopped = True
            close_sqlite_connection(self._registry_conn)
