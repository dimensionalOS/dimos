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

from collections.abc import Iterator
from contextlib import contextmanager
import os
from pathlib import Path
import sqlite3
import tempfile
from typing import Annotated, Any

from pydantic import BeforeValidator

from dimos.memory.backend import Backend
from dimos.memory.blobstore.base import BlobStore
from dimos.memory.blobstore.file import FileBlobStore, blob_files
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.codecs.base import codec_id
from dimos.memory.observationstore.sqlite import SqliteObservationStore
from dimos.memory.registry import RegistryStore, deserialize_component, qual
from dimos.memory.store.base import Store, StoreConfig
from dimos.memory.utils.sqlite import (
    close_sqlite_connection,
    conn_lock,
    open_disposable_sqlite_connection,
)
from dimos.memory.utils.validation import validate_identifier
from dimos.memory.vectorstore.base import VectorStore
from dimos.memory.vectorstore.sqlite import SqliteVectorStore
from dimos.utils.data import is_packaged_data, writable_data_path

SQLITE_SIDECARS = ("-wal", "-shm", "-journal")


@contextmanager
def stage_sqlite_output(path: str | Path) -> Iterator[SqliteStore]:
    """Write a new SQLite recording in a sibling temp dir and publish it on clean exit."""
    dest = writable_data_path(path)
    anchor = next(p for p in dest.resolve().parents if p.exists())
    with tempfile.TemporaryDirectory(dir=anchor, prefix=f".{dest.name}.") as tmp:
        staged = Path(tmp) / dest.name
        with SqliteStore(path=staged) as store:
            yield store
        dest.parent.mkdir(parents=True, exist_ok=True)
        try:
            os.link(staged, dest)
        except FileExistsError:
            raise
        except OSError:
            if dest.exists() or dest.is_symlink():
                raise FileExistsError(f"Output already exists: {dest}") from None
            staged.replace(dest)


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
        if not (self.config.must_exist or self.config.read_only):
            parent = os.path.dirname(self.config.path)
            if parent:
                os.makedirs(parent, exist_ok=True)
        self._registry_conn = self._open_connection()
        self._registry_lock = conn_lock(self._registry_conn)
        self._registry = RegistryStore(conn=self._registry_conn)
        self._stopped = False

    def _open_connection(self, path: str | None = None) -> sqlite3.Connection:
        target = self.config.path if path is None else path
        disposable, connection = open_disposable_sqlite_connection(
            target,
            existing_recording=path is None
            and target != ":memory:"
            and (self.config.must_exist or self.config.read_only),
            read_only=self.config.read_only,
        )
        self.register_disposable(disposable)
        return connection

    def _restore_component(
        self,
        stored: dict[str, Any] | None,
        default: type[SqliteBlobStore] | type[SqliteVectorStore],
        conn: sqlite3.Connection,
    ) -> Any:
        if stored is None:
            return default(conn=conn)
        if stored["class"] == qual(default):
            path = stored.get("config", {}).get("path")
            if path is None:
                return default(conn=conn)
            if self.config.read_only:
                return default(conn=self._open_connection(path))
        return deserialize_component(stored)

    def _assemble_backend(self, name: str, stored: dict[str, Any]) -> Backend[Any]:
        """Reconstruct a Backend from a stored config dict."""
        from dimos.memory.codecs.base import codec_from_id, resolve_payload_type

        payload_module = stored["payload_module"]
        codec = codec_from_id(stored["codec_id"], payload_module)
        data_type = resolve_payload_type(payload_module)
        eager_blobs = stored.get("eager_blobs", False)
        page_size = stored.get("page_size", self.config.page_size)

        backend_conn = self._open_connection()

        bs = self._restore_component(stored.get("blob_store"), SqliteBlobStore, backend_conn)
        vs = self._restore_component(stored.get("vector_store"), SqliteVectorStore, backend_conn)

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
            if payload_type is not None:
                actual_module = f"{payload_type.__module__}.{payload_type.__qualname__}"
                if actual_module != stored["payload_module"]:
                    raise ValueError(
                        f"Stream {name!r} was created with type {stored['payload_module']}, "
                        f"but opened with {actual_module}"
                    )
            return self._assemble_backend(name, stored)

        if self.config.read_only:
            raise sqlite3.OperationalError(
                f"No stream {name!r} in a readonly recording. Available: {self.list_streams()}"
            )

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

    def backing_files(self, *, include_blob_files: bool = True) -> Iterator[Path]:
        """Local storage used by this recording, without opening any external component."""
        databases = {Path(self.config.path)}
        blob_streams: list[tuple[Path, str]] = []
        for name in self._registry.list_streams():
            stored = self._registry.get(name)
            if stored is None:
                continue
            for key in ("blob_store", "vector_store"):
                component = stored.get(key)
                if not component:
                    continue
                config = component["config"]
                if component["class"] in (qual(SqliteBlobStore), qual(SqliteVectorStore)):
                    if path := config.get("path"):
                        databases.add(Path(path))
                elif include_blob_files and component["class"] == qual(FileBlobStore):
                    blob_streams.append((Path(config["root"]), name))

        for db in databases:
            yield db
            resolved = db.resolve()
            for suffix in SQLITE_SIDECARS:
                yield Path(f"{resolved}{suffix}")
        for directory, name in blob_streams:
            yield from blob_files(directory, name)

    def list_streams(self) -> list[str]:
        db_names = set(self._registry.list_streams())
        return sorted(db_names | set(self._streams.keys()))

    def pose_counts(self) -> dict[str, int]:
        """Observations with an attached pose, per stream."""
        with self._registry_lock:
            return {
                name: self._registry_conn.execute(
                    f'SELECT COUNT(*) FROM "{name}_rtree"'
                ).fetchone()[0]
                for name in self._registry.list_streams()
            }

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
