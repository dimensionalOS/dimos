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

"""Stream registry: persists fully-resolved backend config per stream."""

from __future__ import annotations

import importlib
import json
import sqlite3
from typing import Any

from pydantic import Field

from dimos.memory.errors import InvalidDatasetError
from dimos.memory.utils.sqlite import conn_lock
from dimos.protocol.service.spec import BaseConfig, Configurable


def qual(cls: type) -> str:
    """Fully qualified class name, e.g. 'dimos.memory.blobstore.sqlite.SqliteBlobStore'."""
    return f"{cls.__module__}.{cls.__qualname__}"


def deserialize_component(data: dict[str, Any]) -> Any:
    """Instantiate a component from its ``{"class": ..., "config": ...}`` dict."""
    module_path, _, cls_name = data["class"].rpartition(".")
    mod = importlib.import_module(module_path)
    cls = getattr(mod, cls_name)
    return cls(**data["config"])


class RegistryStoreConfig(BaseConfig):
    conn: sqlite3.Connection = Field(exclude=True)


class InvalidRecordingError(InvalidDatasetError, sqlite3.DatabaseError):
    """The database has no DimOS stream registry."""


class RegistryStore(Configurable):
    """SQLite persistence for stream name -> config JSON."""

    config: RegistryStoreConfig

    def __init__(self, *, read_only_path: str | None = None, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._conn: sqlite3.Connection = self.config.conn
        self._lock = conn_lock(self._conn)
        with self._lock:
            if read_only_path is not None:
                if not self._conn.execute(
                    "SELECT 1 FROM sqlite_master WHERE type = 'table' AND name = '_streams'"
                ).fetchone():
                    raise InvalidRecordingError(
                        f"{read_only_path} is not a DimOS recording (missing _streams table)"
                    )
                return
            self._conn.execute(
                "CREATE TABLE IF NOT EXISTS _streams ("
                "    name   TEXT PRIMARY KEY,"
                "    config TEXT NOT NULL"
                ")"
            )
            self._conn.commit()

    def get(self, name: str) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute(
                "SELECT config FROM _streams WHERE name = ?", (name,)
            ).fetchone()
        if row is None:
            return None
        # Recordings written before the memory2 -> memory rename persist the old
        # module paths. The classes are otherwise unchanged, so remap on read —
        # callers compare these strings against qual() as well as import them.
        return json.loads(row[0].replace("dimos.memory2.", "dimos.memory."))  # type: ignore[no-any-return]

    def put(self, name: str, config: dict[str, Any]) -> None:
        with self._lock:
            self._conn.execute(
                "INSERT OR REPLACE INTO _streams (name, config) VALUES (?, ?)",
                (name, json.dumps(config)),
            )
            self._conn.commit()

    def delete(self, name: str) -> None:
        with self._lock:
            self._conn.execute("DELETE FROM _streams WHERE name = ?", (name,))
            self._conn.commit()

    def list_streams(self) -> list[str]:
        with self._lock:
            rows = self._conn.execute("SELECT name FROM _streams").fetchall()
        return [r[0] for r in rows]
