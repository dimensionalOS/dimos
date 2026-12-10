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

"""Shared fixtures for memory tests."""

from __future__ import annotations

from contextlib import closing
import sqlite3
import sys
import tempfile
from typing import TYPE_CHECKING, cast

import pytest

from dimos.core import packages
from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from pathlib import Path

    from dimos.memory.blobstore.base import BlobStore
    from dimos.memory.store.base import Store


@pytest.fixture
def uninstall(monkeypatch: pytest.MonkeyPatch) -> Callable[..., None]:
    """Hide a package's distribution metadata, registry file and named modules."""

    def hide(package: str, *modules: str) -> None:
        installed_version = packages.installed_version
        monkeypatch.setattr(
            packages,
            "installed_version",
            lambda name: None if name == package else installed_version(name),
        )
        for name in (f"dimos.registry.{package.removeprefix('dimos-')}", *modules):
            monkeypatch.setitem(sys.modules, name, None)

    return hide


@pytest.fixture
def memory_store() -> Iterator[MemoryStore]:
    with MemoryStore() as store:
        yield store


@pytest.fixture
def memory_session(memory_store: MemoryStore) -> Iterator[MemoryStore]:
    """Alias: in the new architecture, the store IS the session."""
    yield memory_store


@pytest.fixture
def sqlite_store() -> Iterator[SqliteStore]:
    with tempfile.NamedTemporaryFile(suffix=".db") as f:
        store = SqliteStore(path=f.name)
        with store:
            yield store


@pytest.fixture
def sqlite_session(sqlite_store: SqliteStore) -> Iterator[SqliteStore]:
    """Alias: in the new architecture, the store IS the session."""
    yield sqlite_store


@pytest.fixture(params=["memory_store", "sqlite_store"])
def session(request: pytest.FixtureRequest) -> Store:
    """Parametrized fixture that runs tests against both backends.

    Named 'session' to minimize test changes — tests use session.stream() which
    now goes directly to Store.stream().
    """
    return cast("Store", request.getfixturevalue(request.param))


@pytest.fixture
def file_blob_store(tmp_path: Path) -> Iterator[FileBlobStore]:
    with FileBlobStore(root=str(tmp_path / "blobs")) as store:
        yield store


@pytest.fixture
def sqlite_blob_store() -> Iterator[SqliteBlobStore]:
    # The store borrows the connection, so the fixture owns closing it.
    with closing(sqlite3.connect(":memory:")) as conn, SqliteBlobStore(conn=conn) as store:
        yield store


@pytest.fixture
def memory_blob_store() -> Iterator[MemoryBlobStore]:
    with MemoryBlobStore() as store:
        yield store


@pytest.fixture(params=["file_blob_store", "sqlite_blob_store", "memory_blob_store"])
def blob_store(request: pytest.FixtureRequest) -> BlobStore:
    return cast("BlobStore", request.getfixturevalue(request.param))
