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

import os
from pathlib import Path
import sqlite3
import stat
import threading

from reactivex.disposable import Disposable

from dimos.utils.data import is_packaged_data

# ``sqlite3.Connection`` does not allow arbitrary attribute assignment nor
# weak references, so we keep the per-connection locks in a side-table keyed
# by the connection object's identity. Entries are removed on close via
# :func:`close_sqlite_connection` / the disposable from
# :func:`open_disposable_sqlite_connection`.
_locks: dict[int, threading.RLock] = {}
_locks_guard = threading.Lock()


def conn_lock(conn: sqlite3.Connection) -> threading.RLock:
    """Return the per-connection RLock for ``conn``, creating one on first call.

    Every sqlite-backed store that borrows a connection must serialize its
    conn/cursor accesses through this lock — sqlite3 connections opened with
    ``check_same_thread=False`` (as memory2 does, since backend components are
    constructed on one thread but read from many) are not safe for concurrent
    use otherwise. The same RLock is shared across all components that borrow
    the same connection, so cross-store conn access is serialized too.
    """
    key = id(conn)
    lock = _locks.get(key)
    if lock is not None:
        return lock
    with _locks_guard:
        lock = _locks.get(key)
        if lock is None:
            lock = threading.RLock()
            _locks[key] = lock
    return lock


def close_sqlite_connection(conn: sqlite3.Connection) -> None:
    """Close ``conn`` and drop its lock entry from the registry."""
    conn.close()
    with _locks_guard:
        _locks.pop(id(conn), None)


class RecordingRegistryError(ValueError):
    """The input database does not provide a readable dimOS stream registry."""


def _has_hot_journal(journal: Path) -> bool:
    try:
        with journal.open("rb") as handle:
            return handle.read(1) not in (b"", b"\x00")
    except FileNotFoundError:
        return False
    except OSError as exc:
        raise sqlite3.OperationalError(f"Cannot inspect rollback journal {journal}: {exc}") from exc


def read_only_sqlite_uri(path: str | Path) -> str:
    resolved = Path(path).resolve()
    uri = f"{resolved.as_uri()}?mode=ro"
    if str(path) != ":memory:" and is_packaged_data(path):
        # Even mode=ro can create -shm and -wal files. An immutable snapshot
        # needs no sidecars, but SQLite ignores outstanding WAL and rollback journals.
        for wal in {Path(f"{resolved}-wal"), Path(f"{Path(path)}-wal")}:
            if wal.exists() and wal.stat().st_size:
                raise sqlite3.OperationalError(
                    f"Checkpoint {path} before packaging it in DIMOS_DATA_DIR"
                )
        for journal in {Path(f"{resolved}-journal"), Path(f"{Path(path)}-journal")}:
            if _has_hot_journal(journal):
                raise sqlite3.OperationalError(
                    f"Recover rollback journal for {path} before packaging it in DIMOS_DATA_DIR"
                )
        return f"{uri}&immutable=1"
    try:
        file_mode = resolved.stat().st_mode
    except FileNotFoundError:
        return uri
    if not stat.S_ISDIR(file_mode):
        # A directory writable by another user can still acquire a live WAL.
        # Only bypass SQLite's locking on read-only media or explicitly sealed archives.
        sealed = (file_mode | resolved.parent.stat().st_mode) & 0o222 == 0
        if not sealed and hasattr(os, "statvfs") and not os.access(resolved.parent, os.W_OK):
            sealed = bool(os.statvfs(resolved.parent).f_flag & os.ST_RDONLY)
        if sealed and not any(
            Path(f"{resolved}{suffix}").exists() for suffix in ("-wal", "-journal")
        ):
            uri += "&immutable=1"
    return uri


def _existing_sqlite_uri(path: str | Path, *, read_only: bool) -> str:
    resolved = Path(path).resolve()
    try:
        resolved.stat()
    except FileNotFoundError as exc:
        raise FileNotFoundError(f"SQLite database not found: {resolved}") from exc
    if read_only or (str(path) != ":memory:" and is_packaged_data(path)):
        return read_only_sqlite_uri(path)
    return f"{resolved.as_uri()}?mode=rw"


def connect_existing_sqlite(
    path: str | Path, *, read_only: bool, timeout: float = 5.0
) -> sqlite3.Connection:
    """Open an existing SQLite file without creating it or changing its journal mode."""
    uri = _existing_sqlite_uri(path, read_only=read_only)
    return sqlite3.connect(uri, uri=True, timeout=timeout, check_same_thread=False)


def connect_to_recording(path: str | Path, *, read_only: bool) -> sqlite3.Connection:
    """Open an existing recording without creating a file or initializing an unrelated DB."""
    uri = _existing_sqlite_uri(path, read_only=read_only)
    try:
        conn = sqlite3.connect(uri, uri=True, check_same_thread=False)
        try:
            # Validate on the same handle before WAL mode or registry setup can change the file.
            conn.execute("SELECT name, config FROM _streams LIMIT 0")
        except sqlite3.Error:
            conn.close()
            raise
    except sqlite3.Error as exc:
        raise RecordingRegistryError(
            f"Cannot read SQLite recording registry in {path}: {exc}"
        ) from exc
    return conn


def open_sqlite_connection(
    path: str | Path, *, existing_recording: bool = False, read_only: bool = False
) -> sqlite3.Connection:
    """Open a SQLite connection with sqlite-vec loaded, enabling WAL for writers."""
    import sqlite_vec

    effective_read_only = read_only or (str(path) != ":memory:" and is_packaged_data(path))
    if existing_recording:
        conn = connect_to_recording(path, read_only=effective_read_only)
    elif effective_read_only:
        conn = connect_existing_sqlite(path, read_only=True)
    else:
        conn = sqlite3.connect(path, check_same_thread=False)
    try:
        # WAL has one writer; concurrent writer threads outlast the 5s default
        conn.execute("PRAGMA busy_timeout=30000")
        if not effective_read_only:
            conn.execute("PRAGMA journal_mode=WAL")
            conn.execute("PRAGMA synchronous=NORMAL")
        elif not existing_recording:
            conn.execute("SELECT 1 FROM sqlite_master LIMIT 0")
        conn.enable_load_extension(True)
        sqlite_vec.load(conn)
        conn.enable_load_extension(False)
    except BaseException:
        conn.close()
        raise
    return conn


def open_disposable_sqlite_connection(
    path: str | Path, *, existing_recording: bool = False, read_only: bool = False
) -> tuple[Disposable, sqlite3.Connection]:
    """Open a SQLite connection and return (disposable, connection).

    The disposable closes the connection and releases its lock when disposed.
    """
    conn = open_sqlite_connection(path, existing_recording=existing_recording, read_only=read_only)
    return Disposable(lambda: close_sqlite_connection(conn)), conn
