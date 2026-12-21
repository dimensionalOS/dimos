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

"""Render any memory store into rerun.

Generic: walks the store's streams and logs every observation whose payload
implements ``to_rerun()`` (the :class:`RerunConvertible` convention). Streams
whose payload has no ``to_rerun`` are skipped. Each stream becomes an entity
path; observations share one ``time`` timeline relative to the requested start
or the first renderable arrivals. CameraInfo streams are the exception:
logged once as a Pinhole on their matching image entity (see
:func:`_pair_camera_infos`). Writes a ``.rrd`` and opens the viewer.
"""

from __future__ import annotations

from collections import deque
from contextlib import closing, contextmanager
from copy import copy
from decimal import Decimal
import errno
from functools import cache, partial
from math import inf, isfinite, ulp
import os
from pathlib import Path
import sqlite3
import stat
import struct
import tempfile
from typing import TYPE_CHECKING, Any, TypeVar
from unicodedata import normalize
import warnings

from dimos.core.packages import missing_package
from dimos.memory.backend import Backend
from dimos.memory.blobstore.base import BlobStore
from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.observationstore.sqlite import SqliteObservationStore
from dimos.memory.store import mcap
from dimos.memory.stream import Stream
from dimos.memory.utils.sqlite import conn_lock
from dimos.memory.utils.time_window import RecordingWindow, recording_start
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.helpers import needs_rerun
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.data import generated_sibling, writable_data_path
from dimos.utils.executable import find_executable, spawn_detached
from dimos.visualization.rerun.constants import mesh_chunk_path

if TYPE_CHECKING:
    from collections.abc import Generator, Iterable, Iterator

    from dimos.memory.store.base import Store
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
    from dimos.msgs.tf2_msgs.TFMessage import TFMessage


class RenderError(ValueError):
    """A requested export cannot be completed."""


class _MissingBlobError(KeyError):
    """A stored blob entry is absent, distinct from SQL or decode errors."""


class _RenderBlobStore(BlobStore):
    """Read unmodified built-in blob stores without masking SQL or decode errors."""

    def __init__(self, inner: BlobStore) -> None:
        super().__init__()
        self._inner = inner

    def put(self, stream_name: str, key: int, data: bytes) -> None:
        raise NotImplementedError

    def delete(self, stream_name: str, key: int) -> None:
        raise NotImplementedError

    def get(self, stream_name: str, key: int) -> bytes:
        inner = self._inner
        if (
            isinstance(inner, SqliteBlobStore)
            and type(inner) is SqliteBlobStore
            and inner._conn is not None
        ):
            with inner._lock:
                row = inner._conn.execute(
                    f'SELECT data FROM "{stream_name}_blob" WHERE id = ?', (key,)
                ).fetchone()
            if row is None:
                raise _MissingBlobError(f"No blob for stream={stream_name!r}, key={key}")
            result: bytes = row[0]
            return result
        try:
            return inner.get(stream_name, key)
        except KeyError as exc:
            raise _MissingBlobError(*exc.args) from None


_Item = TypeVar("_Item")


@contextmanager
def _closing_iter(stream: Iterable[_Item]) -> Iterator[Iterator[_Item]]:
    """Close a stream iterator on exit so decode tracebacks release SQLite cursors."""
    rows = iter(stream)
    try:
        yield rows
    finally:
        close = getattr(rows, "close", None)
        if close is not None:
            close()


def validate_render_times(seek: float | None, seconds: float | None) -> None:
    """Reject malformed offsets before the CLI resolves or opens a dataset."""
    if seconds is not None and (not isfinite(seconds) or seconds < 0):
        raise RenderError("--seconds must be finite and non-negative")
    if seek is None:
        return
    if seconds == 0:
        raise RenderError("--seconds must be positive with --seek")
    if not isfinite(seek) or seek < 0:
        raise RenderError("--seek must be finite and non-negative")


def _mcap_start_ns(store: mcap.McapStore) -> int | None:
    """Keep the original stamp. Distinct MCAP origins can round to the same float."""
    from mcap.stream_reader import CRCValidationError

    use_publish_time = {
        channel: store._observation_uses_publish_time[name]
        for name in store.list_streams()
        for channel in store._channel_ids[name]
    }
    log_channels = {channel for channel, publish in use_publish_time.items() if not publish}
    first: int | None = None
    with open(store._path, "rb") as source:
        mcap._check_recording(source, store._identity)
        # A chunk's lower bound is exact only if every channel in it uses log
        # time and is visible. Publish times can arrive arbitrarily late.
        chunks = None
        if store._chunks is not None:
            chunks = []
            for chunk in store._chunks:
                if log_channels.issuperset(chunk.message_index_offsets):
                    if first is None or chunk.message_start_time < first:
                        first = chunk.message_start_time
                else:
                    chunks.append(chunk)
        try:
            for _, record in mcap._data_records(source, chunks):
                for message in mcap._messages(record):
                    publish = use_publish_time.get(message.channel_id)
                    if publish is None:
                        continue
                    stamp = message.publish_time if publish else message.log_time
                    if first is None or stamp < first:
                        first = stamp
        except CRCValidationError as exc:
            raise mcap.InvalidMcapError(f"{store._path}: {exc}") from exc
    return first


def _wrap_blob_store(blobs: BlobStore | None) -> BlobStore | None:
    if blobs is None or "get" in blobs.__dict__:
        return None
    blob_type = type(blobs)
    if blob_type is SqliteBlobStore and isinstance(blobs, SqliteBlobStore):
        return _RenderBlobStore(blobs) if blobs._conn is not None else None
    if blob_type in (FileBlobStore, MemoryBlobStore):
        return _RenderBlobStore(blobs)
    return None


def _rebind_blobs(
    backend: Backend[Any], rows: Iterator[Observation[Any]]
) -> Iterator[Observation[Any]]:
    with _closing_iter(rows) as upstream:
        for obs in upstream:
            yield (
                obs.derive_lazy(_loader=backend._make_loader(obs.id))
                if obs._loader is not None
                else obs
            )


def _lazy_blob_view(store: Store) -> Store:
    """Select rows by metadata and load blobs only on obs.data during this export."""
    if isinstance(store, mcap.McapStore):
        return store
    view = copy(store)
    view._streams = dict(store.streams.items())
    for name, stream in view._streams.items():
        source = stream._source
        if not isinstance(source, Backend):
            continue
        metadata_store = source.metadata_store
        is_joined = (
            isinstance(metadata_store, SqliteObservationStore)
            and metadata_store._blob_store_conn_match
        )
        render_blobs = _wrap_blob_store(source.blob_store)
        if not source.eager_blobs and not is_joined and render_blobs is None:
            continue
        # Both the SQLite inner join and Backend.eager_blobs load payloads while
        # advancing the iterator, which can hide missing rows or shift the clock.
        # Wrapping built-in blob stores keeps SQL errors and decode KeyErrors
        # distinct from absent blobs, even inside an unrelated exception handler.
        backend = copy(source)
        backend.eager_blobs = False
        if render_blobs is not None:
            backend.blob_store = render_blobs
        if is_joined and isinstance(metadata_store, SqliteObservationStore):
            metadata = copy(metadata_store)
            metadata._blob_store_conn_match = False
            backend.metadata_store = metadata
        wrapped: Stream[Any] = Stream(backend)
        if render_blobs is not None and not isinstance(metadata_store, SqliteObservationStore):
            wrapped = wrapped.transform(partial(_rebind_blobs, backend))
        view._streams[name] = wrapped
    return view


def _stream_backend(stream: Stream[Any]) -> Backend[Any] | None:
    source: Any = stream
    while isinstance(source, Stream):
        source = source._source
    return source if isinstance(source, Backend) else None


def _unwrap_blob_store(blobs: BlobStore | None) -> BlobStore | None:
    while isinstance(blobs, _RenderBlobStore):
        blobs = blobs._inner
    return blobs


def _source_identities(store: Store) -> list[os.stat_result]:
    """Live file identities from the store's readers, independent of cwd."""
    if isinstance(store, mcap.McapStore):
        return [store._identity]

    conns: dict[int, sqlite3.Connection] = {}
    owners: list[object] = [store]
    for stream in store._streams.values():
        backend = _stream_backend(stream)
        if backend is not None:
            owners.extend(
                (
                    backend.metadata_store,
                    _unwrap_blob_store(backend.blob_store),
                    backend.vector_store,
                )
            )
    for owner in owners:
        conn = getattr(owner, "_registry_conn", None) or getattr(owner, "_conn", None)
        if isinstance(conn, sqlite3.Connection):
            conns[id(conn)] = conn

    identities: list[os.stat_result] = []
    if conns:
        db_files: set[str] = set()
        for conn in conns.values():
            with conn_lock(conn):
                rows = conn.execute("PRAGMA database_list").fetchall()
            db_files.update(db_file for _, _, db_file in rows if db_file)
        for db_file in db_files:
            for candidate in (db_file, f"{db_file}-wal", f"{db_file}-shm"):
                try:
                    identities.append(os.stat(candidate))
                except FileNotFoundError:
                    continue
        if isinstance(
            getattr(store, "_registry_conn", None) or getattr(store, "_conn", None),
            sqlite3.Connection,
        ):
            return identities

    src = getattr(getattr(store, "config", None), "path", None)
    if not src or src == ":memory:":
        return identities
    try:
        identities.append(os.stat(src))
    except FileNotFoundError:
        pass
    return identities


def _blob_key(name: str) -> int | None:
    stem, dot, suffix = name.rpartition(".")
    if not dot or suffix.lower() != "bin" or not (stem.isascii() and stem.isdigit()):
        return None
    key = int(stem)
    return key if str(key) == stem else None


def _file_blob_stores(store: Store) -> Iterator[tuple[str, FileBlobStore]]:
    for stream in store._streams.values():
        backend = _stream_backend(stream)
        if backend is None:
            continue
        blobs = _unwrap_blob_store(backend.blob_store)
        if isinstance(blobs, FileBlobStore):
            yield backend.name, blobs


def _folded_name(name: str) -> str:
    """Canonical-caseless key matching Unicode canonical equivalence and case folding."""
    return normalize("NFD", normalize("NFD", name).casefold())


def _stat_in_dir(parent: Path, name: str, *, follow_symlinks: bool = True) -> os.stat_result | None:
    stat_fn = os.stat if follow_symlinks else os.lstat
    try:
        return stat_fn(parent / name)
    except FileNotFoundError:
        return None
    except OSError as exc:
        if exc.errno != errno.ENAMETOOLONG:
            raise
        dir_fd = os.open(parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            return stat_fn(name, dir_fd=dir_fd)
        except FileNotFoundError:
            return None
        finally:
            os.close(dir_fd)


def _readlink_in_dir(parent: Path, name: str) -> str:
    try:
        return os.readlink(parent / name)
    except OSError as exc:
        if exc.errno != errno.ENAMETOOLONG:
            raise
        dir_fd = os.open(parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            return os.readlink(name, dir_fd=dir_fd)
        finally:
            os.close(dir_fd)


def _same_dir_entry(
    parent: Path,
    parent_stat: os.stat_result,
    leaf: str,
    dest_parent_stat: os.stat_result,
    dest_leaf: str,
) -> bool:
    if not os.path.samestat(parent_stat, dest_parent_stat):
        return False
    if leaf == dest_leaf:
        return True
    leaf_stat = _stat_in_dir(parent, leaf, follow_symlinks=False)
    dest_stat = _stat_in_dir(parent, dest_leaf, follow_symlinks=False)
    if leaf_stat is not None or dest_stat is not None:
        return (
            leaf_stat is not None
            and dest_stat is not None
            and os.path.samestat(leaf_stat, dest_stat)
        )
    if _folded_name(leaf) != _folded_name(dest_leaf):
        return False
    with tempfile.TemporaryDirectory(dir=parent, prefix=".rerun-probe-") as probe_dir:
        dir_fd = os.open(probe_dir, os.O_RDONLY | os.O_DIRECTORY)
        created = False
        try:
            fd = os.open(dest_leaf, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600, dir_fd=dir_fd)
            created = True
            os.close(fd)
            sample_stat = os.lstat(dest_leaf, dir_fd=dir_fd)
            try:
                other_stat = os.lstat(leaf, dir_fd=dir_fd)
            except FileNotFoundError:
                return False
            return os.path.samestat(sample_stat, other_stat)
        finally:
            if created:
                try:
                    os.unlink(dest_leaf, dir_fd=dir_fd)
                except FileNotFoundError:
                    pass
            os.close(dir_fd)


def _walk_path_uses_entry(
    start_dir: Path,
    start_stat: os.stat_result,
    initial_parts: Iterable[str],
    dest_parent_stat: os.stat_result | None,
    dest_leaf: str,
    target_stat: os.stat_result | None = None,
) -> bool:
    """Trace POSIX path resolution component by component to detect target collisions."""
    current_dir = start_dir
    current_stat = start_stat
    parts = deque(initial_parts)
    hops = 0
    while parts:
        part = parts.popleft()
        if part in ("", "."):
            continue
        if part == "..":
            current_dir = current_dir.parent
            current_stat = current_dir.stat()
            continue
        if dest_parent_stat is not None and _same_dir_entry(
            current_dir, current_stat, part, dest_parent_stat, dest_leaf
        ):
            return True
        entry_stat = _stat_in_dir(current_dir, part, follow_symlinks=False)
        if entry_stat is None:
            return False
        if stat.S_ISLNK(entry_stat.st_mode):
            hops += 1
            if hops > 40:
                return False
            raw_target = _readlink_in_dir(current_dir, part)
            if not raw_target:
                return False
            link_path = Path(raw_target)
            if link_path.is_absolute():
                current_dir = Path(link_path.anchor)
                current_stat = current_dir.stat()
                parts.extendleft(reversed(link_path.parts[1:]))
            else:
                parts.extendleft(reversed(link_path.parts))
            continue
        if stat.S_ISDIR(entry_stat.st_mode):
            current_dir = current_dir / part
            current_stat = entry_stat
            continue
        if not parts and target_stat is not None and stat.S_ISREG(entry_stat.st_mode):
            return os.path.samestat(entry_stat, target_stat)
        return False
    return False


def _path_uses_entry(
    path: Path,
    dest_parent_stat: os.stat_result | None,
    dest_leaf: str,
    target_stat: os.stat_result | None = None,
) -> bool:
    if path.is_absolute():
        start_dir = Path(path.anchor)
        initial_parts: tuple[str, ...] = path.parts[1:]
    else:
        start_dir = Path.cwd().resolve(strict=True)
        initial_parts = path.parts
    start_stat = start_dir.stat()
    return _walk_path_uses_entry(
        start_dir, start_stat, initial_parts, dest_parent_stat, dest_leaf, target_stat
    )


def _matches_file_blob(
    blob_store: FileBlobStore,
    stream_name: str,
    target: Path,
    target_stat: os.stat_result | None,
    resolved: Path | None,
    dest_parent_stat: os.stat_result,
) -> bool:
    key = _blob_key(target.name)
    try:
        stream_dir = blob_store._path(stream_name, 0).parent
    except ValueError:
        return False
    if _path_uses_entry(stream_dir, dest_parent_stat, target.name, target_stat):
        return True
    try:
        dir_stat = os.stat(stream_dir)
    except (FileNotFoundError, NotADirectoryError):
        return False
    if not stat.S_ISDIR(dir_stat.st_mode):
        return False
    stream_dir_real = stream_dir.resolve(strict=True)

    # Direct path or parent-directory alias (including symlinks, '..', and
    # filesystem-equivalent names) into this stream's {root}/{stream}/{key}.bin layout.
    if key is not None and _same_dir_entry(
        stream_dir_real, dir_stat, f"{key}.bin", dest_parent_stat, target.name
    ):
        return True

    if target_stat is not None and resolved is not None:
        # Symlink (or symlink chain) pointing at an existing blob file.
        resolved_key = _blob_key(resolved.name)
        if resolved_key is not None:
            resolved_slot_stat = _stat_in_dir(stream_dir_real, f"{resolved_key}.bin")
            if resolved_slot_stat is not None and os.path.samestat(resolved_slot_stat, target_stat):
                return True

    # Numeric slot symlinks (existing or dangling) and same-device hardlinks.
    # For regular files in stream_dir, entry.is_symlink() reads d_type without stat().
    check_hardlink = (
        target_stat is not None
        and target_stat.st_nlink > 1
        and target_stat.st_dev == dir_stat.st_dev
    )
    with os.scandir(stream_dir_real) as entries:
        for entry in entries:
            if entry.is_symlink():
                entry_key = _blob_key(entry.name)
                if entry_key is None:
                    continue
                if _walk_path_uses_entry(
                    stream_dir_real,
                    dir_stat,
                    (f"{entry_key}.bin",),
                    dest_parent_stat,
                    target.name,
                    target_stat,
                ):
                    return True
            elif check_hardlink and target_stat is not None and entry.inode() == target_stat.st_ino:
                entry_key = _blob_key(entry.name)
                if entry_key is None:
                    continue
                slot_name = f"{entry_key}.bin"
                slot_stat = (
                    entry.stat(follow_symlinks=False)
                    if entry.name == slot_name
                    else _stat_in_dir(stream_dir_real, slot_name)
                )
                if slot_stat is not None and os.path.samestat(slot_stat, target_stat):
                    return True

    return False


def _validate_output_path(store: Store, out: str) -> Path:
    raw_parent, leaf = os.path.split(out)
    if leaf in ("", ".", ".."):
        raise RenderError(f"Output path must be a file, not a directory: {out}")
    parent_raw = raw_parent or "."
    parent_stat = os.stat(parent_raw)
    if not stat.S_ISDIR(parent_stat.st_mode):
        raise NotADirectoryError(errno.ENOTDIR, os.strerror(errno.ENOTDIR), parent_raw)
    try:
        target_stat: os.stat_result | None = os.stat(out)
    except FileNotFoundError:
        target_stat = None
    dest_parent = Path(parent_raw).resolve(strict=True)
    if not os.path.samestat(dest_parent.stat(), parent_stat):
        raise RenderError(f"Output parent directory changed during validation: {out}")
    dest_target = dest_parent / leaf
    if target_stat is not None:
        if not os.path.samestat(os.stat(dest_target), target_stat):
            raise RenderError(f"Output path changed during validation: {out}")
        if stat.S_ISDIR(target_stat.st_mode):
            raise RenderError(f"Output path must be a file, not a directory: {out}")
        if any(os.path.samestat(target_stat, identity) for identity in _source_identities(store)):
            raise RenderError("--out must differ from the source recording")
    else:
        try:
            os.lstat(dest_target)
        except FileNotFoundError:
            pass
    file_stores = list(_file_blob_stores(store))
    if not file_stores:
        return dest_target
    resolved = dest_target.resolve(strict=True) if target_stat is not None else None
    if any(
        _matches_file_blob(blob_store, stream_name, dest_target, target_stat, resolved, parent_stat)
        for stream_name, blob_store in file_stores
    ):
        raise RenderError("--out must differ from the source recording")
    return dest_target


def _seek_window(store: Store, seek: float | None, seconds: float | None) -> RecordingWindow | None:
    if seek is None:
        return None
    # Even --seek 0 without a duration needs a finite display origin.
    if isinstance(store, mcap.McapStore):
        first_ns = _mcap_start_ns(store)
        origin = Decimal(first_ns).scaleb(-9) if first_ns is not None else None
    else:
        first = recording_start(store)
        origin = None
        if first is not None:
            # When adjacent timestamps span multiple nanoseconds, shortening
            # the stored float to a decimal can shift a cut by a whole step.
            origin = Decimal.from_float(first) if ulp(first) > 1e-9 else Decimal(str(first))
    if origin is None:
        raise RenderError("Cannot seek in an empty recording")
    # Round only the final bounds. 4.2 + 0.4 must include 4.6, and a duration
    # of 0.2 must end exactly where the next --seek 0.6 starts.
    offset = origin + Decimal(str(seek))
    start = float(offset)
    end = inf if seconds is None else float(offset + Decimal(str(seconds)))
    if not isfinite(start) or (seconds is not None and (not isfinite(end) or end <= start)):
        raise RenderError("Requested time window is out of range")
    return RecordingWindow(start, end)


def _decode(obs: Observation[Any], *, skip_missing: bool = False) -> Any:
    """Skip malformed or absent images without losing the next frame on the stream."""
    try:
        return obs.data
    except (ValueError, struct.error, _MissingBlobError) as exc:
        if skip_missing and isinstance(exc, _MissingBlobError):
            return None
        if obs.data_type not in (Image, CompressedImage):
            raise
        print(f"  skip packet at {obs.ts}: {exc}")
        return None


def _to_rerun(data: Any) -> Any:
    try:
        if isinstance(data, CompressedImage):
            if not data.data:
                raise ValueError(f"empty {data.format} payload")
            if data.format.startswith(("jpeg", "png")):
                data.decode()
        return data.to_rerun()
    except ValueError as exc:
        if not isinstance(data, (Image, CompressedImage, CompressedVideo)):
            # Legacy CDR video uses a separate type from the optional Unitree package.
            try:
                from dimos.robot.unitree.go2.dds.msgs.CompressedVideo import (
                    CompressedVideo as Go2CompressedVideo,
                )
            except ModuleNotFoundError as error:
                if missing_package(error) is None:
                    raise
                raise exc from None
            if not isinstance(data, Go2CompressedVideo):
                raise
        print(f"  skip {type(data).__name__} packet: {exc}")
        return None


def _renderable_packets(
    name: str, *streams: Stream[Any], skip_missing: bool = False
) -> Generator[tuple[Observation[Any], Any], None, None]:
    for stream in streams:
        with _closing_iter(stream) as rows:
            for obs in rows:
                data = _decode(obs, skip_missing=skip_missing)
                if data is None:
                    continue
                if not hasattr(data, "to_rerun"):
                    print(f"  skip {name}: {type(data).__name__} has no to_rerun()")
                    return
                preview = _to_rerun(data)
                if preview is not None and not (isinstance(preview, list) and not preview):
                    yield obs, preview


def _tf_edges(obs: Observation[TFMessage]) -> Iterator[tuple[float, Transform]]:
    """Each edge becomes available at the later of its stamp and the row time."""
    message = obs.data
    if not isfinite(obs.ts) or not message:
        return
    for transform in message.transforms:
        if isfinite(transform.ts):
            yield max(obs.ts, transform.ts), transform


def _observed_tf(rows: Iterator[Observation[TFMessage]]) -> Iterator[Observation[TFMessage]]:
    """Split only bundles whose edges need different log times or filtering."""
    from dimos.msgs.tf2_msgs.TFMessage import TFMessage

    with _closing_iter(rows) as upstream:
        for obs in upstream:
            by_time: dict[float, list[Transform]] = {}
            for ts, transform in _tf_edges(obs):
                by_time.setdefault(ts, []).append(transform)
            for ts, transforms in by_time.items():
                if ts == obs.ts and len(transforms) == len(obs.data):
                    yield obs
                else:
                    yield obs.derive(data=TFMessage(*transforms), ts=ts)


def _stream_has_tf_edge(stream: Stream[TFMessage]) -> bool:
    """Whether a TF stream contains at least one valid transform edge."""
    with _closing_iter(stream) as rows:
        return any(True for obs in rows for _ in _tf_edges(obs))


def _seek_tf(
    stream: Stream[TFMessage],
    window: RecordingWindow,
    latest: dict[str, tuple[float, Transform]],
) -> tuple[Stream[TFMessage], bool]:
    """Collect prior state and widen the row query only for bundles crossing the cut."""
    first_row = window.start
    saw_edge = False
    with _closing_iter(stream.time_range(-inf, window.start)) as prior_rows:
        for obs in prior_rows:
            for ts, transform in _tf_edges(obs):
                saw_edge = True
                if window.start <= ts < window.end:
                    first_row = min(first_row, obs.ts)
                child = transform.child_frame_id
                if ts <= window.start and (child not in latest or ts >= latest[child][0]):
                    latest[child] = (ts, transform)

    rows = RecordingWindow(first_row, window.end).apply(stream)
    return window.apply(rows.transform(_observed_tf)), saw_edge


def _pair_camera_infos(
    renderable: list[tuple[str, Stream[Any], Observation[Any]]],
    *,
    seek_start: float | None = None,
) -> tuple[dict[str, tuple[CameraInfo, str]], set[str]]:
    """Match each CameraInfo stream to the Image stream(s) it calibrates.

    Pair by ``frame_id``. Without a seek, a lone calibration and image stream
    also pair if their frames differ, using the image's frame as the parent.
    Returns (image stream -> (CameraInfo, parent frame), paired stream names).
    """
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo

    infos = [(name, obs) for name, _, obs in renderable if isinstance(obs.data, CameraInfo)]
    images = [(n, f.data) for n, _, f in renderable if isinstance(f.data, (Image, CompressedImage))]

    pinholes: dict[str, tuple[CameraInfo, str]] = {}
    paired: set[str] = set()
    for info_name, obs in infos:
        # Schedule calibration on the observation clock, even if the header differs.
        info = obs.data.with_ts(obs.ts) if seek_start is not None else obs.data
        targets = [(n, img) for n, img in images if img.frame_id and img.frame_id == info.frame_id]
        # A seek can exclude other cameras. A lone remaining image may be unrelated.
        if seek_start is None and not targets and len(infos) == 1 and len(images) == 1:
            targets = [images[0]]
            print(
                f"  {info_name}: frame_id {info.frame_id!r} matches no image stream, "
                f"pairing with {targets[0][0]!r} as the only image stream"
            )
        if not targets:
            print(f"  {info_name}: no image stream matches frame_id {info.frame_id!r}")
            continue
        for target, img in targets:
            if seek_start is not None and target in pinholes:
                # Aligned cameras can share a frame. Keep the latest calibration
                # known at the start, or the earliest in the window if none was known.
                current = pinholes[target][0].ts
                if info.ts < current <= seek_start:
                    continue
                if info.ts > seek_start and info.ts > current:
                    continue
            pinholes[target] = (info, img.frame_id or info.frame_id)
        paired.add(info_name)
    return pinholes, paired


def _frame_first_seen(
    renderable: list[tuple[str, Stream[Any], Observation[Any]]],
    frames: set[str],
    *,
    seeking: bool = False,
) -> dict[str, float]:
    """ts of the first tf observation that defines each frame in ``frames``.

    A Pinhole parented to a tf frame resolves at the origin until that frame
    exists, so it must be logged when its own frame first appears, not at the
    first tf message overall (which may be an unrelated or static edge).
    A seek must also consider earlier timestamps arriving later in the window.
    """
    from dimos.msgs.tf2_msgs.TFMessage import TFMessage

    seen: dict[str, float] = {}
    for _, stream, first in renderable:
        if not frames or not isinstance(first.data, TFMessage):
            continue
        missing = set(frames)
        with _closing_iter(stream) as rows:
            for obs in rows:
                if not missing:
                    break
                message = obs.data
                if message is None:
                    continue
                for transform in message.transforms:
                    child = transform.child_frame_id
                    if child in missing:
                        if not seeking:
                            missing.discard(child)
                        seen[child] = min(obs.ts, seen.get(child, obs.ts))
    return seen


def _mesh_colours() -> Any:
    """The bridge's mesh theme, or None when dimos-mapping is missing. Core runs without it."""
    try:
        from dimos.mapping.experimental.mesh import MeshColours
    except ModuleNotFoundError as error:
        package = missing_package(error)
        if package is None:
            raise
        print(f"  meshes keep their default colour: colours by height need {package}")
        return None
    return MeshColours()


def _open_viewer(rrd: str) -> None:
    exe = find_executable("rerun")
    if exe:
        spawn_detached([exe, rrd])
        print(f"  opening {rrd} in rerun")
    else:
        print(f"  rerun viewer not found; open manually:\n    rerun {rrd}")


def _verify_rrd(path: Path, out: str) -> None:
    """Confirm Rerun wrote a finalized recording manifest before replacing ``out``."""
    from rerun.error_utils import RerunWarning
    from rerun.experimental import RrdReader

    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RerunWarning)
            RrdReader(path).store()
    except (OSError, RuntimeError, ValueError) as exc:
        raise RenderError(f"Rerun did not finish writing {out}") from exc


@contextmanager
def _rrd_export(out_target: Path, out: str) -> Iterator[None]:
    """Write a .rrd to a sibling temp file and replace ``out_target`` only on success."""
    import rerun as rr

    from dimos.visualization.rerun.init import rerun_init

    tmp_path: Path | None = None
    try:
        rerun_init("dimos mem rerun")
        try:
            if not rr.is_enabled():
                raise RenderError("Rerun recording is disabled; cannot write .rrd")
            fd, tmp_name = tempfile.mkstemp(
                dir=out_target.parent, prefix=".rerun-", suffix=".tmp.rrd"
            )
            os.close(fd)
            tmp_path = Path(tmp_name)
            rr.save(str(tmp_path))
            yield
        finally:
            rr.rerun_shutdown()  # flush + close the .rrd before moving or cleaning up
        _verify_rrd(tmp_path, out)
        os.replace(tmp_path, out_target)
    except BaseException:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)
        raise


@needs_rerun
def render_store(
    store: Store,
    *,
    out: str | None = None,
    seek: float | None = None,
    seconds: float | None = None,
    no_gui: bool = False,
    root: str | None = None,
) -> str:
    """Render ``store`` to a ``.rrd`` and (unless ``no_gui``) open the rerun viewer.

    Explicit ``seek`` uses a half-open window from the recording start.
    Otherwise ``seconds`` keeps the inclusive cutoff from the first renderable
    arrivals. ``root`` nests every stream under that entity path
    (``<root>/<name>``) — except a stream whose name matches ``root``'s last
    segment, which stays at ``<root>`` itself. Returns the ``.rrd`` path.
    """
    # Load the optional Rerun SDK only when rendering.
    import rerun as rr

    from dimos.core.introspection.utils import GROUP_COLORS
    from dimos.memory.utils.progress import progress
    from dimos.msgs.nav_msgs.Path import Path as NavPath
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
    from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh
    from dimos.msgs.tf2_msgs.TFMessage import TfFrameTree, TFMessage

    validate_render_times(seek, seconds)
    store = _lazy_blob_view(store)
    src = (
        store._path
        if isinstance(store, mcap.McapStore)
        else getattr(getattr(store, "config", None), "path", None)
    )
    if src == ":memory:":
        src = None
    if out is None:
        out = str(generated_sibling(Path(src or "store").with_suffix(".rrd")))
    else:
        writable_data_path(out)
    out_target = _validate_output_path(store, out)
    writable_data_path(out_target)
    window = _seek_window(store, seek, seconds)

    base = root.strip("/") if root else ""

    def entity(name: str) -> str:
        # <root>/<name>, but a stream named like root's last segment stays at <root>.
        if not base:
            return name
        return base if name == base.rsplit("/", 1)[-1] else f"{base}/{name}"

    # Discover renderable streams (payload has a working to_rerun) + shared anchor.
    renderable: list[tuple[str, Stream[Any], Observation[Any]]] = []
    latest_tf: dict[str, tuple[float, Transform]] = {}
    unchecked_tf: list[Stream[TFMessage]] = []
    has_tf = False
    for name, stream in store.streams.items():
        if window and stream.data_type is TFMessage:
            selected, saw_prior_tf = _seek_tf(stream, window, latest_tf)
            if saw_prior_tf:
                has_tf = True
        else:
            selected = window.apply(stream) if window else stream
            saw_prior_tf = False
        candidates: tuple[Stream[Any], ...] = (selected,)
        if window and stream.data_type is CameraInfo:
            prior_infos = stream.time_range(-inf, window.start).order_by("ts", desc=True)
            candidates = (prior_infos, selected.order_by("ts"))
        skip_missing = not hasattr(stream.data_type, "to_rerun")
        with closing(_renderable_packets(name, *candidates, skip_missing=skip_missing)) as packets:
            packet = next(packets, None)
        if packet is None:
            # A missing frame differs from a recording with no real TF edges at all.
            if (
                window
                and stream.data_type is TFMessage
                and not saw_prior_tf
                and isfinite(window.end)
            ):
                unchecked_tf.append(stream)
            continue
        first, preview = packet
        if (
            window
            and seek
            and isinstance(preview, rr.VideoStream)
            and stream.before(window.start).exists()
        ):
            print(
                f"  {name}: video may start at the next keyframe. Reduce --seek and "
                "increase --seconds by the same amount to include earlier packets."
            )
        if isinstance(first.data, TFMessage):
            has_tf = True
        renderable.append((name, selected, first))

    # A prior calibration is only a pairing candidate. If unpaired, keep the
    # stream whenever it has actual rows to render in the selected window.
    pinholes, paired = _pair_camera_infos(renderable, seek_start=window.start if window else None)
    renderable = [
        (name, selected, first)
        for name, selected, first in renderable
        if name not in paired and (window is None or first.ts >= window.start or selected.exists())
    ]

    if not renderable:
        if window is not None:
            raise RenderError("No renderable observations in the requested window")
        print("nothing renderable in this store")
        return out
    t0 = window.start if window else min(first.ts for _, _, first in renderable)

    if pinholes and not has_tf and window is not None:
        has_tf = any(
            _stream_has_tf_edge(stream.time_range(window.start, inf)) for stream in unchecked_tf
        )

    # Log each pinhole when its own parent frame first appears in tf: before
    # that the frame is undefined and the pinhole would sit at the origin.
    frames = {frame for _, frame in pinholes.values()}
    frame_at = _frame_first_seen(renderable, frames - latest_tf.keys(), seeking=bool(window))

    with _rrd_export(out_target, out):
        for image_name, (info, frame) in pinholes.items():
            pinhole = info.to_rerun_pinhole(optical_frame=frame)
            at = t0 if not has_tf or frame in latest_tf else frame_at.get(frame)
            if not has_tf and (window is None or info.ts <= t0):
                rr.log(entity(image_name), pinhole, static=True)
                print(f"  {image_name}: pinhole from camera_info (frame {frame!r}, static: no tf)")
            elif at is None:
                print(f"  {image_name}: pinhole skipped, frame {frame!r} never appears in tf")
            elif window is None and seconds is not None and at - t0 > seconds:
                print(
                    f"  {image_name}: pinhole skipped, frame {frame!r} first appears after the window"
                )
            else:
                if window:
                    at = max(at, info.ts)
                rr.set_time("time", duration=at - t0)
                rr.log(entity(image_name), pinhole)
                print(
                    f"  {image_name}: pinhole from camera_info (frame {frame!r} at +{at - t0:.2f}s)"
                )

        tf_tree = TfFrameTree()
        # MeshColours tracks heights across chunks in this recording.
        get_mesh_colours = cache(_mesh_colours)
        path_colours: dict[str, tuple[int, int, int]] = {}
        # A real update at zero supersedes the prior pose for that child.
        prior = [transform for ts, transform in latest_tf.values() if ts < t0]
        if prior:
            rr.set_time("time", duration=0.0)
            for tf_path, arch in TFMessage(*prior).to_rerun(tf_tree):
                rr.log(tf_path, arch)

        for name, stream, _ in renderable:
            path = entity(name)
            frame_times: dict[str, float] = {}
            # Stored streams iterate in arrival order, not timestamp order: let the store select
            # every observation up to the cutoff instead of stopping at the first one past it.
            if window is None and seconds is not None:
                stream = stream.time_range(-inf, t0 + seconds)
            with (
                progress(store.stream(name).count(), label=name) as report,
                _closing_iter(stream) as rows,
            ):
                for obs in rows:
                    payload = _decode(obs)
                    report(obs)
                    if payload is None:
                        continue
                    rr.set_time("time", duration=obs.ts - t0)
                    if isinstance(payload, TFMessage):  # absolute tf paths, like the bridge
                        for tf_path, arch in payload.to_rerun(tf_tree):
                            rr.log(tf_path, arch)
                        continue
                    if isinstance(payload, TriangleMesh):
                        mesh_colours = get_mesh_colours()
                        if mesh_colours is not None:  # the bridge's mesh theme
                            for entry in mesh_colours(payload):
                                rr.log(entry.path, entry.archetype, static=entry.static)
                        else:  # an entity per chunk, or each chunk would replace the one before
                            rr.log(mesh_chunk_path(payload.key), payload.to_rerun(), static=True)
                        continue
                    if isinstance(payload, NavPath):  # thin, at true height, one colour per stream
                        # The blueprint graph palette, assigned in stream order so paths stay distinct.
                        hex_colour = GROUP_COLORS[len(path_colours) % len(GROUP_COLORS)]
                        colour = path_colours.setdefault(
                            name,
                            (
                                int(hex_colour[1:3], 16),
                                int(hex_colour[3:5], 16),
                                int(hex_colour[5:7], 16),
                            ),
                        )
                        data = payload.to_rerun(color=colour, z_offset=0.0, radii=0.015)
                    else:
                        data = _to_rerun(payload)
                    if data is None or (isinstance(data, list) and not data):
                        continue
                    if isinstance(data, list):  # RerunMulti: [(subpath, archetype), ...]
                        for sub, arch in data:
                            rr.log(f"{path}/{sub}", arch)
                    else:
                        rr.log(path, data)
                    frame_id = getattr(payload, "frame_id", None)
                    if frame_id and not isinstance(data, rr.Transform3D):
                        frame_times[frame_id] = min(obs.ts, frame_times.get(frame_id, obs.ts))

            # A fixed camera needs one link at its earliest timestamp. Only rescan
            # changing parents in time order: encoded samples must stay in arrival order.
            if len(frame_times) > 1:
                attached: str | None = None
                with closing(_renderable_packets(name, stream.order_by("ts"))) as packets:
                    for obs, data in packets:
                        frame_id = getattr(obs.data, "frame_id", None)
                        if (
                            frame_id
                            and frame_id != attached
                            and not isinstance(data, rr.Transform3D)
                        ):
                            rr.set_time("time", duration=obs.ts - t0)
                            rr.log(path, rr.Transform3D(parent_frame=f"tf#/{frame_id}"))
                            attached = frame_id
            else:
                for frame_id, stamp in frame_times.items():
                    rr.set_time("time", duration=stamp - t0)
                    rr.log(path, rr.Transform3D(parent_frame=f"tf#/{frame_id}"))
    print(f"wrote {out}")
    if not no_gui:
        _open_viewer(out)
    return out
