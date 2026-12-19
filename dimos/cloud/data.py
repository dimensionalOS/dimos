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

"""Dimensional cloud datasets: upload / pull / ls / status / quota.

`CloudData` is a thin facade over `MultipartBackend` (today)
speaks the /v1/data blob API; a sync backend plugs in beside it without touching
callers. Transfer settings live on CloudConfig."""

from __future__ import annotations

from collections.abc import Callable
import contextlib
from datetime import datetime
import functools
import hashlib
import json
import math
import mmap
from multiprocessing.pool import ThreadPool
import os
from pathlib import Path
import shutil
import sqlite3
import sys
import tarfile
import tempfile
import threading
import time
from typing import Any

from dimos.cli.cloud import api_key
from dimos.cloud import codecs, preview
from dimos.cloud.cloud_request import CloudRequest, HttpCloudRequest, UrlExpiredError
from dimos.cloud.config import CloudConfig
from dimos.cloud.constants import PREVIEW_MAX_BYTES
from dimos.constants import DOWNLOADS_DIR, RECORDINGS_DIR
from dimos.core.run_registry import blueprint_from_run_id
from dimos.memory.cli.dataset import open_store
from dimos.memory.utils.sqlite import read_only_sqlite_uri
from dimos.utils.data import is_packaged_data, writable_data_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

Progress = Callable[[str, int, int], None]  # (phase, done_bytes, total_bytes)

# an upload opens one connection per this much data, since each new one starts slow
BYTES_PER_CONNECTION = 32 << 20
# small files don't need multiple connections because that just adds overhead
SINGLE_PART_MAX = 64 << 20
# large files reuse many connections and use smaller parts
DEFAULT_PART_SIZE = 8 << 20
# long enough to outlast a brief stall on the network or at S3
RETRY_WAIT_S = 10


class _AlreadyCompleteError(Exception):
    """A re-sign found the upload already complete."""

    def __init__(self, upload: dict[str, Any]) -> None:
        self.upload = upload


class _AbandonedError(Exception):
    """The upload ended while this part was still being sent."""


class DataApi:
    """The /v1/data operations, by name. The only place routes and payloads live."""

    PREFIX = "/v1/data"

    def __init__(self, request: CloudRequest) -> None:
        self.t = request

    def create(self, **spec: Any) -> dict[str, Any]:
        return self.t.request("POST", f"{self.PREFIX}/uploads", spec)

    def status(self, upload_id: str) -> dict[str, Any]:
        return self.t.request("GET", f"{self.PREFIX}/uploads/{upload_id}")

    def complete(self, upload_id: str, parts: list[dict[str, Any]]) -> dict[str, Any]:
        return self.t.request(
            "POST", f"{self.PREFIX}/uploads/{upload_id}/complete", {"parts": parts}
        )

    def download(self, upload_id: str) -> dict[str, Any]:
        return self.t.request("GET", f"{self.PREFIX}/uploads/{upload_id}/download")

    def list(self) -> list[dict[str, Any]]:
        return list(self.t.request("GET", f"{self.PREFIX}/uploads")["uploads"])

    def quota(self) -> dict[str, Any]:
        return self.t.request("GET", f"{self.PREFIX}/quota")

    def put_preview(self, upload_id: str, doc: dict[str, Any]) -> dict[str, Any]:
        return self.t.request("PUT", f"{self.PREFIX}/uploads/{upload_id}/preview", doc)

    def confirm_video(self, upload_id: str) -> dict[str, Any]:
        return self.t.request("POST", f"{self.PREFIX}/uploads/{upload_id}/preview/video")

    def put_part(self, url: str, chunk: bytes | memoryview) -> None:
        self.t.put(url, chunk)

    def fetch(
        self, url: str, dst: Path, progress: Callable[[int, int], None] | None = None
    ) -> None:
        self.t.download(url, dst, progress)


class MultipartBackend:
    """Blob artifacts via /v1/data: presigned multipart to S3, server-side part
    listing as the only resume state, sha256-verified pulls."""

    def __init__(
        self,
        api: DataApi,
        codec_id: str,
        staging_dir: Path | None,
        retries: int,
        parallel_parts: int,
    ) -> None:
        self.api, self.codec_id, self.staging_dir, self.retries, self.parallel_parts = (
            api,
            codec_id,
            staging_dir,
            retries,
            parallel_parts,
        )

    def _retry(self, fn: Any, what: str) -> Any:
        for attempt in range(1, self.retries + 2):
            try:
                return fn()
            except UrlExpiredError:
                # only a re-sign helps, which is the caller's to do
                raise
            except (OSError, RuntimeError) as e:
                if attempt > self.retries:
                    raise RuntimeError(f"{what} failed after {attempt} attempts: {e}") from e
                time.sleep(RETRY_WAIT_S)

    def _staging(
        self, beside: Path, *, outside: Path | None = None
    ) -> tempfile.TemporaryDirectory[str]:
        parent = self.staging_dir or beside.parent
        if self.staging_dir is None and is_packaged_data(parent):
            parent = Path(tempfile.gettempdir())
        if outside is not None:
            parent = parent.resolve()
            if parent.is_relative_to(outside):
                parent = outside.parent
            if parent.is_relative_to(outside):
                raise RuntimeError("directory upload needs staging outside the source tree")
        writable_data_path(parent).mkdir(parents=True, exist_ok=True)
        _reap_stale(parent, keep=outside)
        return tempfile.TemporaryDirectory(prefix=".dimos-staging-", dir=parent)

    def upload(
        self,
        path: Path,
        *,
        robot_id: str | None,
        kind: str,
        part_size: int | None,
        progress: Progress | None,
    ) -> dict[str, Any]:
        tick = progress or (lambda phase, done, total: None)
        root = path.resolve() if path.is_dir() else None
        with self._staging(root or path, outside=root) as tmp:
            if root is not None:
                name = path.name if path.name not in ("", "..") else root.name or "root"
                path = Path(tmp) / f"{name}.tar"
                with tarfile.open(path, "w") as tar:
                    tar.add(root, arcname=name)
            source = path
            if root is None and path.suffix != ".mcap" and _sqlite_streams(path) is not None:
                source = Path(tmp) / "snapshot.db"
                _snapshot_recording(path, source)
            manifest = _manifest(source)
            is_recording = path.suffix == ".mcap" or manifest is not None
            if bp := _blueprint(path):
                manifest = dict(manifest or {}, blueprint=bp)
            # A file already carrying the codec's suffix uploads as-is; it must not be
            # stamped, or pull would decompress bytes we never compressed.
            compress = bool(self.codec_id) and path.suffix != codecs.suffix(self.codec_id)
            filename = path.name + (codecs.suffix(self.codec_id) if compress else "")
            if compress:
                _require_space(Path(tmp), source.stat().st_size)
                artifact = Path(tmp) / filename
                tick("compress", 0, 0)
                codecs.compress(self.codec_id, source, artifact)
            else:
                artifact = source
            size = artifact.stat().st_size
            if part_size is None:
                part_size = size if size <= SINGLE_PART_MAX else DEFAULT_PART_SIZE
            spec = dict(
                filename=filename,
                size=size,
                sha256=_sha256(artifact),
                kind=kind,
                content_encoding=self.codec_id if compress else None,
                robot_id=robot_id,
                manifest=manifest,
                part_size=part_size,
            )
            create = self.api.create(**spec)
            if create["state"] == "complete":
                # already uploaded: (re)send the preview, so a failed send is repaired
                # by simply running the upload again
                return {
                    **create,
                    "skipped": True,
                    "preview": self._preview(create["upload_id"], source, Path(tmp))
                    if is_recording
                    else None,
                }
            uid = create["upload_id"]
            if finished := self._send_parts(artifact, spec, create, tick):
                return {**finished, "skipped": True}
            parts = sorted(self.status(uid)["parts"], key=lambda p: p["part_number"])
            done = self.api.complete(uid, parts)
            return {
                **done,
                "upload_id": uid,
                "skipped": False,
                "preview": self._preview(uid, source, Path(tmp)) if is_recording else None,
            }

    def _send_parts(
        self, artifact: Path, spec: dict[str, Any], create: dict[str, Any], tick: Progress
    ) -> dict[str, Any] | None:
        """Send the parts the server lacks, up to `parallel_parts` at a time. Returns
        the upload if a re-sign finds it already complete."""
        size, ps = spec["size"], create["part_size"]
        uploaded = {p["part_number"] for p in self.status(create["upload_id"])["parts"]}
        done = sum(min(ps, size - (n - 1) * ps) for n in uploaded)
        tick("upload", done, size)
        urls = {p["part_number"]: p["url"] for p in create["part_urls"]}
        resign_lock = threading.Lock()
        abandoned = threading.Event()
        with artifact.open("rb") as f:
            # Never closed, because an interrupted part may still be sending a slice.
            # An empty file can't be mapped.
            data = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) if size else b""

        def send(n: int) -> int:
            chunk = memoryview(data)[(n - 1) * ps : n * ps]

            def put(url: str) -> None:
                if abandoned.is_set():
                    raise _AbandonedError
                self.api.put_part(url, chunk)

            url = urls[n]
            try:
                self._retry(functools.partial(put, url), f"part {n}")
            except UrlExpiredError:
                # Part URLs share one presign expiry, so a slow upload gets 403 from S3.
                # create is idempotent by sha256 and re-signs every URL. The first part
                # to notice re-signs and the rest reuse its URLs.
                with resign_lock:
                    if urls[n] == url and not abandoned.is_set():
                        fresh = self.api.create(**spec)
                        if fresh["state"] == "complete":
                            raise _AlreadyCompleteError(fresh) from None
                        urls.update({p["part_number"]: p["url"] for p in fresh["part_urls"]})
                self._retry(functools.partial(put, urls[n]), f"part {n}")
            return len(chunk)

        missing = [n for n in sorted(urls) if n not in uploaded]
        # one connection per BYTES_PER_CONNECTION still to send
        wanted = math.ceil((size - done) / BYTES_PER_CONNECTION)
        # capped at the configured maximum
        connections = max(1, min(wanted, self.parallel_parts))
        try:
            # daemon workers, so the process can exit immediately instead
            # of waiting for the parts in flight.
            with ThreadPool(connections) as pool:
                for sent in pool.imap_unordered(send, missing):
                    done += sent
                    tick("upload", done, size)
        except _AlreadyCompleteError as e:
            return e.upload
        finally:
            abandoned.set()
        return None

    def _preview(self, upload_id: str, path: Path, tmp: Path) -> str:
        """Build the console preview from the recording used for the upload."""
        try:
            clip = tmp / "timelapse.mp4"
            note = ""
            with open_store(path, read_only=True) as store:
                doc = preview.build(store)
                try:  # the preview stands without its clip
                    video = preview.timelapse(store, clip) if doc is not None else None
                except Exception as e:
                    video, note = None, f" (no timelapse: {e})"
            if doc is None:
                return "none (no lidar, camera or odometry)"
            if video:
                doc["video"] = video
            # The transport sends ASCII-escaped JSON, so its length is the UTF-8 byte count.
            size = len(json.dumps(doc, allow_nan=False))
            if "timing" in doc and size > PREVIEW_MAX_BYTES:
                del doc["timing"]
                if "lidar" in doc["streams"]:
                    doc["streams"].pop("odom", None)  # only the timing report needed both counts
                logger.warning("Preview timing omitted: preview exceeds size limit", size=size)
                size = len(json.dumps(doc, allow_nan=False))
            if size > PREVIEW_MAX_BYTES:
                return f"failed: preview size {size} exceeds {PREVIEW_MAX_BYTES} bytes"
            sent = self.api.put_preview(upload_id, doc)
            if not (video and sent.get("video_url")):
                return "sent" + note
            self.api.put_part(sent["video_url"], clip.read_bytes())
            self.api.confirm_video(upload_id)  # the console links the clip only after this
            return f"sent (+ {video['duration_s']:.0f} s timelapse, {video['bytes'] / 1e6:.1f} MB)"
        except Exception as e:
            return f"failed: {e}"

    def pull(
        self,
        upload_id: str,
        dest: Path | None,
        tag: str = "",
        progress: Progress | None = None,
        size: int = 0,
    ) -> Path:
        tick = progress or (lambda phase, done, total: None)
        d = self.api.download(upload_id)
        wire = d.get("content_encoding") or ""
        out = dest or DOWNLOADS_DIR / f"{tag}{_plain_name(d['filename'], wire)}"
        writable_data_path(out).parent.mkdir(parents=True, exist_ok=True)
        with self._staging(out) as tmp:
            if size:
                # wire and decompressed copies coexist in staging before the move
                _require_space(Path(tmp), size * 2 if wire else size)
            raw = Path(tmp) / "wire"
            tick("download", 0, 0)
            self._retry(
                functools.partial(
                    self.api.fetch, d["url"], raw, lambda done, total: tick("download", done, total)
                ),
                "download",
            )
            tick("verify", 0, 0)
            if _sha256(raw) != d["sha256"]:
                raise RuntimeError("sha256 mismatch — refusing to keep the file")
            if wire:
                tick("decompress", 0, 0)
                codecs.decompress(wire, raw, plain := Path(tmp) / "plain")
            else:
                raw.rename(plain := Path(tmp) / "plain")
            _move_into_place(plain, out)
        return out

    def ls(self) -> list[dict[str, Any]]:
        return self.api.list()

    def status(self, upload_id: str) -> dict[str, Any]:
        return self.api.status(upload_id)

    def quota(self) -> dict[str, Any]:
        return self.api.quota()


class CloudData:
    """Facade: resolves auth + config once, delegates to the configured backend."""

    def __init__(
        self, backend: MultipartBackend | None = None, *, config: CloudConfig | None = None
    ) -> None:
        self.config = config if config is not None else CloudConfig()
        if backend is None:
            key = api_key(self.config)
            if not key:
                raise RuntimeError("not logged in — run `dimos login`")
            request = HttpCloudRequest(self.config.url, key, self.config.http_timeout)
            backend = MultipartBackend(
                DataApi(request),
                self.config.upload_codec,
                self.config.staging_dir,
                self.config.upload_retries,
                self.config.upload_parallel_parts,
            )
        self.backend = backend

    def upload(
        self,
        path: Path,
        robot_id: str | None = None,
        kind: str | None = None,
        chunk_mb: int | None = None,
        progress: Progress | None = None,
        skip_recent: bool = False,
    ) -> dict[str, Any]:
        path = path.expanduser()
        is_dir = path.is_dir()
        if not is_dir:
            if not path.is_file():
                raise FileNotFoundError(path)
            if _is_sidecar(path):
                raise RuntimeError(f"{path.name} is a SQLite sidecar, not the data file")
        if skip_recent and time.time() - path.stat().st_mtime < self.config.upload_quiet_s:
            raise RuntimeError("file still being written — skipped")
        chunk_mb = chunk_mb if chunk_mb is not None else self.config.upload_chunk_mb
        return self.backend.upload(
            path,
            robot_id=robot_id,
            kind=kind or ("blob" if is_dir else kind_of(path)),
            part_size=chunk_mb * 2**20 if chunk_mb else None,
            progress=progress,
        )

    def resolve(self, prefix: str | None) -> dict[str, Any]:
        """Upload row from an id prefix (as printed by `ls`); None -> newest complete."""
        rows = [u for u in self.ls() if u["state"] == "complete"]
        hits = [u for u in rows if not prefix or u["id"].startswith(prefix)]
        if not hits:
            raise RuntimeError(f"no upload matching {prefix!r}" if prefix else "no uploads")
        if prefix and len(hits) > 1 and hits[0]["id"] != prefix:
            raise RuntimeError(f"ambiguous id prefix {prefix!r}")
        return hits[0]

    def pull(
        self, upload_id: str | None, dest: Path | None = None, progress: Progress | None = None
    ) -> Path:
        row = self.resolve(upload_id)
        return self.backend.pull(
            str(row["id"]),
            dest,
            tag=_tag(row),
            progress=progress,
            size=int(row.get("size") or 0),
        )

    def ls(self) -> list[dict[str, Any]]:
        return self.backend.ls()

    def status(self, upload_id: str) -> dict[str, Any]:
        return self.backend.status(upload_id)

    def quota(self) -> dict[str, Any]:
        return self.backend.quota()


def recordings(newer_than_s: float | None = None) -> list[Path]:
    """Files under RECORDINGS_DIR (recursively: runs live in per-run subdirectories) by
    mtime, oldest first, any format; sidecars and staging dirs excluded."""
    cutoff = time.time() - newer_than_s if newer_than_s else None
    found = []
    for p in RECORDINGS_DIR.rglob("*"):
        try:
            if (
                not p.is_file()
                or _is_sidecar(p)
                or any(
                    part.startswith(".dimos-staging-")
                    for part in p.relative_to(RECORDINGS_DIR).parts
                )
            ):
                continue
            mtime = p.stat().st_mtime
        except FileNotFoundError:
            continue
        if cutoff is None or mtime >= cutoff:
            found.append((mtime, p))
    return [p for _mtime, p in sorted(found)]


def kind_of(path: Path) -> str:
    """Server category inferred from the file: a dimos recording (mem2 sqlite with a
    `_streams` table, or mcap) is `recording`; everything else is a generic `blob`.
    `--kind` overrides for video/pointcloud/log."""
    if path.suffix == ".mcap" or _manifest(path) is not None:
        return "recording"
    return "blob"


def _require_space(where: Path, need: int) -> None:
    """Uploads and pulls stage copies beside the file (or in DIMOS_CLOUD_STAGING_DIR); fail
    before starting rather than at 99% of a 100 GB transfer."""
    free = shutil.disk_usage(where).free
    if free < need:
        raise RuntimeError(
            f"{where} has {free / 2**30:.1f} GB free, need ~{need / 2**30:.1f} GB to stage — "
            "set DIMOS_CLOUD_STAGING_DIR to a larger partition"
        )


def _reap_stale(parent: Path, max_age_s: float = 86400, *, keep: Path | None = None) -> None:
    """A SIGKILL mid-transfer orphans the staging dir beside the file; nothing else
    would ever remove it."""
    for d in parent.glob(".dimos-staging-*"):
        if keep is not None and keep.is_relative_to(d):
            continue
        try:
            if d.is_dir() and time.time() - d.stat().st_mtime > max_age_s:
                shutil.rmtree(d, ignore_errors=True)
        except FileNotFoundError:
            continue


def _move_into_place(src: Path, out: Path) -> None:
    """Atomic replace; a cross-filesystem staging dir falls back to copy-then-rename
    so the destination is still never left truncated."""
    try:
        src.replace(out)
    except OSError:
        fd, tmp = tempfile.mkstemp(prefix=out.name + ".", dir=out.parent)
        os.close(fd)
        shutil.move(str(src), tmp)
        Path(tmp).replace(out)


def _is_sidecar(path: Path) -> bool:
    return path.name.endswith(("-shm", "-wal", "-journal"))  # SQLite's own suffixes


def _snapshot_recording(path: Path, dest: Path) -> None:
    with contextlib.closing(sqlite3.connect(read_only_sqlite_uri(path), uri=True)) as conn:
        conn.execute("BEGIN")
        pages = conn.execute("PRAGMA page_count").fetchone()[0]
        _require_space(dest.parent, pages * conn.execute("PRAGMA page_size").fetchone()[0])
        wal = Path(f"{path.resolve()}-wal")
        if wal.exists() and wal.stat().st_size:
            with contextlib.closing(sqlite3.connect(dest)) as snapshot:
                conn.backup(snapshot)
        else:
            # The read transaction pins these pages. Preserve the bytes of a standalone file.
            shutil.copyfile(path, dest)


def _sqlite_streams(db: Path) -> list[dict[str, Any]] | None:
    uri = read_only_sqlite_uri(db)
    try:
        with contextlib.closing(sqlite3.connect(uri, uri=True)) as conn:
            rows = conn.execute("SELECT name, config FROM _streams").fetchall()
    except sqlite3.Error:
        return None
    return [{"name": n, **json.loads(c)} for n, c in rows]


def _store_streams(recording: Path) -> list[dict[str, Any]] | None:
    """What a recording that isn't a dimos sqlite database holds, asked of the store itself."""
    try:
        with open_store(recording, read_only=True) as store:
            streams = []
            for name in store.list_streams():
                try:
                    payload = store.stream(name).data_type
                except Exception:  # a channel whose type won't import still leaves the rest
                    continue
                streams.append(
                    {
                        "name": name,
                        "payload_module": f"{payload.__module__}.{payload.__qualname__}"
                        if payload
                        else None,
                    }
                )
            return streams
    except Exception:
        return None


def _manifest(recording: Path) -> dict[str, Any] | None:
    """What the recording holds: the server keeps it, and it is what says a preview can be built.

    A dimos sqlite database answers from its own `_streams` table, cheaply and without importing
    any dimos type. Anything else — an .mcap — is opened as a store and asked instead. Without
    that an .mcap had no manifest, and no manifest meant no console preview at all, whatever the
    preview itself could make of it.
    """
    streams = _sqlite_streams(recording)
    if streams is None:
        streams = _store_streams(recording)
    return {"streams": streams} if streams else None


def _plain_name(filename: str, wire: str) -> str:
    name = Path(filename).name.removesuffix(codecs.suffix(wire))
    if not name or name in (".", ".."):
        raise RuntimeError(f"server returned an invalid filename: {filename!r}")
    return name


def _tag(row: dict[str, Any]) -> str:
    """Filename prefix that keeps pulls distinguishable: upload time + id."""
    uid = str(row["id"])[:8]
    try:
        stamp = datetime.fromisoformat(str(row["created_at"]))
    except (KeyError, ValueError):
        return f"{uid}-"
    return f"{stamp:%Y%m%d-%H%M%S}-{uid}-"


def _blueprint(path: Path) -> str | None:
    """Run dirs are named after their run ID (generate_run_id)."""
    return blueprint_from_run_id(path.parent.name)


def _sha256(path: Path) -> str:
    with path.open("rb") as f:
        if sys.version_info >= (3, 11):
            return hashlib.file_digest(f, "sha256").hexdigest()
        # TODO(PY311): drop this fallback for hashlib.file_digest.
        digest = hashlib.sha256()
        while chunk := f.read(2**20):
            digest.update(chunk)
        return digest.hexdigest()
