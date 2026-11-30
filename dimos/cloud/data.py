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
import filecmp
import functools
import hashlib
import json
import os
from pathlib import Path
import shutil
import sqlite3
import sys
import tarfile
import tempfile
import time
from typing import Any

from dimos.cli.cloud import api_key
from dimos.cloud import codecs, preview
from dimos.cloud.cloud_request import CloudRequest, HttpCloudRequest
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

    def put_part(self, url: str, chunk: bytes) -> None:
        self.t.put(url, chunk)

    def fetch(
        self, url: str, dst: Path, progress: Callable[[int, int], None] | None = None
    ) -> None:
        self.t.download(url, dst, progress)


class MultipartBackend:
    """Blob artifacts via /v1/data: presigned multipart to S3, server-side part
    listing as the only resume state, sha256-verified pulls."""

    def __init__(self, api: DataApi, codec_id: str, staging_dir: Path | None, retries: int) -> None:
        self.api, self.codec_id, self.staging_dir, self.retries = (
            api,
            codec_id,
            staging_dir,
            retries,
        )

    def _retry(self, fn: Any, what: str) -> Any:
        for attempt in range(1, self.retries + 2):
            try:
                return fn()
            except (OSError, RuntimeError) as e:
                if attempt > self.retries:
                    raise RuntimeError(f"{what} failed after {attempt} attempts: {e}") from e
                time.sleep(attempt)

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
        kind: str | None = None,
        part_size: int | None,
        progress: Progress | None,
    ) -> dict[str, Any]:
        tick = progress or (lambda phase, done, total: None)
        orig_path = path
        root = path.resolve() if path.is_dir() else None
        is_sqlite = root is None and _is_sqlite_file(path)
        with self._staging(root or path, outside=root) as tmp:
            tmp_dir = Path(tmp)
            sqlite_state: _SourceSig | None = None
            if root is not None:
                name = path.name if path.name not in ("", "..") else root.name or "root"
                path = tmp_dir / f"{name}.tar"
                with tarfile.open(path, "w") as tar:
                    tar.add(root, arcname=name)
            orig_name = path.name
            # A file already carrying the codec's suffix uploads as-is; it must not be
            # stamped, or pull would decompress bytes we never compressed.
            compress = bool(self.codec_id) and path.suffix != codecs.suffix(self.codec_id)
            if is_sqlite:
                path, sqlite_state = _stage_sqlite(orig_path, tmp_dir, compress=compress)
            manifest = _manifest(path, clean_staged=is_sqlite)
            is_recording = root is None and (orig_path.suffix == ".mcap" or manifest is not None)
            resolved_kind = kind or ("recording" if is_recording else "blob")
            if root is None and (
                bp := _blueprint(orig_path)
                or (sqlite_state is not None and _blueprint(sqlite_state[0]))
            ):
                manifest = dict(manifest or {}, blueprint=bp)
            if compress:
                if not is_sqlite:
                    _require_space(tmp_dir, path.stat().st_size)
                artifact = tmp_dir / (orig_name + codecs.suffix(self.codec_id))
                tick("compress", 0, 0)
                codecs.compress(self.codec_id, path, artifact)
                wire_name = artifact.name
            else:
                artifact = path
                wire_name = artifact.name if root is not None else orig_name
            size = artifact.stat().st_size
            spec = dict(
                filename=wire_name,
                size=size,
                sha256=_sha256(artifact),
                kind=resolved_kind,
                content_encoding=self.codec_id if compress else None,
                robot_id=robot_id,
                manifest=manifest,
                part_size=part_size,
            )
            if sqlite_state is not None and _source_state(orig_path) != sqlite_state:
                raise RuntimeError(
                    f"{orig_path.name} changed while staging for upload — "
                    "finish or stop the recording and retry"
                )
            create = self.api.create(**spec)
            if create["state"] == "complete":
                # already uploaded: (re)send the preview, so a failed send is repaired
                # by simply running the upload again
                return {
                    **create,
                    "skipped": True,
                    "preview": self._preview(
                        create["upload_id"],
                        path,
                        tmp_dir,
                        is_sqlite=is_sqlite,
                        already_staged=is_sqlite,
                    )
                    if is_recording
                    else None,
                }
            uid = create["upload_id"]
            have = {p["part_number"] for p in self.status(uid)["parts"]}
            ps = create["part_size"]
            done = min(len(have) * ps, size)
            tick("upload", done, size)
            urls = {p["part_number"]: p["url"] for p in create["part_urls"]}
            with artifact.open("rb") as f:
                for n in sorted(urls):
                    if n in have:
                        continue
                    f.seek((n - 1) * ps)
                    chunk = f.read(ps)
                    try:
                        self._retry(
                            functools.partial(self.api.put_part, urls[n], chunk), f"part {n}"
                        )
                    except RuntimeError as e:
                        if "403" not in str(e):
                            raise
                        # Part URLs are presigned at create and share one expiry
                        # clock; an upload slower than the TTL outlives them and
                        # S3 answers 403. create is idempotent by sha256 and
                        # re-signs every URL.
                        fresh = self.api.create(**spec)
                        if fresh["state"] == "complete":
                            return {**fresh, "skipped": True}
                        urls = {p["part_number"]: p["url"] for p in fresh["part_urls"]}
                        self._retry(
                            functools.partial(self.api.put_part, urls[n], chunk), f"part {n}"
                        )
                    done += len(chunk)
                    tick("upload", done, size)
            parts = sorted(self.status(uid)["parts"], key=lambda p: p["part_number"])
            done = self.api.complete(uid, parts)
            return {
                **done,
                "upload_id": uid,
                "skipped": False,
                "preview": self._preview(
                    uid, path, tmp_dir, is_sqlite=is_sqlite, already_staged=is_sqlite
                )
                if is_recording
                else None,
            }

    def _preview(
        self,
        upload_id: str,
        path: Path,
        tmp: Path,
        *,
        is_sqlite: bool | None = None,
        already_staged: bool = False,
    ) -> str:
        """The console's spatial preview, built here while the recording is at hand.
        A SQLite recording is built from a staged copy: the store opens read-write (WAL),
        and the user's recording must stay byte-identical to what was uploaded; an .mcap
        opens read-only. Best effort: the upload stands without it."""
        try:
            sqlite_input = _is_sqlite_file(path) if is_sqlite is None else is_sqlite
            source, clip = path, tmp / "timelapse.mp4"
            if sqlite_input and not already_staged:
                source = tmp / "preview.db"
                shutil.copyfile(path.resolve(), source)
            note = ""
            if sqlite_input:
                from dimos.memory.store.sqlite import SqliteStore

                store_cm: Any = SqliteStore(path=source, must_exist=True)
            else:
                store_cm = open_store(source)
            with store_cm as store:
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
        if (
            skip_recent
            and (is_dir or not _is_sqlite_file(path))
            and time.time() - path.stat().st_mtime < self.config.upload_quiet_s
        ):
            raise RuntimeError("file still being written — skipped")
        chunk_mb = chunk_mb if chunk_mb is not None else self.config.upload_chunk_mb
        return self.backend.upload(
            path,
            robot_id=robot_id,
            kind=kind,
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
    if path.suffix == ".mcap":
        return "recording"
    if _is_sqlite_file(path):
        resolved = path.resolve()
        if _has_nonempty_sidecar(resolved) and (
            is_packaged_data(resolved) or not Path(f"{resolved}-shm").exists()
        ):
            try:
                with tempfile.TemporaryDirectory(prefix=".dimos-staging-") as tmp:
                    staged, _ = _stage_sqlite(resolved, Path(tmp), compress=False)
                    return (
                        "recording" if _manifest(staged, clean_staged=True) is not None else "blob"
                    )
            except RuntimeError:
                return "blob"
        return "recording" if _manifest(resolved) is not None else "blob"
    return "recording" if _manifest(path) is not None else "blob"


_SQLITE_HEADER = b"SQLite format 3\x00"
_FileSig = tuple[int, int, int, int] | None
_SourceSig = tuple[Path, _FileSig, _FileSig, _FileSig, _FileSig]


def _copy_file(src: Path, dst: Path) -> None:
    shutil.copyfile(src, dst)


def _file_sig(path: Path, *, follow_symlinks: bool = True) -> _FileSig:
    try:
        st = path.stat(follow_symlinks=follow_symlinks)
    except FileNotFoundError:
        return None
    return (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)


def _source_state(path: Path) -> _SourceSig:
    resolved = path.resolve()
    return (
        resolved,
        _file_sig(path, follow_symlinks=False),
        _file_sig(resolved),
        _file_sig(Path(f"{resolved}-wal")),
        _file_sig(Path(f"{resolved}-journal")),
    )


def _has_nonempty_sidecar(path: Path) -> bool:
    for suffix in ("-wal", "-journal"):
        sidecar = Path(f"{path}{suffix}")
        try:
            if sidecar.is_file() and sidecar.stat().st_size > 0:
                return True
        except FileNotFoundError:
            continue
    return False


def _is_sqlite_file(path: Path) -> bool:
    try:
        resolved = path.resolve()
        with resolved.open("rb") as f:
            header = f.read(len(_SQLITE_HEADER))
    except OSError:
        return False
    return header == _SQLITE_HEADER or (header == b"" and _has_nonempty_sidecar(resolved))


def _stage_sqlite(path: Path, tmp: Path, *, compress: bool) -> tuple[Path, _SourceSig]:
    before = _source_state(path)
    resolved = before[0]
    if before[1] is None or before[2] is None:
        raise FileNotFoundError(path)
    main_bytes = before[2][2]
    wal_bytes = before[3][2] if before[3] is not None else 0
    journal_bytes = before[4][2] if before[4] is not None else 0
    sidecar_bytes = wal_bytes + journal_bytes
    extra_bytes = max(
        main_bytes + sidecar_bytes if sidecar_bytes else 0,
        main_bytes if compress else 0,
    )
    _require_space(tmp, main_bytes + extra_bytes)
    stage_dir = tmp / "stage"
    stage_dir.mkdir()
    staged = stage_dir / "staged.db"
    _copy_file(resolved if path.is_symlink() else path, staged)
    check_dir = tmp / "check"
    check_db = check_dir / "check.db"
    if sidecar_bytes > 0:
        check_dir.mkdir()
        shutil.copyfile(staged, check_db)
        try:
            if wal_bytes > 0:
                _copy_file(Path(f"{resolved}-wal"), Path(f"{check_db}-wal"))
            if journal_bytes > 0:
                _copy_file(Path(f"{resolved}-journal"), Path(f"{check_db}-journal"))
        except FileNotFoundError as exc:
            raise RuntimeError(
                f"{path.name} changed while staging for upload — finish or stop the recording and retry"
            ) from exc
    if _source_state(path) != before:
        raise RuntimeError(
            f"{path.name} changed while staging for upload — finish or stop the recording and retry"
        )
    if sidecar_bytes > 0:
        try:
            with contextlib.closing(sqlite3.connect(check_db)) as conn:
                conn.execute("PRAGMA schema_version").fetchone()
                if wal_bytes > 0:
                    row = conn.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()
                    if row is None or row[0]:
                        raise sqlite3.OperationalError("SQLite WAL checkpoint busy")
        except sqlite3.Error as exc:
            raise RuntimeError(
                f"{path.name} has unreadable or active SQLite sidecars ({exc}) — "
                "finish, stop, or recover the recording and retry"
            ) from exc
        changed = not filecmp.cmp(staged, check_db, shallow=False)
        shutil.rmtree(check_dir, ignore_errors=True)
        if changed:
            if journal_bytes > 0:
                raise RuntimeError(
                    f"{path.name} has an unrecovered SQLite rollback journal — "
                    "finish, stop, or recover the recording and retry"
                )
            raise RuntimeError(
                f"{path.name} has committed SQLite WAL data not yet in the database file — "
                "finish or stop the recording (or checkpoint its WAL) and retry"
            )
    return staged, before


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


def _sqlite_streams(db: Path, *, clean_staged: bool = False) -> list[dict[str, Any]] | None:
    target = db if clean_staged else db.resolve()
    uri = (
        f"{target.as_uri()}?mode=ro&immutable=1"
        if clean_staged
        or (not Path(f"{target}-wal").exists() and not Path(f"{target}-journal").exists())
        else read_only_sqlite_uri(target)
    )
    try:
        with contextlib.closing(sqlite3.connect(uri, uri=True)) as conn:
            rows = conn.execute("SELECT name, config FROM _streams").fetchall()
    except (sqlite3.Error, ValueError):
        return None
    return [{"name": n, **json.loads(c)} for n, c in rows]


def _store_streams(recording: Path) -> list[dict[str, Any]] | None:
    """What a recording that isn't a dimos sqlite database holds, asked of the store itself."""
    try:
        with open_store(recording) as store:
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


def _manifest(recording: Path, *, clean_staged: bool = False) -> dict[str, Any] | None:
    """What the recording holds: the server keeps it, and it is what says a preview can be built.

    A dimos sqlite database answers from its own `_streams` table, cheaply and without importing
    any dimos type. Anything else — an .mcap — is opened as a store and asked instead. Without
    that an .mcap had no manifest, and no manifest meant no console preview at all, whatever the
    preview itself could make of it.
    """
    if clean_staged or _is_sqlite_file(recording):
        streams = _sqlite_streams(recording, clean_staged=clean_staged)
    elif recording.suffix == ".mcap":
        streams = _store_streams(recording)
    else:
        streams = None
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
