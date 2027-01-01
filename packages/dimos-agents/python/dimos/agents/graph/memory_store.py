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

"""Persist ``retrieval_index.v1`` and keyframe JPEGs for the graph memory bank."""

from __future__ import annotations

import base64
import json
from pathlib import Path
import threading
import uuid

from dimos.agents.graph.index import SCHEMA, GraphIndex
from dimos.agents.graph.paths import dimos_write_data
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

INDEX_NAME = "retrieval_index.json"
FRAMES_DIR = "frames"
_BANK_ROOT = ("runs", "m20-graph-agent")
_SAVE_LOCK = threading.Lock()


def default_memory_dir(*, scope: str | None = None) -> Path:
    """Run-scoped memory bank under the DimOS data root.

    Without an explicit ``scope``, banks land in ``…/live/memory``.
    """
    key = (scope or "live").strip() or "live"
    return dimos_write_data().joinpath(*_BANK_ROOT, key, "memory")


def resolve_memory_dir(
    memory_dir: str | Path | None,
    *,
    scope: str | None = None,
) -> Path:
    if memory_dir is None or str(memory_dir).strip() == "":
        return default_memory_dir(scope=scope)
    return Path(memory_dir).expanduser()


def index_path(directory: Path) -> Path:
    return directory / INDEX_NAME


def save_memory(index: GraphIndex, directory: Path) -> Path:
    """Write the current index and keyframe JPEGs. Returns the index path."""
    with _SAVE_LOCK:
        directory.mkdir(parents=True, exist_ok=True)
        frames_dir = directory / FRAMES_DIR
        frames_dir.mkdir(parents=True, exist_ok=True)
        snapshot = index.snapshot()
        keep = {int(frame["frame_id"]) for frame in snapshot.get("frames") or []}
        previous_unowned, had_index = _previous_ownership(directory)
        disk_before = jpeg_frame_ids(directory)
        if had_index:
            unowned = set(previous_unowned)
        else:
            # A missing or corrupt index does not own the JPEGs already on disk.
            unowned = set(disk_before)
        unowned -= keep
        snapshot["unowned_frames"] = sorted(unowned)
        token = uuid.uuid4().hex
        path = index_path(directory)
        dirty = index.dirty_jpeg_ids()
        jpegs = index.jpeg_items()
        for frame_id, payload in jpegs.items():
            if int(frame_id) not in keep or not payload:
                continue
            target = frames_dir / f"{int(frame_id)}.jpg"
            if int(frame_id) not in dirty and target.is_file():
                continue
            raw = base64.b64decode(payload)
            if target.is_file() and target.read_bytes() == raw:
                continue
            tmp = frames_dir / f"{int(frame_id)}.{token}.jpg.tmp"
            tmp.write_bytes(raw)
            tmp.replace(target)
        for frame_id, payload in jpegs.items():
            if int(frame_id) not in keep or not payload:
                continue
            if not (frames_dir / f"{int(frame_id)}.jpg").is_file():
                raise OSError(f"graph memory jpeg missing for frame {int(frame_id)}")
        tmp_index = directory / f"retrieval_index.{token}.json.tmp"
        tmp_index.write_text(json.dumps(snapshot, indent=2), encoding="utf-8")
        tmp_index.replace(path)
        for stale in frames_dir.glob("*.jpg"):
            try:
                frame_id = int(stale.stem)
            except ValueError:
                continue
            if frame_id in keep or frame_id in unowned:
                continue
            try:
                stale.unlink(missing_ok=True)
            except OSError:
                logger.warning("graph memory could not delete stale jpeg", path=str(stale))
        index.mark_jpegs_saved()
        return path


def _previous_ownership(directory: Path) -> tuple[set[int], bool]:
    """JPEG ids the published index never owned, and whether that index is valid."""
    path = index_path(directory)
    if not path.is_file():
        return set(), False
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return set(), False
    if not isinstance(payload, dict):
        return set(), False
    if payload.get("schema") not in (None, SCHEMA):
        return set(), False
    if payload.get("schema") is None and not (payload.get("frames") or payload.get("objects")):
        return set(), False
    unowned = {int(frame_id) for frame_id in payload.get("unowned_frames") or []}
    return unowned, True


def jpeg_frame_ids(directory: Path) -> set[int]:
    """Frame ids that currently have a JPEG on disk."""
    frames_dir = directory / FRAMES_DIR
    if not frames_dir.is_dir():
        return set()
    ids: set[int] = set()
    for jpeg_path in frames_dir.glob("*.jpg"):
        try:
            ids.add(int(jpeg_path.stem))
        except ValueError:
            continue
    return ids


def load_memory(index: GraphIndex, directory: Path) -> bool:
    """Reload a persisted index and JPEGs. Returns whether an index was found."""
    path = index_path(directory)
    if not path.is_file():
        return False
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("memory index is not an object")
    if payload.get("schema") not in (None, SCHEMA):
        raise ValueError(f"unsupported index schema {payload.get('schema')!r}")
    if payload.get("schema") is None and not (payload.get("frames") or payload.get("objects")):
        raise ValueError("memory index is incomplete")
    keep = {int(frame["frame_id"]) for frame in payload.get("frames") or []}
    jpegs: dict[int, str] = {}
    frames_dir = directory / FRAMES_DIR
    if frames_dir.is_dir():
        for jpeg_path in frames_dir.glob("*.jpg"):
            try:
                frame_id = int(jpeg_path.stem)
            except ValueError:
                continue
            if frame_id not in keep:
                continue
            try:
                jpeg_bytes = jpeg_path.read_bytes()
            except OSError:
                logger.warning("graph memory skipped unreadable jpeg", path=str(jpeg_path))
                continue
            jpegs[frame_id] = base64.b64encode(jpeg_bytes).decode("ascii")
    index.load_snapshot(payload)
    index.restore_jpegs(jpegs)
    return True
