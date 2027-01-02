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

"""On-disk videos-only memory: frames, segments, keyword index, and vectors."""

from __future__ import annotations

import base64
import json
from pathlib import Path
import re
import sqlite3
import threading
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.agents.video_memory.captions import (
    CaptionFn,
    SegmentWindow,
    enforce_caption,
    local_timestamp_caption,
)
from dimos.agents.video_memory.config import VideoMemoryLibraryConfig, library_note
from dimos.agents.video_memory.embed import VectorEmbedder, load_embedder
from dimos.agents.video_memory.frames import jpeg_bytes, pick_keyframe_index, sharpness
from dimos.agents.video_memory.vectors import (
    first_segments,
    fuse_rankings,
    load_vectors,
    rank_by_query,
    save_vectors,
)
from dimos.constants import STATE_DIR
from dimos.msgs.sensor_msgs.Image import Image

FRAMES_DIR = "frames"
META_NAME = "meta.json"
NOTE_NAME = "library.json"
DB_NAME = "memory.db"
_TOKEN = re.compile(r"[A-Za-z0-9_]+")


def default_memory_dir() -> Path:
    return STATE_DIR / "video-memory" / "live"


def resolve_memory_dir(memory_dir: str | Path | None) -> Path:
    if memory_dir is None or str(memory_dir).strip() == "":
        return default_memory_dir()
    return Path(memory_dir).expanduser()


class VideoMemoryLibrary:
    """Store sampled frames and segment captions. No pose or lidar fields."""

    def __init__(
        self,
        config: VideoMemoryLibraryConfig,
        memory_dir: str | Path | None = None,
        *,
        persist: bool = True,
        captioner: CaptionFn | None = None,
        embedder: VectorEmbedder | None = None,
    ) -> None:
        self.config = config
        self.memory_dir = resolve_memory_dir(memory_dir)
        self.persist = persist
        self._captioner = captioner
        self._embedder_override = embedder
        self._embedder: VectorEmbedder | None = None
        self._vector_backend: str | None = None
        self._lock = threading.RLock()
        self._frames: list[dict[str, Any]] = []
        self._jpegs: dict[int, bytes] = {}
        self._segments: list[dict[str, Any]] = []
        self._open_ids: list[int] = []
        self._open_scores: list[float] = []
        self._group_ids: list[int] = []
        self._group_scores: list[float] = []
        self._segment_start_id: int | None = None
        self._t0: float | None = None
        self._time_offset = 0.0
        self._complete = False
        self._finished = False
        self._vectors_stale = True
        self._text_rows: list[int] = []
        self._text_vecs: NDArray[np.float32] = np.zeros((0, 1), dtype=np.float32)
        self._img_frames: list[int] = []
        self._img_vecs: NDArray[np.float32] = np.zeros((0, 1), dtype=np.float32)

    def set_captioner(self, captioner: CaptionFn | None) -> None:
        with self._lock:
            self._captioner = captioner

    def set_embedder(self, embedder: VectorEmbedder | None) -> None:
        with self._lock:
            self._embedder_override = embedder
            self._embedder = None
            self._vectors_stale = True

    def ingest_image(self, image: Image) -> int | None:
        with self._lock:
            if self._t0 is None:
                self._t0 = float(image.ts)
                if self._frames:
                    self._time_offset = float(self._frames[-1]["t"]) + self.config.frame_interval_s
            relative = self._time_offset + (float(image.ts) - self._t0)
            frame_id = len(self._frames)
            payload = jpeg_bytes(image, self.config)
            score = sharpness(image)
            record = {
                "frame_id": frame_id,
                "t": relative,
                "sharpness": score,
                "keyframe": False,
            }
            self._frames.append(record)
            if self._segment_start_id is None:
                self._segment_start_id = frame_id
            if self.persist:
                self._write_frame_locked(frame_id, payload)
            else:
                self._jpegs[frame_id] = payload
            self._group_ids.append(frame_id)
            self._group_scores.append(score)
            if len(self._group_ids) >= self.config.keyframe_group:
                self._close_keyframe_group_locked()
            self._maybe_close_segment_locked()
            self._complete = False
            self._finished = False
            return frame_id

    def finish(self) -> None:
        with self._lock:
            if self._finished and not self._group_ids and not self._open_ids:
                return
            if self._group_ids:
                self._close_keyframe_group_locked()
            if self._open_ids or (self._segment_start_id is not None and self._frames):
                self._close_segment_locked()
            self._complete = True
            self._finished = True
            self._build_vectors_locked()
            if self.persist:
                self._write_meta_locked()

    def restore(self) -> bool:
        db_path = self.memory_dir / DB_NAME
        if not db_path.is_file():
            return False
        with self._lock:
            connection = sqlite3.connect(db_path)
            try:
                frames = connection.execute(
                    "SELECT frame_id, t, sharpness, keyframe FROM frames ORDER BY frame_id"
                ).fetchall()
                segments = connection.execute(
                    "SELECT id, start_s, end_s, summary, scene, entries_json, frames_json, "
                    "keyframes_json FROM segments ORDER BY id"
                ).fetchall()
            finally:
                connection.close()
            self._frames = []
            self._jpegs = {}
            for frame_id, stamp, score, keyframe in frames:
                self._frames.append(
                    {
                        "frame_id": int(frame_id),
                        "t": float(stamp),
                        "sharpness": float(score),
                        "keyframe": bool(keyframe),
                    }
                )
            self._segments = [
                {
                    "id": int(row[0]),
                    "start_s": float(row[1]),
                    "end_s": float(row[2]),
                    "summary": str(row[3]),
                    "scene": str(row[4]),
                    "entries": json.loads(row[5]),
                    "frames": json.loads(row[6]),
                    "keyframes": json.loads(row[7]),
                }
                for row in segments
            ]
            self._t0 = None
            self._time_offset = (
                float(self._frames[-1]["t"]) + self.config.frame_interval_s if self._frames else 0.0
            )
            self._reopen_unindexed_frames_locked()
            note_path = self.memory_dir / NOTE_NAME
            indexed = self._segment_start_id is None and bool(self._frames)
            if note_path.is_file():
                note = json.loads(note_path.read_text(encoding="utf-8"))
                self._complete = bool(note.get("complete")) and indexed
            else:
                self._complete = indexed or not self._frames
            self._finished = self._complete
            loaded = load_vectors(self.memory_dir, self.config.vector_file)
            if loaded is None or not self._vectors_match_locked(loaded):
                self._vectors_stale = True
                if self._segments:
                    self._build_vectors_locked()
            else:
                self._text_vecs = loaded["text"]
                self._img_vecs = loaded["img"]
                self._text_rows = loaded["text_segments"]
                self._img_frames = loaded["img_frames"]
                self._vector_backend = loaded["backend"]
                self._vectors_stale = False
            return bool(self._frames)

    def search(self, text: str, k: int | None = None) -> list[dict[str, Any]]:
        limit = self.config.retrieve_k if k is None else k
        with self._lock:
            return self._search_locked(text, limit)

    def retrieve(self, text: str, k: int | None = None) -> dict[str, Any]:
        limit = self.config.retrieve_k if k is None else k
        with self._lock:
            if not self._segments:
                return {"segments": [], "keyword": [], "text": [], "image": [], "fused": []}
            self._ensure_vectors_locked()
            keyword = self._keyword_rank_locked(text)
            text_rank = self._text_rank_locked(text)
            image_rank = self._image_rank_locked(text)
            fused_ids = fuse_rankings(
                [keyword, text_rank, image_rank],
                self.config.rrf_offset,
                limit,
            )
            by_id = {int(segment["id"]): segment for segment in self._segments}
            return {
                "segments": [
                    self._segment_public(by_id[segment_id])
                    for segment_id in fused_ids
                    if segment_id in by_id
                ],
                "keyword": keyword[:limit],
                "text": text_rank[:limit],
                "image": image_rank[:limit],
                "fused": fused_ids,
                "backend": self._backend_name_locked(),
            }

    def segment(self, segment_id: int) -> dict[str, Any] | None:
        with self._lock:
            for item in self._segments:
                if item["id"] == segment_id:
                    return self._segment_public(item)
            return None

    def look_frames(
        self,
        frame_ids: list[int] | None = None,
        k: int | None = None,
    ) -> list[dict[str, Any]]:
        limit = self.config.look_frames_max if k is None else min(k, self.config.look_budget)
        with self._lock:
            if frame_ids is not None:
                chosen = [int(frame_id) for frame_id in frame_ids[:limit]]
            else:
                chosen = [int(frame["frame_id"]) for frame in self._frames if frame["keyframe"]][
                    :limit
                ]
            rows: list[dict[str, Any]] = []
            for frame_id in chosen:
                jpeg = self._jpeg_locked(frame_id)
                record = self._frame_record(frame_id)
                row: dict[str, Any] = {
                    "frame_id": frame_id,
                    "t": None if record is None else record["t"],
                }
                if jpeg:
                    row["image_b64"] = base64.b64encode(jpeg).decode("ascii")
                else:
                    row["error"] = "frame missing"
                rows.append(row)
            return rows

    def frame_jpeg_b64(self, frame_id: int) -> str:
        with self._lock:
            jpeg = self._jpeg_locked(int(frame_id))
            if not jpeg:
                return ""
            return base64.b64encode(jpeg).decode("ascii")

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "config": self.config.to_mapping(),
                "complete": self._complete,
                "frames": list(self._frames),
                "segments": [self._segment_public(item) for item in self._segments],
                "vectors": {
                    "backend": self._backend_name_locked(),
                    "text_rows": len(self._text_rows),
                    "image_rows": len(self._img_frames),
                    "text_model": self.config.text_model,
                    "image_model": self.config.image_model,
                },
            }

    def resident_jpeg_bytes(self) -> int:
        with self._lock:
            return sum(len(payload) for payload in self._jpegs.values())

    def _reopen_unindexed_frames_locked(self) -> None:
        covered: set[int] = set()
        for segment in self._segments:
            covered.update(int(frame_id) for frame_id in segment.get("frames") or [])
        pending = [frame for frame in self._frames if int(frame["frame_id"]) not in covered]
        self._open_ids = []
        self._open_scores = []
        self._group_ids = []
        self._group_scores = []
        self._segment_start_id = None
        if not pending:
            return
        self._segment_start_id = int(pending[0]["frame_id"])
        last_keyframe: int | None = None
        for frame in pending:
            if frame["keyframe"]:
                frame_id = int(frame["frame_id"])
                self._open_ids.append(frame_id)
                self._open_scores.append(float(frame["sharpness"]))
                last_keyframe = frame_id
        for frame in pending:
            frame_id = int(frame["frame_id"])
            if last_keyframe is not None and frame_id <= last_keyframe:
                continue
            if frame["keyframe"]:
                continue
            self._group_ids.append(frame_id)
            self._group_scores.append(float(frame["sharpness"]))

    def _close_keyframe_group_locked(self) -> None:
        chosen = self._group_ids[pick_keyframe_index(self._group_scores)]
        self._frames[chosen]["keyframe"] = True
        if self.persist:
            self._update_frame_keyframe_locked(chosen)
        self._open_ids.append(chosen)
        self._open_scores.append(self._frames[chosen]["sharpness"])
        self._group_ids = []
        self._group_scores = []

    def _maybe_close_segment_locked(self) -> None:
        if not self._frames or self._segment_start_id is None:
            return
        start_t = float(self._frames[self._segment_start_id]["t"])
        elapsed = float(self._frames[-1]["t"]) - start_t
        if (
            len(self._open_ids) >= self.config.keyframes_per_segment
            or elapsed >= self.config.segment_s
        ):
            if self._group_ids:
                self._close_keyframe_group_locked()
            if self._open_ids:
                self._close_segment_locked()

    def _close_segment_locked(self) -> None:
        if not self._frames:
            return
        start_id = 0 if self._segment_start_id is None else self._segment_start_id
        end_id = int(self._frames[-1]["frame_id"])
        keyframe_ids = list(self._open_ids)
        start_s = float(self._frames[start_id]["t"])
        end_s = float(self._frames[end_id]["t"])
        window: SegmentWindow = {
            "segment_id": len(self._segments),
            "start_s": start_s,
            "end_s": end_s,
            "keyframe_ids": keyframe_ids,
            "keyframe_times": [float(self._frames[frame_id]["t"]) for frame_id in keyframe_ids],
        }
        raw = (
            self._captioner(window)
            if self._captioner is not None
            else local_timestamp_caption(window, self.config)
        )
        caption, marks = enforce_caption(raw, self.config)
        segment = {
            "id": window["segment_id"],
            "start_s": start_s,
            "end_s": end_s,
            "summary": caption["summary"],
            "scene": caption["scene"],
            "entries": caption["entries"],
            "frames": list(range(start_id, end_id + 1)),
            "keyframes": keyframe_ids,
            "limit_marks": marks,
        }
        self._segments.append(segment)
        self._open_ids = []
        self._open_scores = []
        self._segment_start_id = None
        self._vectors_stale = True
        if self.persist:
            self._append_segment_locked(segment)

    def _ensure_embedder_locked(self) -> VectorEmbedder:
        if self._embedder is None:
            self._embedder = load_embedder(self.config, injected=self._embedder_override)
        return self._embedder

    def _backend_name_locked(self) -> str:
        if self._vector_backend is not None:
            return self._vector_backend
        if self._embedder is not None:
            return self._embedder.backend
        if self._embedder_override is not None:
            return self._embedder_override.backend
        return self.config.embed_backend

    def _vectors_match_locked(self, loaded: dict[str, Any]) -> bool:
        if str(loaded.get("text_model")) != self.config.text_model:
            return False
        if str(loaded.get("image_model")) != self.config.image_model:
            return False
        text = loaded.get("text")
        if not isinstance(text, np.ndarray) or text.ndim != 2:
            return False
        if text.shape[0] == 0:
            return True
        embedder = self._ensure_embedder_locked()
        probe = embedder.embed_texts(["probe"])
        return embedder.backend == str(loaded.get("backend")) and probe.shape[-1] == text.shape[-1]

    def _ensure_vectors_locked(self) -> None:
        if self._vectors_stale or self._text_vecs.shape[0] == 0:
            self._build_vectors_locked()
            return
        embedder = self._ensure_embedder_locked()
        if self._text_vecs.shape[-1] != embedder.embed_texts(["probe"]).shape[-1]:
            self._build_vectors_locked()

    def _build_vectors_locked(self) -> None:
        texts: list[str] = []
        text_segments: list[int] = []
        for segment in self._segments:
            texts.append(str(segment.get("summary", "")))
            text_segments.append(int(segment["id"]))
            for entry in segment.get("entries") or []:
                texts.append(
                    " ".join(
                        str(entry.get(key, "")) for key in ("name", "detail") if entry.get(key)
                    )
                )
                text_segments.append(int(segment["id"]))
        image_ids = [int(frame["frame_id"]) for frame in self._frames if frame["keyframe"]]
        images: list[bytes] = []
        kept_ids: list[int] = []
        for frame_id in image_ids:
            payload = self._jpeg_locked(frame_id)
            if payload:
                images.append(payload)
                kept_ids.append(frame_id)
        self._text_rows = text_segments
        empty = np.zeros((0, 1), dtype=np.float32)
        embedder = self._ensure_embedder_locked()
        self._text_vecs = embedder.embed_texts(texts) if texts else empty
        self._img_frames = kept_ids
        self._img_vecs = embedder.embed_images(images) if images else empty
        self._vector_backend = embedder.backend
        self._vectors_stale = False
        if self.persist:
            self._write_vectors_locked()

    def _keyword_rank_locked(self, text: str) -> list[int]:
        hits = self._search_locked(text, max(len(self._segments), 1))
        return [int(hit["id"]) for hit in hits]

    def _text_rank_locked(self, text: str) -> list[int]:
        if self._text_vecs.shape[0] == 0:
            return []
        query = self._ensure_embedder_locked().embed_texts([text])[0]
        order = rank_by_query(self._text_vecs, query)
        return first_segments(order, self._text_rows)

    def _image_rank_locked(self, text: str) -> list[int]:
        if self._img_vecs.shape[0] == 0:
            return []
        query = np.asarray(self._ensure_embedder_locked().embed_image_query(text), dtype=np.float32)
        order = rank_by_query(self._img_vecs, query)
        frame_to_segment = self._frame_segment_locked()
        mapped = [frame_to_segment.get(self._img_frames[index], -1) for index in order]
        return first_segments(list(range(len(mapped))), mapped)

    def _frame_segment_locked(self) -> dict[int, int]:
        mapping: dict[int, int] = {}
        for segment in self._segments:
            for frame_id in segment.get("frames") or []:
                mapping[int(frame_id)] = int(segment["id"])
            for frame_id in segment.get("keyframes") or []:
                mapping[int(frame_id)] = int(segment["id"])
        return mapping

    def _search_locked(self, text: str, limit: int) -> list[dict[str, Any]]:
        query = _fts_query(text)
        if not query or not self.persist or not (self.memory_dir / DB_NAME).is_file():
            return self._substring_locked(text, limit)
        connection = sqlite3.connect(self.memory_dir / DB_NAME)
        try:
            rows = connection.execute(
                "SELECT segment_id FROM docs WHERE docs MATCH ? ORDER BY rank LIMIT ?",
                (query, limit),
            ).fetchall()
        except sqlite3.OperationalError:
            return self._substring_locked(text, limit)
        finally:
            connection.close()
        hits: list[dict[str, Any]] = []
        for (segment_id,) in rows:
            item = next(
                (segment for segment in self._segments if segment["id"] == int(segment_id)), None
            )
            if item is not None:
                hits.append(self._segment_public(item))
        return hits

    def _substring_locked(self, text: str, limit: int) -> list[dict[str, Any]]:
        needle = text.strip().lower()
        if not needle:
            return []
        hits: list[dict[str, Any]] = []
        for segment in self._segments:
            blob = " ".join(
                [
                    str(segment.get("summary", "")),
                    str(segment.get("scene", "")),
                    json.dumps(segment.get("entries") or []),
                ]
            ).lower()
            if needle in blob:
                hits.append(self._segment_public(segment))
            if len(hits) >= limit:
                break
        return hits

    def _jpeg_locked(self, frame_id: int) -> bytes | None:
        payload = self._jpegs.get(frame_id)
        if payload:
            return payload
        if not self.persist:
            return None
        path = self._frame_path(frame_id)
        if not path.is_file():
            return None
        return path.read_bytes()

    def _ensure_schema_locked(self, connection: sqlite3.Connection) -> None:
        connection.execute(
            "CREATE TABLE IF NOT EXISTS frames ("
            "frame_id INTEGER PRIMARY KEY, t REAL, sharpness REAL, keyframe INTEGER)"
        )
        connection.execute(
            "CREATE TABLE IF NOT EXISTS segments ("
            "id INTEGER PRIMARY KEY, start_s REAL, end_s REAL, summary TEXT, scene TEXT, "
            "entries_json TEXT, frames_json TEXT, keyframes_json TEXT)"
        )
        connection.execute(
            "CREATE VIRTUAL TABLE IF NOT EXISTS docs USING fts5("
            f"segment_id UNINDEXED, body, tokenize='{self.config.fts_tokenize}')"
        )

    def _write_frame_locked(self, frame_id: int, payload: bytes) -> None:
        frames_dir = self.memory_dir / FRAMES_DIR
        frames_dir.mkdir(parents=True, exist_ok=True)
        self._frame_path(frame_id).write_bytes(payload)
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        connection = sqlite3.connect(self.memory_dir / DB_NAME)
        try:
            self._ensure_schema_locked(connection)
            frame = self._frames[frame_id]
            connection.execute(
                "INSERT OR REPLACE INTO frames(frame_id, t, sharpness, keyframe) VALUES (?, ?, ?, ?)",
                (
                    frame["frame_id"],
                    frame["t"],
                    frame["sharpness"],
                    1 if frame["keyframe"] else 0,
                ),
            )
            connection.commit()
        finally:
            connection.close()

    def _update_frame_keyframe_locked(self, frame_id: int) -> None:
        connection = sqlite3.connect(self.memory_dir / DB_NAME)
        try:
            self._ensure_schema_locked(connection)
            connection.execute(
                "UPDATE frames SET keyframe = 1 WHERE frame_id = ?",
                (frame_id,),
            )
            connection.commit()
        finally:
            connection.close()

    def _append_segment_locked(self, segment: dict[str, Any]) -> None:
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        connection = sqlite3.connect(self.memory_dir / DB_NAME)
        try:
            self._ensure_schema_locked(connection)
            connection.execute(
                "INSERT OR REPLACE INTO segments(id, start_s, end_s, summary, scene, "
                "entries_json, frames_json, keyframes_json) VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
                (
                    segment["id"],
                    segment["start_s"],
                    segment["end_s"],
                    segment["summary"],
                    segment["scene"],
                    json.dumps(segment["entries"]),
                    json.dumps(segment["frames"]),
                    json.dumps(segment["keyframes"]),
                ),
            )
            connection.execute("DELETE FROM docs WHERE segment_id = ?", (segment["id"],))
            body = " ".join(
                [
                    str(segment["summary"]),
                    str(segment["scene"]),
                    json.dumps(segment["entries"]),
                ]
            )
            connection.execute(
                "INSERT INTO docs(segment_id, body) VALUES (?, ?)",
                (segment["id"], body),
            )
            connection.commit()
        finally:
            connection.close()
        self._write_meta_locked()

    def _write_vectors_locked(self) -> None:
        save_vectors(
            self.memory_dir,
            self.config.vector_file,
            text=self._text_vecs,
            img=self._img_vecs,
            text_segments=self._text_rows,
            img_frames=self._img_frames,
            backend=self._backend_name_locked(),
            text_model=self.config.text_model,
            image_model=self.config.image_model,
        )

    def _write_meta_locked(self) -> None:
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        meta = {
            "n": len(self._frames),
            "duration": self._frames[-1]["t"] if self._frames else 0.0,
            "fps": self.config.fps,
            "keyframes": [frame["frame_id"] for frame in self._frames if frame["keyframe"]],
        }
        (self.memory_dir / META_NAME).write_text(json.dumps(meta, indent=1), encoding="utf-8")
        note = library_note(self.config, complete=self._complete, segments=len(self._segments))
        (self.memory_dir / NOTE_NAME).write_text(json.dumps(note, indent=1), encoding="utf-8")
        if not self._vectors_stale:
            self._write_vectors_locked()

    def _frame_path(self, frame_id: int) -> Path:
        return self.memory_dir / FRAMES_DIR / f"{frame_id:05d}.jpg"

    def _frame_record(self, frame_id: int) -> dict[str, Any] | None:
        for frame in self._frames:
            if frame["frame_id"] == frame_id:
                return frame
        return None

    def _segment_public(self, segment: dict[str, Any]) -> dict[str, Any]:
        return {
            "id": segment["id"],
            "start_s": segment["start_s"],
            "end_s": segment["end_s"],
            "summary": segment["summary"],
            "scene": segment["scene"],
            "entries": segment["entries"],
            "frames": segment["frames"],
            "keyframes": segment["keyframes"],
        }


def _fts_query(text: str) -> str:
    tokens = _TOKEN.findall(text)
    if not tokens:
        return ""
    return " OR ".join(tokens)
