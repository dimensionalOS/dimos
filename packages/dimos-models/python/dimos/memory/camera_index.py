# Copyright 2025-2026 Dimensional Inc.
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

"""Recordings supplies Replay frames. Each batch and its resume point commit together."""

from __future__ import annotations

from base64 import b64decode
from contextlib import ExitStack, closing
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
import sqlite3
import sys
from typing import Any

from huggingface_hub import try_to_load_from_cache
import numpy as np
from PIL import Image as PILImage
import torch

from dimos.memory.camera_search import CENTER, FULL, Search
from dimos.memory.embed import EmbedImages
from dimos.memory.type.observation import EmbeddedObservation, Observation
from dimos.memory.utils.sqlite import open_disposable_sqlite_connection
from dimos.memory.vectorstore.sqlite import SqliteVectorStore
from dimos.models.embedding.clip import CLIPModel
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

MODEL = "openai/clip-vit-base-patch32"


class CameraIndex:
    def __init__(
        self,
        db: sqlite3.Connection,
        vectors: SqliteVectorStore,
        model: CLIPModel,
        model_id: str = MODEL,
    ):
        self.db = db
        self.vectors = vectors
        self.model = model
        self.model_id = model_id
        self.search: Search | None = None
        # Commit the whole schema before the first batch, even if that batch rolls back.
        with db:
            db.executescript("""
                BEGIN IMMEDIATE;
                CREATE TABLE IF NOT EXISTS source(path TEXT PRIMARY KEY, cursor INTEGER, complete INTEGER);
                CREATE TABLE IF NOT EXISTS image(id INTEGER PRIMARY KEY, digest BLOB UNIQUE);
                CREATE TABLE IF NOT EXISTS frame(
                    path TEXT, ordinal INTEGER, ts REAL, image INTEGER,
                    PRIMARY KEY(path,ordinal)) WITHOUT ROWID;
                CREATE TABLE IF NOT EXISTS checkpoint(model TEXT);
            """)
            for stream in (CENTER, FULL):
                vectors._ensure_table(stream, 512)

    def check_model(self, *, bind: bool = False, planning: bool = False) -> None:
        saved = self.db.execute("SELECT model FROM checkpoint").fetchone()
        if saved == (self.model_id,):
            return
        # With an evicted cache, ask for download consent before checking the revision.
        if planning and self.model_id == MODEL and saved and saved[0].startswith(MODEL + "@"):
            return
        if saved or self.db.execute("SELECT 1 FROM image LIMIT 1").fetchone():
            raise ValueError("Unknown or different CLIP model. Choose a new camera index.")
        if bind:
            self.db.execute("INSERT INTO checkpoint VALUES (?)", (self.model_id,))

    def progress(self, key: str) -> tuple[int, bool]:
        row = self.db.execute("SELECT cursor,complete FROM source WHERE path=?", (key,)).fetchone()
        return (row[0], bool(row[1])) if row else (0, False)

    def plan(self, keys: list[str]) -> dict[str, Any]:
        self.check_model(planning=True)
        progress = [self.progress(key) for key in keys]
        empty = [
            key
            for key, (_, complete) in zip(keys, progress, strict=True)
            if complete
            and not self.db.execute("SELECT 1 FROM frame WHERE path=? LIMIT 1", (key,)).fetchone()
        ]
        return dict(progress=progress, empty=empty)

    def append(
        self, key: str, offset: int, frames: list[tuple[float, str]], complete: bool
    ) -> None:
        self.search = None
        with self.db as db:
            db.execute("BEGIN IMMEDIATE")
            self.check_model(bind=True)
            if self.progress(key) != (offset, False):
                raise ValueError("Recording changed. Refresh the search.")
            pending: list[Observation[Image]] = []
            rows = []
            for ordinal, (ts, encoded) in enumerate(frames, offset):
                if not math.isfinite(ts):
                    raise ValueError("Expected a finite frame timestamp")
                if not encoded:
                    continue
                data = b64decode(encoded, validate=True)
                digest = sha256(data).digest()
                row = db.execute("SELECT id FROM image WHERE digest=?", (digest,)).fetchone()
                if row:
                    image_id = row[0]
                else:
                    try:
                        with PILImage.open(BytesIO(data)) as picture:
                            pixels = np.asarray(picture.convert("RGB"))
                    except MemoryError:
                        raise  # The picture is fine. Take the batch back and let it be retried.
                    except Exception:
                        # Pillow can also raise SyntaxError while reading a later PNG chunk.
                        continue
                    image = Image.from_numpy(pixels, ImageFormat.RGB, ts=ts)
                    image_id = db.execute(
                        "INSERT INTO image(digest) VALUES (?)", (digest,)
                    ).lastrowid
                    if image_id is None:
                        raise RuntimeError("Missing image rowid")
                    pending.append(Observation(id=image_id, ts=ts, _data=image))
                rows.append((key, ordinal, ts, image_id))
            # Keep the standard CLIP input and the full field of view for objects near the edges.
            for name in (CENTER, FULL):
                inputs = (
                    pending
                    if name == CENTER
                    else [obs.derive(data=obs.data.resize(224, 224)) for obs in pending]
                )
                embedded = EmbedImages(self.model, batch_size=32)(iter(inputs))
                for obs, result in zip(pending, embedded, strict=True):
                    if not isinstance(result, EmbeddedObservation) or result.embedding is None:
                        raise RuntimeError("Missing camera embedding")
                    self.vectors.put(name, obs.id, result.embedding)
            db.executemany("INSERT INTO frame(path,ordinal,ts,image) VALUES (?,?,?,?)", rows)
            db.execute(
                "INSERT OR REPLACE INTO source VALUES (?,?,?)",
                (key, offset + len(frames), complete),
            )

    def ask(
        self, keys: list[str], question: str, offset: int, recordings: dict[str, str] | None = None
    ) -> dict[str, Any]:
        self.check_model()
        cached = self.search
        if cached is None or (cached.keys, cached.recordings) != (keys, recordings):
            cached = self.search = Search(self, keys, recordings)
        return cached.ask(question, offset)


def cached_clip() -> Path | None:
    """Pin a complete local snapshot so even a metadata request is unnecessary."""
    for file in ("model.safetensors", "pytorch_model.bin"):
        path = try_to_load_from_cache(MODEL, file)
        if isinstance(path, str):
            folder = Path(path).parent
            required = (
                "config.json",
                "preprocessor_config.json",
                "tokenizer_config.json",
                "vocab.json",
                "merges.txt",
            )
            if all((folder / part).is_file() for part in required):
                return folder
    return None


def checkpoint_id(folder: Path | None, snapshot: Path | None) -> str:
    """A local checkpoint can be replaced in place, including its processor."""
    if folder is None:
        return f"{MODEL}@{snapshot.name}" if snapshot else MODEL
    digest = sha256()
    for path in sorted(folder.iterdir()):
        if path.suffix in {".safetensors", ".bin", ".json", ".txt"} and path.is_file():
            digest.update(path.name.encode())
            with path.open("rb") as handle:
                while chunk := handle.read(1024 * 1024):
                    digest.update(chunk)
    return digest.hexdigest()


def run(index: Path, model_dir: Path | None) -> None:
    if index.suffix != ".sqlite" or index.is_symlink():
        raise ValueError("Choose a separate .sqlite index")
    if index.exists() and index.stat().st_size:
        with closing(sqlite3.connect(index.resolve().as_uri() + "?mode=ro", uri=True)) as check:
            names = {row[0] for row in check.execute("SELECT name FROM sqlite_master")}
            # A worker interrupted after switching to WAL can leave just the header.
            empty_wal = not names and check.execute("PRAGMA journal_mode").fetchone() == ("wal",)
            if "_streams" in names or (not empty_wal and not {"source", "image", "frame"} <= names):
                raise ValueError("Refusing to write to a file that is not a camera index")
    torch.set_num_threads(2)
    local = model_dir or cached_clip()
    cleanup, db = open_disposable_sqlite_connection(index)
    with cleanup, SqliteVectorStore(conn=db) as vectors, ExitStack() as stack:
        model = CLIPModel(model_name=str(local) if local else MODEL)
        store = CameraIndex(db, vectors, model, checkpoint_id(model_dir, local))
        ready = False
        for line in sys.stdin:
            try:
                request = json.loads(line)
                result: dict[str, Any] = {}
                if "plan" in request:
                    result = dict(
                        cached=local is not None or ready,
                        **store.plan(request["plan"]),
                    )
                else:
                    if not ready:
                        stack.enter_context(store.model)
                        if local is None:
                            store.model_id = checkpoint_id(None, cached_clip())
                        ready = True
                    if "frames" in request:
                        store.append(**request)
                    else:
                        result = store.ask(**request)
            except Exception as exc:
                result = {
                    "error": str(exc) or type(exc).__name__,
                    "modelReady": ready and not isinstance(exc, sqlite3.Error),
                }
            print(json.dumps(result, allow_nan=False), flush=True)
