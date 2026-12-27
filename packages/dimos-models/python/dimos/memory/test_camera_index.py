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

from base64 import b64encode
from contextlib import closing, contextmanager
from io import BytesIO, StringIO
import json
from pathlib import Path
import sqlite3
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image
import pytest

from dimos.memory.camera_index import CameraIndex, run
from dimos.memory.camera_search import CENTER, FULL
from dimos.memory.type.embedding import Embedding
from dimos.memory.utils.sqlite import open_disposable_sqlite_connection
from dimos.memory.vectorstore.sqlite import SqliteVectorStore
from dimos.models.embedding.clip import CLIPModel


def picture(color: str) -> str:
    data = BytesIO()
    Image.new("RGB", (8, 16), color).save(data, format="JPEG")
    return b64encode(data.getvalue()).decode()


@contextmanager
def opened(path: Path, model: CLIPModel):
    cleanup, db = open_disposable_sqlite_connection(path)
    with cleanup, SqliteVectorStore(conn=db) as vectors:
        yield CameraIndex(db, vectors, model)


def test_resume_after_partial_embedding(tmp_path):
    sidecar = tmp_path / "ask.sqlite"
    match = Embedding(np.eye(1, 512, dtype=np.float32)[0])
    model = Mock(spec=CLIPModel)
    model.embed.side_effect = [match, match, match, RuntimeError("interrupted"), match, match]
    model.embed_text.return_value = match
    batch = [(110, "AAAA"), (120, picture("blue"))]
    with opened(sidecar, model) as index:
        assert index.progress("a") == (0, False)
        index.append("a", 0, [(90, picture("red")), (100, picture("red"))], False)
        with pytest.raises(RuntimeError, match="interrupted"):
            index.append("a", 2, batch, True)
        with pytest.raises(ValueError, match="No readable"):
            index.ask(["a"], "red chair", 0)
    with opened(sidecar, model) as index:
        assert index.progress("a") == (2, False)
        index.append("a", 2, batch, True)
        assert index.progress("a") == (4, True)
        assert [h["ts"] for h in index.ask(["a"], "Where's the chair?", 0)["hits"]] == [120]
        model.embed_text.assert_called_once_with("Where's the chair?")
        with pytest.raises(ValueError, match="changed"):
            index.append("a", 2, batch, True)


def test_interior_png_damage_skips_one_sample(tmp_path):
    # Keep a valid PNG header and corrupt the second IDAT inside the stream.
    buf = BytesIO()
    Image.new("RGB", (256, 256), "red").save(buf, format="PNG", compress_level=0)
    png = buf.getvalue()
    chunk = png.index(b"IDAT", png.index(b"IDAT") + 4)
    damaged = png[:chunk] + bytes(512) + png[chunk + 512 :]
    with Image.open(BytesIO(damaged)) as image, pytest.raises(SyntaxError):
        image.convert("RGB")

    model = Mock(spec=CLIPModel)
    model.embed.return_value = Embedding(np.eye(1, 512, dtype=np.float32)[0])
    with opened(tmp_path / "index.sqlite", model) as index:
        bad = b64encode(damaged).decode()
        index.append("mixed", 0, [(10, picture("red")), (11, bad), (12, picture("red"))], True)
        assert index.progress("mixed") == (3, True)
        assert index.db.execute("SELECT ordinal,ts FROM frame ORDER BY ordinal").fetchall() == [
            (0, 10),
            (2, 12),
        ]


def test_first_batch_rollback_can_retry_in_same_worker(tmp_path):
    vector = Embedding(np.eye(1, 512, dtype=np.float32)[0])
    model = Mock(spec=CLIPModel)
    model.embed.side_effect = [vector, RuntimeError("full"), vector, vector]
    with opened(tmp_path / "index.sqlite", model) as index:
        frames = [(20, picture("red"))]
        with pytest.raises(RuntimeError, match="full"):
            index.append("left", 0, frames, True)
        index.append("left", 0, frames, True)
        index.append("right", 0, frames, True)
        index.append("depth", 0, [(30, ""), (31, "AAAA")], True)
        assert index.plan(["left", "right", "depth"])["empty"] == ["depth"]
        model.embed_text.return_value = vector
        page = index.ask(["left", "right"], "red", 0, {"left": "one", "right": "one"})
        assert page["hits"][0]["others"] == 0


def test_full_index_is_a_worker_error(tmp_path, monkeypatch, capsys):
    def full_index(self, frames):
        # Force SQLITE_FULL on this connection without filling the disk.
        self.db.execute("PRAGMA max_page_count=1")
        self.db.execute("INSERT INTO image(digest) VALUES (zeroblob(65536))")

    monkeypatch.setattr(CameraIndex, "append", full_index)
    monkeypatch.setattr("sys.stdin", StringIO('{"frames": []}'))
    with patch("dimos.memory.camera_index.CLIPModel"):
        run(tmp_path / "index.sqlite", tmp_path)
    reply = json.loads(capsys.readouterr().out)
    assert reply["error"] == "database or disk is full"
    assert reply["modelReady"] is False


def test_refuse_recording_as_index(tmp_path):
    other = tmp_path / "recording.sqlite"
    with closing(sqlite3.connect(other)) as db:
        db.execute("CREATE TABLE _streams(name)")
    before = other.read_bytes()
    with pytest.raises(ValueError, match="not a camera index"):
        run(other, None)
    assert other.read_bytes() == before


def test_latest_view_pagination_and_removal(tmp_path):
    model = Mock(spec=CLIPModel)
    first = np.eye(52, 512, dtype=np.float32)
    first[50] = first[0]
    first[51] = first[0] * 0.99 + first[51] * 0.1
    model.embed_text.return_value = Embedding(first[0])
    with opened(tmp_path / "index.sqlite", model) as index:
        keys = ["a", "b", "c"]
        for f, path in enumerate(keys):
            index.db.execute("INSERT INTO source VALUES (?,50,1)", (path,))
            for i in range(50) if f == 0 else [49 + f]:
                index.db.execute("INSERT INTO frame VALUES (?,?,?,?)", (str(path), i, i * 3, i + 1))
                for stream in (CENTER, FULL):
                    index.vectors.put(stream, i + 1, Embedding(first[i]))
        pages = [index.ask(keys, "desk", offset) for offset in (0, 24, 48)]
        assert [len(p["hits"]) for p in pages] == [24, 24, 2]
        assert [p["more"] for p in pages] == [True, True, False]
        assert len({h["ts"] for page in pages for h in page["hits"]}) == 50
        assert pages[0]["hits"][0] == dict(key="c", ts=153, others=2)
        assert index.ask(["a", "b"], "desk", 0)["hits"][0] == dict(key="b", ts=150, others=1)
        with pytest.raises(ValueError, match="No readable"):
            index.ask([], "desk", 0)


def test_incomplete_clip_cache_needs_consent(monkeypatch, tmp_path):
    from dimos.memory import camera_index

    monkeypatch.setattr(
        camera_index, "try_to_load_from_cache", lambda name, file: str(tmp_path / file)
    )
    assert camera_index.cached_clip() is None
    for part in (
        "config.json",
        "preprocessor_config.json",
        "vocab.json",
        "merges.txt",
        "model.safetensors",
    ):
        (tmp_path / part).touch()
    assert camera_index.cached_clip() == tmp_path
