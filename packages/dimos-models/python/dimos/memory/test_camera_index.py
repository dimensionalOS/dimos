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
import sys
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image
import pytest
import torch

from dimos.memory.camera_index import CameraIndex, checkpoint_id, run
from dimos.memory.camera_search import CENTER, FULL
from dimos.memory.cli.app import mem_app
from dimos.memory.type.embedding import Embedding
from dimos.memory.utils.sqlite import open_disposable_sqlite_connection
from dimos.memory.vectorstore.sqlite import SqliteVectorStore
from dimos.models.embedding.clip import CLIPModel


def picture(color: str) -> str:
    data = BytesIO()
    Image.new("RGB", (8, 16), color).save(data, format="JPEG")
    return b64encode(data.getvalue()).decode()


@pytest.fixture(autouse=True)
def keep_torch_threads():
    # run() limits them, which is meant for a process of its own.
    threads = torch.get_num_threads()
    yield
    torch.set_num_threads(threads)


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
        assert index.plan(["a"])["progress"][0][1] is False
        index.append("a", 2, batch, True)
        assert index.progress("a") == (4, True)
        assert index.plan(["a"])["progress"][0][1] is True
        assert [hit["ts"] for hit in index.ask(["a"], "Where's the chair?", 0)["hits"]] == [120]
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
        for right, others in (("one", 0), ("two", 1)):
            page = index.ask(["left", "right"], "red", 0, {"left": "one", "right": right})
            assert page["hits"][0]["others"] == others


def test_running_out_of_memory_does_not_skip_a_picture(tmp_path):
    model = Mock(spec=CLIPModel)
    with opened(tmp_path / "index.sqlite", model) as index:
        with (
            patch("dimos.memory.camera_index.PILImage.open", side_effect=MemoryError),
            pytest.raises(MemoryError),
        ):
            index.append("a", 0, [(1, picture("red"))], True)
        assert index.progress("a") == (0, False)


def test_nonfinite_timestamp_rolls_back_batch(tmp_path):
    model = Mock(spec=CLIPModel)
    model.embed.return_value = Embedding(np.eye(1, 512, dtype=np.float32)[0])
    with opened(tmp_path / "index.sqlite", model) as index:
        with pytest.raises(ValueError, match="finite"):
            index.append("a", 0, [(1, picture("red")), (float("inf"), picture("red"))], True)
        assert index.progress("a") == (0, False)
        assert index.db.execute("SELECT count(*) FROM image").fetchone() == (0,)


@pytest.fixture
def worker(tmp_path, monkeypatch, capsys):
    def send(folder=None, **body):
        monkeypatch.setattr("sys.stdin", StringIO(json.dumps(body)))
        run(tmp_path / "index.sqlite", folder)
        return json.loads(capsys.readouterr().out)

    return send


def test_reopen_before_first_checkpoint(tmp_path, worker):
    path = tmp_path / "index.sqlite"
    with closing(sqlite3.connect(path)) as reader:
        reader.execute("PRAGMA journal_mode=WAL")
        reader.execute("BEGIN")
        reader.execute("SELECT * FROM sqlite_master").fetchall()  # keep the schema in the WAL
        with opened(path, Mock(spec=CLIPModel)) as index:
            index.append("a", 0, [(1, "")], True)
            with patch("dimos.memory.camera_index.cached_clip", return_value=None):
                assert worker(plan=["a"])["progress"] == [[1, True]]


def test_interrupted_schema_can_retry(tmp_path, worker):
    def interrupt(op, name, *_):
        if op == sqlite3.SQLITE_CREATE_TABLE and name == "frame":
            return sqlite3.SQLITE_DENY
        return sqlite3.SQLITE_OK

    path = tmp_path / "index.sqlite"
    cleanup, db = open_disposable_sqlite_connection(path)
    with cleanup, SqliteVectorStore(conn=db) as vectors:
        db.set_authorizer(interrupt)
        with pytest.raises(sqlite3.DatabaseError, match="not authorized"):
            CameraIndex(db, vectors, Mock(spec=CLIPModel))
        assert db.execute("SELECT name FROM sqlite_master").fetchall() == []
    assert worker(tmp_path, plan=["a"])["progress"] == [[0, False]]


def test_worker_rejects_another_checkpoint(tmp_path, worker):
    weights = tmp_path / "model.safetensors"
    weights.write_bytes(b"first")
    batch = dict(key="a", offset=0, frames=[[1, picture("red")]], complete=True)
    with (
        patch("dimos.memory.camera_index.cached_clip", return_value=None),
        patch("dimos.memory.camera_index.CLIPModel") as model,
    ):
        vector = Embedding(np.eye(1, 512, dtype=np.float32)[0])
        model.return_value.embed.side_effect = [RuntimeError("interrupted"), vector, vector]
        assert worker(**batch)["error"] == "interrupted"
        assert worker(tmp_path, **batch) == {}
        assert worker(tmp_path, plan=["a"])["progress"] == [[1, True]]
        assert "model" in worker(plan=["a"])["error"]
        assert "model" in worker(keys=["a"], question="red", offset=0)["error"]
        assert "model" in worker(**dict(batch, key="b"))["error"]
        other = tmp_path / "other"
        other.mkdir()
        assert "model" in worker(other, plan=["a"])["error"]
        weights.write_bytes(b"other")
        assert "model" in worker(tmp_path, plan=["a"])["error"]
        with closing(sqlite3.connect(tmp_path / "index.sqlite")) as db:
            db.execute("DROP TABLE checkpoint")  # old indexes did not record the model
        assert "model" in worker(plan=["a"])["error"]


def test_first_download_pins_the_cached_revision(tmp_path, worker):
    snapshot = tmp_path / "revision"
    with (
        patch("dimos.memory.camera_index.cached_clip") as cache,
        patch("dimos.memory.camera_index.CLIPModel"),
    ):
        cache.side_effect = [None, snapshot, snapshot, None, tmp_path / "new"]
        assert worker(key="a", offset=0, frames=[], complete=True) == {}
        for cached in (True, False):
            reply = worker(plan=["a"])
            assert reply["cached"] is cached and reply["progress"] == [[0, True]]
        assert "model" in worker(plan=["a"])["error"]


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
        for file_index, path in enumerate(keys):
            index.db.execute("INSERT INTO source VALUES (?,50,1)", (path,))
            for ordinal in range(50) if file_index == 0 else [49 + file_index]:
                index.db.execute(
                    "INSERT INTO frame VALUES (?,?,?,?)", (path, ordinal, ordinal * 3, ordinal + 1)
                )
                for stream in (CENTER, FULL):
                    index.vectors.put(stream, ordinal + 1, Embedding(first[ordinal]))
        pages = [index.ask(keys, "desk", offset) for offset in (0, 24, 48)]
        assert [len(page["hits"]) for page in pages] == [24, 24, 2]
        assert [page["more"] for page in pages] == [True, True, False]
        assert len({hit["ts"] for page in pages for hit in page["hits"]}) == 50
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
        "tokenizer_config.json",
        "vocab.json",
        "merges.txt",
        "model.safetensors",
    ):
        (tmp_path / part).touch()
    assert camera_index.cached_clip() == tmp_path


def test_a_moved_checkpoint_keeps_its_id(tmp_path: Path) -> None:
    first, moved = tmp_path / "first", tmp_path / "moved"
    first.mkdir()
    (first / "model.safetensors").write_bytes(b"weights")
    (first / "config.json").write_text("{}")
    before = checkpoint_id(first, None)

    first.rename(moved)
    assert checkpoint_id(moved, None) == before

    (moved / "model.safetensors").write_bytes(b"other weights")
    assert checkpoint_id(moved, None) != before


def test_a_match_near_the_edge_of_a_picture_counts(tmp_path):
    query, other, third = np.eye(3, 512, dtype=np.float32)
    model = Mock(spec=CLIPModel)
    model.embed_text.return_value = Embedding(query)
    # The center crop misses the first match. The second one is weaker, but in the center.
    views = [(other, query), (0.6 * query + 0.8 * third, third)]
    with opened(tmp_path / "index.sqlite", model) as index:
        index.db.execute("INSERT INTO source VALUES ('a',2,1)")
        for ordinal, (center, full) in enumerate(views):
            index.db.execute(
                "INSERT INTO frame VALUES ('a',?,?,?)", (ordinal, ordinal * 3, ordinal + 1)
            )
            index.vectors.put(CENTER, ordinal + 1, Embedding(center))
            index.vectors.put(FULL, ordinal + 1, Embedding(full))
        assert [hit["ts"] for hit in index.ask(["a"], "desk", 0)["hits"]] == [0, 3]


def test_command_answers_one_request_per_line(tmp_path, monkeypatch, capsys):
    command = ["ask", "--index", str(tmp_path / "index.sqlite")]
    monkeypatch.delenv("DIMOS_CLIP_DIR", raising=False)
    monkeypatch.setattr("sys.excepthook", sys.excepthook)  # Typer replaces it, so put it back.
    monkeypatch.setattr("sys.stdin", StringIO('{"plan": ["a"]}\n{}\n'))
    with (
        patch("dimos.memory.camera_index.cached_clip", return_value=None),
        patch("dimos.memory.camera_index.CLIPModel"),
    ):
        mem_app([*command, "--stdio"], standalone_mode=False)
    replies = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert replies[0] == {"cached": False, "progress": [[0, False]], "empty": []}
    assert "error" in replies[1]
    with pytest.raises(SystemExit, match="2"):
        mem_app(command)
