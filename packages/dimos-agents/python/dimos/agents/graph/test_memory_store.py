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

from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pytest

from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.memory_store import load_memory, save_memory
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder
from dimos.agents.graph.modules.skills import GraphSkillContainer
from dimos.agents.graph.observation import GraphDetection, GraphObservation
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _color(ts: float) -> Image:
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    rgb[:, :] = (10, 20, 30)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def _oven_observation(frame_id: int) -> GraphObservation:
    return GraphObservation(
        frame_id=frame_id,
        t=float(frame_id),
        color=_color(float(frame_id)),
        detections=[
            GraphDetection(
                label="oven",
                object_id=0,
                center=[1.0, 2.0, 0.5],
                bbox=(1, 1, 4, 4),
            )
        ],
    )


@pytest.fixture
def builder(tmp_path: Path) -> Iterator[LiveGraphBuilder]:
    module = LiveGraphBuilder(persist=True, memory_dir=str(tmp_path), segment=False, enrich=False)
    yield module
    module.stop()


@pytest.fixture
def restarted(tmp_path: Path) -> Iterator[LiveGraphBuilder]:
    module = LiveGraphBuilder(persist=True, memory_dir=str(tmp_path), segment=False, enrich=False)
    yield module
    module.stop()


@pytest.fixture
def skills(restarted: LiveGraphBuilder) -> Iterator[GraphSkillContainer]:
    module = GraphSkillContainer()
    module._graph = restarted
    yield module
    module.stop()


def test_persist_reload_keeps_search_and_jpeg(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    hits = restored.search("oven")
    assert hits[0]["id"] == 0
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]
    assert restored.snapshot()["frames"][0]["object_regions"]["0"] == [1, 1, 4, 4]


def test_reload_advances_frame_id_when_jpeg_is_missing(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(3))
    save_memory(index, tmp_path)
    (tmp_path / "frames" / "3.jpg").unlink()

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.next_frame_id() == 4
    assert restored.look_frames(oid=0, k=1)[0]["error"] == "no RGB stored for this frame"


def test_unchanged_jpeg_is_not_rewritten(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    writes: list[str] = []
    original = Path.write_bytes

    def _write(self: Path, data: bytes) -> int:
        writes.append(self.name)
        return original(self, data)

    monkeypatch.setattr(Path, "write_bytes", _write)
    save_memory(index, tmp_path)
    assert writes == []


def test_save_writes_index_before_deleting_stale_jpeg(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    index.ingest_observation(_oven_observation(1))
    order: list[str] = []
    original_replace = Path.replace
    original_unlink = Path.unlink

    def _replace(self: Path, target: Path) -> Path:
        order.append(f"replace:{Path(target).name}")
        return original_replace(self, target)

    def _unlink(self: Path, missing_ok: bool = False) -> None:
        order.append(f"unlink:{self.name}")
        original_unlink(self, missing_ok=missing_ok)

    monkeypatch.setattr(Path, "replace", _replace)
    monkeypatch.setattr(Path, "unlink", _unlink)
    save_memory(index, tmp_path)
    assert "replace:1.jpg" in order
    assert "replace:retrieval_index.json" in order
    assert "unlink:0.jpg" in order
    assert order.index("replace:1.jpg") < order.index("replace:retrieval_index.json")
    assert order.index("replace:retrieval_index.json") < order.index("unlink:0.jpg")


def test_stop_before_restore_keeps_existing_bank_and_jpegs(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    jpeg_path = tmp_path / "frames" / "0.jpg"
    before_index = (tmp_path / "retrieval_index.json").read_text(encoding="utf-8")
    before_jpeg = jpeg_path.read_bytes()

    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    builder.stop()

    assert (tmp_path / "retrieval_index.json").read_text(encoding="utf-8") == before_index
    assert jpeg_path.read_bytes() == before_jpeg
    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.search("oven")[0]["id"] == 0
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]


def test_stop_after_restore_still_saves_the_bank(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)

    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    try:
        assert builder.restore_memory() is True
        builder.ingest_observation(_oven_observation(1))
    finally:
        builder.stop()

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 2
    assert (tmp_path / "frames" / "0.jpg").is_file()
    assert (tmp_path / "frames" / "1.jpg").is_file()


def test_builder_reload_keeps_updating_and_skills_read_disk(
    tmp_path: Path,
    builder: LiveGraphBuilder,
    restarted: LiveGraphBuilder,
    skills: GraphSkillContainer,
) -> None:
    builder.ingest_observation(_oven_observation(0))
    builder.stop()
    assert restarted.restore_memory() is True
    restarted.ingest_observation(_oven_observation(1))

    hits = skills.search("oven")
    assert '"id": 0' in hits
    described = skills.describe(0)
    assert "oven" in described
    snapshot = restarted.index_snapshot()
    assert '"frame_id": 1' in snapshot
    builder.stop()
    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 2
    assert restored.frame_jpeg_b64(1)


def test_stop_retries_the_final_save_after_a_disk_error(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    builder.ingest_observation(_oven_observation(0))
    builder.ingest_observation(_oven_observation(1))
    calls = {"n": 0}
    original = save_memory

    def _save(index: GraphIndex, directory: Path) -> Path:
        calls["n"] += 1
        if calls["n"] == 1:
            raise OSError("disk full")
        return original(index, directory)

    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.save_memory", _save)
    with pytest.raises(OSError, match="disk full"):
        builder.stop()
    builder.stop()
    assert calls["n"] == 2
    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 2


def test_missing_index_keeps_existing_jpegs(tmp_path: Path) -> None:
    frames = tmp_path / "frames"
    frames.mkdir()
    (frames / "0.jpg").write_bytes(b"jpeg-0")
    (frames / "1.jpg").write_bytes(b"jpeg-1")

    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    try:
        assert builder.restore_memory() is False
        builder.ingest_observation(_oven_observation(builder._frame_id))
    finally:
        builder.stop()

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 1
    assert restored.snapshot()["frames"][0]["frame_id"] == 2
    assert (frames / "2.jpg").is_file()
    assert (frames / "0.jpg").read_bytes() == b"jpeg-0"
    assert (frames / "1.jpg").read_bytes() == b"jpeg-1"
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]
    assert restored.frame_jpeg_b64(0) == ""


def test_unreadable_jpeg_still_loads_and_allows_later_persist(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    jpeg_path = tmp_path / "frames" / "0.jpg"
    original_read = Path.read_bytes

    def _read(self: Path) -> bytes:
        if self == jpeg_path:
            raise OSError("unreadable jpeg")
        return original_read(self)

    monkeypatch.setattr(Path, "read_bytes", _read)
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    try:
        assert builder.restore_memory() is True
        builder.ingest_observation(_oven_observation(1))
    finally:
        builder.stop()

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 2
    assert (tmp_path / "frames" / "1.jpg").is_file()


def test_load_ignores_jpeg_for_a_frame_missing_from_the_index(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    (tmp_path / "frames" / "9.jpg").write_bytes(b"leftover-jpeg")

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.look_frames(frame_ids=[9], k=1)[0]["error"] == "unknown frame_id 9"
    assert restored.frame_jpeg_b64(9) == ""
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]


def test_incomplete_index_keeps_existing_jpegs(tmp_path: Path) -> None:
    frames = tmp_path / "frames"
    frames.mkdir()
    (frames / "0.jpg").write_bytes(b"jpeg-0")
    (frames / "1.jpg").write_bytes(b"jpeg-1")
    (tmp_path / "retrieval_index.json").write_text("{}", encoding="utf-8")

    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    try:
        assert builder.restore_memory() is False
    finally:
        builder.stop()

    assert (frames / "0.jpg").is_file()
    assert (frames / "1.jpg").is_file()
    assert (tmp_path / "retrieval_index.json").read_text(encoding="utf-8") == "{}"


def test_failed_jpeg_write_does_not_publish_a_new_index(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    before = (tmp_path / "retrieval_index.json").read_text(encoding="utf-8")
    index.ingest_observation(_oven_observation(1))

    def _write(self: Path, data: bytes) -> int:
        del data
        raise OSError("disk full")

    monkeypatch.setattr(Path, "write_bytes", _write)
    with pytest.raises(OSError, match="disk full"):
        save_memory(index, tmp_path)
    assert (tmp_path / "retrieval_index.json").read_text(encoding="utf-8") == before
    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 1
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]


def test_failed_jpeg_delete_is_retried_on_the_next_save(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex(max_frames=1)
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)
    index.ingest_observation(_oven_observation(1))
    original_unlink = Path.unlink
    calls = {"n": 0}

    def _unlink(self: Path, missing_ok: bool = False) -> None:
        if self.name == "0.jpg":
            calls["n"] += 1
            if calls["n"] == 1:
                raise OSError("busy")
        original_unlink(self, missing_ok=missing_ok)

    monkeypatch.setattr(Path, "unlink", _unlink)
    save_memory(index, tmp_path)
    assert (tmp_path / "frames" / "0.jpg").is_file()
    save_memory(index, tmp_path)
    assert (tmp_path / "frames" / "0.jpg").is_file() is False
    assert (tmp_path / "frames" / "1.jpg").is_file()
