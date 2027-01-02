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

import base64
from collections.abc import Sequence
from io import BytesIO
from pathlib import Path
import sys
from types import ModuleType

import numpy as np
from numpy.typing import NDArray
from PIL import Image as PILImage
import pytest

from dimos.agents.video_memory.captions import SegmentWindow, captioner_from_model
from dimos.agents.video_memory.config import VideoMemoryLibraryConfig
from dimos.agents.video_memory.embed import HashEmbedder, LocalModelEmbedder, load_embedder
from dimos.agents.video_memory.library import VideoMemoryLibrary
from dimos.agents.video_memory.lookup import retrieve_for_question
from dimos.agents.video_memory.vectors import fuse_rankings
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


class FakeEmbedder:
    backend = "fake"

    def __init__(self) -> None:
        self._dim = 4

    def embed_texts(self, texts: Sequence[str]) -> NDArray[np.float32]:
        return np.stack([self._text_vec(text) for text in texts], axis=0)

    def embed_images(self, images: Sequence[bytes]) -> NDArray[np.float32]:
        return np.stack([self._image_vec(payload) for payload in images], axis=0)

    def embed_image_query(self, text: str) -> NDArray[np.float32]:
        return self._text_vec(text)

    def _text_vec(self, text: str) -> NDArray[np.float32]:
        blob = text.lower()
        vec = np.zeros(self._dim, dtype=np.float32)
        if "mug" in blob or "cup" in blob:
            vec[0] = 1.0
        elif "chair" in blob or "seat" in blob:
            vec[1] = 1.0
        else:
            vec[2] = 1.0
        return vec

    def _image_vec(self, payload: bytes) -> NDArray[np.float32]:
        rgb = np.asarray(PILImage.open(BytesIO(payload)).convert("RGB"), dtype=np.float32)
        vec = np.zeros(self._dim, dtype=np.float32)
        if float(rgb[..., 0].mean()) >= float(rgb[..., 2].mean()):
            vec[0] = 1.0
        else:
            vec[1] = 1.0
        return vec


class _FakeCaptionModel:
    def describe(
        self,
        window: SegmentWindow,
        jpeg_frames: list[bytes],
        prompt: str,
    ) -> dict[str, object]:
        assert jpeg_frames
        assert "segment" in prompt
        start_s = window["start_s"]
        name = "crimson cup" if start_s < 1.0 else "navy seat"
        return {
            "summary": name,
            "scene": "kitchen",
            "entries": [{"kind": "object", "name": name, "detail": "visible", "times": [start_s]}],
        }


def _color_image(ts: float, rgb: tuple[int, int, int]) -> Image:
    array = np.zeros((12, 16, 3), dtype=np.uint8)
    array[:, :] = rgb
    return Image.from_numpy(array, format=ImageFormat.RGB, ts=ts)


def _color_caption(window: SegmentWindow) -> dict[str, object]:
    start_s = window["start_s"]
    name = "crimson cup" if start_s < 1.0 else "navy seat"
    return {
        "summary": name,
        "scene": "kitchen",
        "entries": [{"kind": "object", "name": name, "detail": "visible", "times": [start_s]}],
    }


def test_hash_embedder_is_normalized_and_deterministic() -> None:
    config = VideoMemoryLibraryConfig(hash_dim=16, embed_backend="hash")
    embedder = HashEmbedder(config)
    first = embedder.embed_texts(["red mug"])
    second = embedder.embed_texts(["red mug"])
    assert first.shape == (1, 16)
    np.testing.assert_allclose(first, second)
    np.testing.assert_allclose(np.linalg.norm(first[0]), 1.0, atol=1e-5)


def test_auto_backend_falls_back_when_local_models_are_missing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def missing(_config: VideoMemoryLibraryConfig) -> None:
        raise OSError("local model files are missing")

    monkeypatch.setattr(
        "dimos.agents.video_memory.embed.LocalModelEmbedder",
        missing,
    )
    config = VideoMemoryLibraryConfig(
        text_model="missing-local/text-encoder",
        image_model="missing-local/image-encoder",
        embed_backend="auto",
    )
    embedder = load_embedder(config)
    assert embedder.backend == "hash"


def test_local_backend_does_not_download_missing_models(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pytest.importorskip("torch")
    seen: list[bool] = []

    class _Loaded:
        def eval(self) -> "_Loaded":
            return self

    class _Factory:
        result: object = object()

        @staticmethod
        def from_pretrained(*_args: object, **kwargs: object) -> object:
            seen.append(bool(kwargs.get("local_files_only")))
            return _Factory.result

    fake = ModuleType("transformers")
    fake.AutoTokenizer = _Factory
    fake.AutoModel = _Factory
    fake.AutoProcessor = _Factory
    monkeypatch.setitem(sys.modules, "transformers", fake)
    _Factory.result = _Loaded()
    config = VideoMemoryLibraryConfig(
        text_model="missing-local/text-encoder",
        image_model="missing-local/image-encoder",
        embed_backend="local",
    )
    LocalModelEmbedder(config)
    assert seen == [True, True, True, True]


def test_rrf_uses_the_configured_offset() -> None:
    assert fuse_rankings([[0, 1], [2, 1]], offset=1, limit=1) == [0]
    assert fuse_rankings([[0, 1], [2, 1]], offset=10, limit=1) == [1]
    with pytest.raises(ValueError, match="rrf offset must be positive"):
        fuse_rankings([[1]], offset=0, limit=1)


def test_library_writes_vectors_and_restores_them(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
        vector_file="index.npz",
        hash_dim=16,
    )
    library = VideoMemoryLibrary(
        config,
        tmp_path,
        persist=True,
        captioner=_color_caption,
        embedder=FakeEmbedder(),
    )
    for index in range(4):
        library.ingest_image(_color_image(config.seconds(index), (200, 20, 20)))
    for index in range(4, 8):
        library.ingest_image(_color_image(config.seconds(index), (20, 20, 200)))
    library.finish()

    snapshot = library.snapshot()
    assert snapshot["vectors"]["backend"] == "fake"
    assert snapshot["vectors"]["text_rows"] >= 2
    assert snapshot["vectors"]["image_rows"] >= 2
    assert (tmp_path / "index.npz").is_file()

    restored = VideoMemoryLibrary(
        config,
        tmp_path,
        persist=True,
        embedder=FakeEmbedder(),
    )
    assert restored.restore() is True
    assert restored.snapshot()["vectors"]["text_rows"] == snapshot["vectors"]["text_rows"]


def test_restore_rebuilds_when_auto_falls_back_to_hash(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def missing(_config: VideoMemoryLibraryConfig) -> None:
        raise OSError("local model files are missing")

    monkeypatch.setattr("dimos.agents.video_memory.embed.LocalModelEmbedder", missing)
    stored = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
        hash_dim=4,
    )
    library = VideoMemoryLibrary(
        stored,
        tmp_path,
        persist=True,
        captioner=_color_caption,
        embedder=FakeEmbedder(),
    )
    for index in range(4):
        library.ingest_image(_color_image(stored.seconds(index), (200, 20, 20)))
    library.finish()

    current = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="auto",
        hash_dim=64,
    )
    restored = VideoMemoryLibrary(current, tmp_path, persist=True)
    assert restored.restore() is True
    payload = restored.retrieve("mug")
    assert payload["fused"]
    assert payload["backend"] == "hash"


def test_retrieve_fuses_keyword_text_and_image_ranks(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        retrieve_k=2,
        look_frames_max=2,
        rrf_offset=10,
        embed_backend="hash",
    )
    library = VideoMemoryLibrary(
        config,
        tmp_path,
        persist=True,
        captioner=_color_caption,
        embedder=FakeEmbedder(),
    )
    for index in range(4):
        library.ingest_image(_color_image(config.seconds(index), (200, 16, 16)))
    for index in range(4, 8):
        library.ingest_image(_color_image(config.seconds(index), (16, 16, 200)))
    library.finish()

    retrieved = library.retrieve("mug", k=2)
    assert retrieved["backend"] == "fake"
    assert retrieved["keyword"] == []
    assert retrieved["text"][0] == 0
    assert retrieved["image"][0] == 0
    assert retrieved["fused"][0] == 0
    assert retrieved["segments"][0]["summary"] == "crimson cup"
    without_finish = library.retrieve("seat", k=2)
    assert without_finish["text"][0] == 1
    assert 1 in without_finish["fused"]

    payload = retrieve_for_question(library, "mug")
    assert payload["fused"][0] == 0
    assert payload["frames"]
    assert payload["images"]


def test_captioner_from_model_uses_the_injected_interface(tmp_path: Path) -> None:
    config = VideoMemoryLibraryConfig(
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
        summary_max_words=50,
        max_entries=20,
    )
    library = VideoMemoryLibrary(config, tmp_path, persist=True)

    def frames_for_window(window: SegmentWindow) -> list[bytes]:
        rows = library.look_frames(frame_ids=window["keyframe_ids"])
        return [base64.b64decode(str(row["image_b64"])) for row in rows]

    library.set_captioner(captioner_from_model(_FakeCaptionModel(), frames_for_window, config))
    for index in range(4):
        library.ingest_image(_color_image(config.seconds(index), (200, 16, 16)))
    library.finish()
    assert library.snapshot()["segments"][0]["summary"] == "crimson cup"
