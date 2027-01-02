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

"""Local text and image vectors. Model names come from the library config."""

from __future__ import annotations

from collections.abc import Callable, Sequence
import hashlib
from io import BytesIO
from typing import Any, Protocol

import numpy as np
from numpy.typing import NDArray
from PIL import Image as PILImage

from dimos.agents.video_memory.config import VideoMemoryLibraryConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

Vector = NDArray[np.float32]


class VectorEmbedder(Protocol):
    backend: str

    def embed_texts(self, texts: Sequence[str]) -> Vector: ...

    def embed_images(self, images: Sequence[bytes]) -> Vector: ...

    def embed_image_query(self, text: str) -> Vector: ...


class HashEmbedder:
    """Deterministic vectors for tests and for hosts without local weights."""

    backend = "hash"

    def __init__(self, config: VideoMemoryLibraryConfig) -> None:
        self._dim = config.hash_dim

    def embed_texts(self, texts: Sequence[str]) -> Vector:
        return np.stack([_hash_text(text, self._dim) for text in texts], axis=0)

    def embed_images(self, images: Sequence[bytes]) -> Vector:
        return np.stack([_hash_image(payload, self._dim) for payload in images], axis=0)

    def embed_image_query(self, text: str) -> Vector:
        return _hash_text(text, self._dim)


class LocalModelEmbedder:
    """Load the configured Hugging Face models from the local cache only."""

    backend = "local"

    def __init__(self, config: VideoMemoryLibraryConfig) -> None:
        self._config = config
        self._text = _load_text_model(config)
        self._image = _load_image_model(config)

    def embed_texts(self, texts: Sequence[str]) -> Vector:
        return self._text(list(texts))

    def embed_images(self, images: Sequence[bytes]) -> Vector:
        frames = [_jpeg_to_pil(payload) for payload in images]
        return self._image.embed_images(frames)

    def embed_image_query(self, text: str) -> Vector:
        return np.asarray(self._image.embed_texts([text])[0], dtype=np.float32)


def load_embedder(
    config: VideoMemoryLibraryConfig,
    injected: VectorEmbedder | None = None,
) -> VectorEmbedder:
    if injected is not None:
        return injected
    if config.embed_backend == "hash":
        return HashEmbedder(config)
    try:
        return LocalModelEmbedder(config)
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        if config.embed_backend == "local":
            raise
        logger.warning(
            "Local embedding models unavailable; using hash vectors",
            text_model=config.text_model,
            image_model=config.image_model,
            error=str(error),
        )
        return HashEmbedder(config)


def _hash_text(text: str, dim: int) -> Vector:
    tokens = [token for token in text.lower().split() if token]
    if not tokens:
        tokens = [text.lower() or "empty"]
    vec = np.zeros(dim, dtype=np.float32)
    indexes = np.arange(dim) % 32
    for token in tokens:
        digest = np.frombuffer(hashlib.sha256(token.encode("utf-8")).digest(), dtype=np.uint8)
        vec += digest[indexes].astype(np.float32) / 255.0
    return _normalize(vec)


def _hash_image(payload: bytes, dim: int) -> Vector:
    image = _jpeg_to_pil(payload).resize((8, 8))
    pixels = np.asarray(image, dtype=np.float32).reshape(-1) / 255.0
    vec = np.zeros(dim, dtype=np.float32)
    np.add.at(vec, np.arange(pixels.size) % dim, pixels)
    return _normalize(vec)


def _normalize(vec: Vector) -> Vector:
    norm = float(np.linalg.norm(vec))
    if norm == 0.0:
        return vec
    return vec / norm


def _jpeg_to_pil(payload: bytes) -> PILImage.Image:
    return PILImage.open(BytesIO(payload)).convert("RGB")


def _from_pretrained(kind: str, name: str, **kwargs: Any) -> Any:
    # transformers is optional (dimos-agents extra `graph`).
    from transformers import AutoModel, AutoProcessor, AutoTokenizer

    loaders = {
        "tokenizer": AutoTokenizer,
        "model": AutoModel,
        "processor": AutoProcessor,
    }
    return loaders[kind].from_pretrained(name, local_files_only=True, **kwargs)


def _load_text_model(config: VideoMemoryLibraryConfig) -> Callable[[list[str]], Vector]:
    # torch and transformers are optional (dimos-agents extra `graph`).
    import torch
    import torch.nn.functional as functional

    tokenizer = _from_pretrained("tokenizer", config.text_model, padding_side="left")
    model = _from_pretrained("model", config.text_model).eval()

    def embed(texts: list[str]) -> Vector:
        if not texts:
            return np.zeros((0, 1), dtype=np.float32)
        encoded = tokenizer(
            texts,
            padding=True,
            truncation=True,
            max_length=config.text_max_length,
            return_tensors="pt",
        )
        with torch.no_grad():
            hidden = model(**encoded).last_hidden_state[:, -1].float()
            vectors = functional.normalize(hidden, dim=-1).cpu().numpy()
        return np.asarray(vectors, dtype=np.float32)

    return embed


class _ImageTower:
    def __init__(self, processor: Any, model: Any, max_length: int) -> None:
        self._processor = processor
        self._model = model
        self._max_length = max_length

    def embed_images(self, images: list[PILImage.Image]) -> Vector:
        return self._embed(images=images)

    def embed_texts(self, texts: list[str]) -> Vector:
        return self._embed(texts=texts)

    def _embed(
        self,
        *,
        images: list[PILImage.Image] | None = None,
        texts: list[str] | None = None,
    ) -> Vector:
        # torch is optional (dimos-agents extra `graph`).
        import torch
        import torch.nn.functional as functional

        if images is not None:
            inputs = self._processor(images=images, return_tensors="pt")
            getter = self._model.get_image_features
        else:
            inputs = self._processor(
                text=texts or [],
                padding="max_length",
                max_length=self._max_length,
                truncation=True,
                return_tensors="pt",
            )
            getter = self._model.get_text_features
        with torch.no_grad():
            features = getter(**inputs)
            if not torch.is_tensor(features):
                features = features.pooler_output
            vectors = functional.normalize(features.float(), dim=-1).cpu().numpy()
        return np.asarray(vectors, dtype=np.float32)


def _load_image_model(config: VideoMemoryLibraryConfig) -> _ImageTower:
    processor = _from_pretrained("processor", config.image_model)
    model = _from_pretrained("model", config.image_model).eval()
    return _ImageTower(processor, model, config.image_query_max_length)
