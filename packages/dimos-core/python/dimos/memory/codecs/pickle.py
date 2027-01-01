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

from __future__ import annotations

from io import BytesIO
import pickle
from typing import Any

from dimos.memory.codecs.base import canonical_payload_module


class _LegacyEmbeddingUnpickler(pickle.Unpickler):
    def find_class(self, module: str, name: str) -> Any:
        # Older recordings pickle the vector under its former model-package path.
        path = f"{module}.{name}"
        canonical = canonical_payload_module(path)
        if canonical != path:
            module, _, name = canonical.rpartition(".")
        return super().find_class(module, name)


class PickleCodec:
    """Fallback codec for arbitrary Python objects."""

    def __init__(self, *, legacy_embedding: bool = False) -> None:
        self._legacy_embedding = legacy_embedding

    def encode(self, value: Any) -> bytes:
        return pickle.dumps(value, protocol=pickle.HIGHEST_PROTOCOL)

    def decode(self, data: bytes) -> Any:
        if self._legacy_embedding:
            return _LegacyEmbeddingUnpickler(BytesIO(data)).load()
        return pickle.loads(data)
