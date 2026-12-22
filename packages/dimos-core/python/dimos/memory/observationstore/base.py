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

from __future__ import annotations

from abc import abstractmethod
from typing import TYPE_CHECKING, Any, Generic, TypeVar

from dimos.core.resource import CompositeResource
from dimos.memory.registry import qual
from dimos.protocol.service.spec import BaseConfig, Configurable

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.memory.type.filter import StreamQuery
    from dimos.memory.type.observation import Observation

T = TypeVar("T")


class ObservationStoreConfig(BaseConfig):
    pass


class ObservationStore(Configurable, CompositeResource, Generic[T]):
    """Core metadata storage and query engine for observations.

    Handles only observation metadata storage, query pushdown, and count.
    Blob/vector/live orchestration is handled by the concrete Backend class.
    """

    config: ObservationStoreConfig
    # Backend can rule out a payload join even before the first append.
    inline_type: type | None = None

    def __init__(self, **kwargs: Any) -> None:
        Configurable.__init__(self, **kwargs)
        CompositeResource.__init__(self)

    @property
    @abstractmethod
    def name(self) -> str: ...

    def inline_value(self, payload: object) -> int | float | None:
        """Return the scalar stored in metadata, or None to use a configured blob store."""
        return payload if isinstance(payload, (int, float)) else None

    @abstractmethod
    def insert(self, obs: Observation[T]) -> int:
        """Insert observation metadata, return assigned id."""
        ...

    def warn_if_unposed(self, q: StreamQuery) -> None:
        """Warn when *q* filters by position and no observation here has a pose to match."""

    def size_bytes(self) -> int | None:
        """Total payload bytes held here rather than in a blob store, or None if not known."""
        return None

    @property
    def joins_blobs(self) -> bool:
        """Whether a metadata query already excludes rows missing their payloads."""
        return False

    def native_time_range(self, query: StreamQuery) -> tuple[float, float] | None:
        """Return selected extrema, raise LookupError if empty, or defer to iteration."""
        return None

    def can_seek_time(self, query: StreamQuery) -> bool:
        """Can query() read both timestamp orders without sorting payloads?"""
        return False

    def query_for_bounds(self, query: StreamQuery) -> Iterator[Observation[T]]:
        """Preserve query order and membership, deferring joined payloads until needed."""
        return self.query(query)

    @abstractmethod
    def query(self, q: StreamQuery) -> Iterator[Observation[T]]:
        """Execute query against metadata. Blobs are NOT loaded here."""
        ...

    @abstractmethod
    def count(self, q: StreamQuery) -> int: ...

    @abstractmethod
    def fetch_by_ids(self, ids: list[int]) -> list[Observation[T]]:
        """Batch fetch by id (for vector search results)."""
        ...

    def serialize(self) -> dict[str, Any]:
        return {"class": qual(type(self)), "config": self.config.model_dump()}
