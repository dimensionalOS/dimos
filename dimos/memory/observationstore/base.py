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
from dataclasses import replace
from typing import TYPE_CHECKING, Any, Generic, TypeVar

from dimos.core.resource import CompositeResource
from dimos.memory.registry import qual
from dimos.memory.type.filter import StreamQuery
from dimos.protocol.service.spec import BaseConfig, Configurable

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.memory.type.observation import Observation

T = TypeVar("T")


def _next_and_close(it: Iterator[Observation[T]]) -> Observation[T] | None:
    try:
        return next(it, None)
    finally:
        close = getattr(it, "close", None)
        if close is not None:
            close()


class ObservationStoreConfig(BaseConfig):
    pass


class ObservationStore(Configurable, CompositeResource, Generic[T]):
    """Core metadata storage and query engine for observations.

    Handles only observation metadata storage, query pushdown, and count.
    Blob/vector/live orchestration is handled by the concrete Backend class.
    """

    config: ObservationStoreConfig

    def __init__(self, **kwargs: Any) -> None:
        Configurable.__init__(self, **kwargs)
        CompositeResource.__init__(self)

    @property
    @abstractmethod
    def name(self) -> str: ...

    @abstractmethod
    def insert(self, obs: Observation[T]) -> int:
        """Insert observation metadata, return assigned id."""
        ...

    def warn_if_unposed(self, q: StreamQuery) -> None:
        """Warn when *q* filters by position and no observation here has a pose to match."""

    def size_bytes(self) -> int | None:
        """Total payload bytes held here rather than in a blob store, or None if not known."""
        return None

    @abstractmethod
    def query(self, q: StreamQuery) -> Iterator[Observation[T]]:
        """Execute query against metadata. Blobs are NOT loaded here."""
        ...

    @abstractmethod
    def count(self, q: StreamQuery) -> int: ...

    def first_ts(self) -> float | None:
        """Earliest observation timestamp from metadata alone, or None if empty."""
        obs = _next_and_close(self.query(StreamQuery(order_field="ts", limit_val=1)))
        return None if obs is None else float(obs.ts)

    def time_bounds(self, q: StreamQuery) -> tuple[float, float] | None:
        """(min_ts, max_ts) for observations matching *q* from metadata alone, or None."""
        if q.limit_val is not None or q.offset_val:
            stamps = [float(obs.ts) for obs in self.query(q)]
            return None if not stamps else (min(stamps), max(stamps))
        first = _next_and_close(
            self.query(replace(q, order_field="ts", order_desc=False, limit_val=1))
        )
        if first is None:
            return None
        last = _next_and_close(
            self.query(replace(q, order_field="ts", order_desc=True, limit_val=1))
        )
        assert last is not None
        return (float(first.ts), float(last.ts))

    def has_timestamp_outside(self, ts: float) -> bool:
        """True if any stored observation carries a timestamp other than *ts*."""
        for desc in (False, True):
            edge = _next_and_close(
                self.query(StreamQuery(order_field="id", order_desc=desc, limit_val=1))
            )
            if edge is None:
                return False
            if edge.ts != ts:
                return True
        it = self.query(StreamQuery(order_field="id"))
        try:
            return any(obs.ts != ts for obs in it)
        finally:
            close = getattr(it, "close", None)
            if close is not None:
                close()

    @abstractmethod
    def fetch_by_ids(self, ids: list[int]) -> list[Observation[T]]:
        """Batch fetch by id (for vector search results)."""
        ...

    def serialize(self) -> dict[str, Any]:
        return {"class": qual(type(self)), "config": self.config.model_dump()}
