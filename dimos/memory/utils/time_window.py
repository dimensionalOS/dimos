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

"""One seek/duration window shared by every stream of a recording."""

from __future__ import annotations

from dataclasses import dataclass
from math import inf
from typing import TYPE_CHECKING, TypeVar

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream

T = TypeVar("T")


def recording_start(store: Store) -> float | None:
    """The earliest timestamp of any non-empty stream: what seek and duration count from."""
    starts: list[float] = []
    for name in store.list_streams():
        try:
            ts = store.stream(name).first_ts()
        except (ImportError, AttributeError):
            continue
        if ts is not None:
            starts.append(ts)
    return min(starts, default=None)


@dataclass(frozen=True)
class RecordingWindow:
    """Absolute interval [start, end) that every stream of a recording is cut to."""

    start: float = -inf
    end: float = inf

    @property
    def is_empty(self) -> bool:
        return self.start >= self.end

    @classmethod
    def from_store(cls, store: Store, seek: float, duration: float | None) -> RecordingWindow:
        """Measure seek and duration from the recording start."""
        if not seek and duration is None:
            return cls()
        return cls.for_replay(lambda: recording_start(store), seek=seek, duration=duration)

    @classmethod
    def for_replay(
        cls,
        first_ts: Callable[[], float | None],
        *,
        seek: float | None,
        duration: float | None,
        from_timestamp: float | None = None,
    ) -> RecordingWindow:
        """Resolve relative bounds only when the replay needs the first timestamp."""
        if duration is not None and duration <= 0:
            return cls(inf, -inf)
        if from_timestamp is not None:
            return cls.from_offsets(from_timestamp, 0.0, duration)
        if seek is None and duration is None:
            return cls()
        first = first_ts()
        if first is None:
            return cls()
        if seek is None:
            assert duration is not None
            return cls(-inf, first + duration)
        return cls.from_offsets(first, seek, duration)

    @classmethod
    def from_offsets(cls, origin: float, seek: float, duration: float | None) -> RecordingWindow:
        # Adjacent clips must round their shared boundary from the same origin.
        end = inf if duration is None else origin + (seek + duration)
        return cls(origin + seek, end)

    def apply(self, stream: Stream[T]) -> Stream[T]:
        if self == RecordingWindow():
            return stream
        if self.is_empty:
            return stream.time_range(1.0, 0.0)
        if self.start == -inf:
            return stream.before(self.end)
        # time_range includes both ends. before() makes the end exclusive.
        rows = stream.time_range(self.start, self.end)
        return rows if self.end == inf else rows.before(self.end)
