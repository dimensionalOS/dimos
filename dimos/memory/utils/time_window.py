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
from decimal import Decimal
from math import inf
from typing import TYPE_CHECKING, Any, TypeVar

from dimos.memory.backend import closing_rows

if TYPE_CHECKING:
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream

T = TypeVar("T")


def recording_start(store: Store) -> float | None:
    """The earliest timestamp of any non-empty stream: what seek and duration count from."""
    starts: list[float] = []
    for name in store.list_streams():
        try:
            # Seeking needs only the timestamp, even on eager recordings.
            view: Stream[Any] = store.stream(name).order_by("ts").limit(1)
            with closing_rows(view._iter_metadata()) as rows:
                first = next(rows, None)
            if first is not None:
                starts.append(first.ts)
        except (LookupError, ImportError, AttributeError):
            continue
    return min(starts, default=None)


@dataclass(frozen=True)
class RecordingWindow:
    """Absolute interval [start, end) that every stream of a recording is cut to."""

    start: float = -inf
    end: float = inf

    @classmethod
    def from_store(cls, store: Store, seek: float, duration: float | None) -> RecordingWindow:
        """Measure seek and duration from the recording start."""
        if not seek and duration is None:
            return cls()
        first_ts = recording_start(store)
        if first_ts is None:
            return cls()
        # Replay can supply exact MCAP wire ticks for all three quantities.
        if (
            isinstance(first_ts, int)
            and isinstance(seek, int)
            and (duration is None or isinstance(duration, int))
        ):
            tick = first_ts + seek
            return cls(tick, inf if duration is None else tick + duration)
        # Add the requested decimal offsets before converting either endpoint
        # to observation seconds. 0.1 + 0.2 must exclude the row at 0.3.
        start = Decimal(str(first_ts)) + Decimal(str(seek))
        return cls(float(start), inf if duration is None else float(start + Decimal(str(duration))))

    def apply(self, stream: Stream[T]) -> Stream[T]:
        if self == RecordingWindow():
            return stream
        # time_range includes both ends. before() makes the end exclusive.
        return stream.time_range(self.start, self.end).before(self.end)
