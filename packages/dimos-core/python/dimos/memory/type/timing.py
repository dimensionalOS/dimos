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

"""When each stream of a recording was silent, in the same terms for every store."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from itertools import pairwise

# Observation tag holding when the recorder received a message, in Unix seconds.
RECEPTION_TS_TAG = "reception_ts"


def largest_gap(ordered: Iterable[float]) -> float | None:
    """The largest step between consecutive times. None with fewer than two."""
    return max((end - start for start, end in pairwise(ordered)), default=None)


@dataclass(frozen=True)
class StreamTiming:
    """Times in seconds."""

    largest_gap: float | None
    # When the recorder received the first and last message. None if it did not say.
    span: tuple[float, float] | None


@dataclass(frozen=True)
class RecordingTiming:
    streams: dict[str, StreamTiming]
    # None when the file does not say how many messages its recorder dropped.
    recorder_drops: int | None

    def silences(self) -> dict[str, tuple[float, float] | None]:
        """Seconds each stream was silent at the start and at the end of the recording."""
        spans = [timing.span for timing in self.streams.values() if timing.span is not None]
        start = min((first for first, _ in spans), default=0.0)
        end = max((last for _, last in spans), default=0.0)
        return {
            name: None if timing.span is None else (timing.span[0] - start, end - timing.span[1])
            for name, timing in self.streams.items()
        }
