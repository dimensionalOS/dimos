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

"""Measure how busy a Python interpreter is, from inside it.

A thread sleeps for a random time and measures how late it wakes up. It needs the
GIL to wake up, so the lateness is the time it waited for another thread to give
the GIL up. CPU percent cannot tell this: a BLAS call uses many cores and no GIL.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable
import math
import random
import threading
import time
from typing import Any, NamedTuple

# Random, so the samples do not lock onto the rate of a module's own loop.
# About 20 samples a second.
_SLEEP_RANGE = (0.025, 0.075)
# A wake-up later than this waited for the GIL. An idle interpreter is about 0.1 ms late.
_LATE = 0.001
_WINDOW = 5.0
_REPORT_INTERVAL = 1.0


class GilStats(NamedTuple):
    """What the probe saw over its last window."""

    share: float  # share of the time that the GIL was held, 0 to 1
    wait_p99_ms: float
    wait_max_ms: float


def summarize(samples: Iterable[tuple[float, float]]) -> GilStats:
    """Stats for ``(sleep, wait)`` samples, in seconds.

    A sample counts with its whole duration, sleep plus wait. Busy samples last
    longer, so there are fewer of them, and their plain fraction reads low.
    """
    total = held = 0.0
    waits = []
    for sleep, wait in samples:
        total += sleep + wait
        if wait > _LATE:
            held += sleep + wait
        waits.append(wait)
    if not waits:
        return GilStats(0.0, 0.0, 0.0)
    waits.sort()
    p99 = waits[math.ceil(0.99 * len(waits)) - 1]
    return GilStats(held / total, p99 * 1000, waits[-1] * 1000)


class GilProbe:
    """Writes this interpreter's ``GilStats`` into ``out`` about once a second.

    ``out`` holds three floats, in an array shared with the process that reads
    them. While another thread keeps the GIL the probe cannot write, so a long
    hold shows up when it ends.
    """

    def __init__(self, out: Any) -> None:
        self._out = out
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="gil-probe", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join()

    def _run(self) -> None:
        samples: deque[tuple[float, float, float]] = deque()  # (end time, sleep, wait)
        next_report = time.perf_counter() + _REPORT_INTERVAL
        while not self._stop.is_set():
            sleep = random.uniform(*_SLEEP_RANGE)
            start = time.perf_counter()
            time.sleep(sleep)
            end = time.perf_counter()
            samples.append((end, sleep, max(0.0, end - start - sleep)))
            while samples[0][0] < end - _WINDOW:
                samples.popleft()
            if end >= next_report:
                next_report = end + _REPORT_INTERVAL
                self._out[:] = summarize((sleep, wait) for _, sleep, wait in samples)
