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

"""Measure how late a thread wakes up in a worker process."""

from __future__ import annotations

from collections import deque
import math
import random
import time
from typing import Any, NamedTuple


class WakeupStats(NamedTuple):
    reported_at: float  # Monotonic time, shared by processes on this host.
    p99_ms: float | None
    max_ms: float | None


def measure_wakeups(out: Any) -> None:
    """Publish wake-up delays from the last five seconds, about once per second."""
    samples: deque[tuple[float, float]] = deque()
    next_report = time.monotonic()
    rng = random.Random()
    while True:
        # Jitter avoids sampling in lockstep with a module's periodic control loop.
        delay = rng.uniform(0.025, 0.075)
        start = time.monotonic()
        time.sleep(delay)
        end = time.monotonic()
        samples.append((end, max(0.0, end - start - delay) * 1000))
        while samples[0][0] < end - 5.0:
            samples.popleft()
        if end >= next_report:
            waits = sorted(wait for _, wait in samples)
            out[:] = end, waits[math.ceil(0.99 * len(waits)) - 1], waits[-1]
            next_report = end + 1.0
