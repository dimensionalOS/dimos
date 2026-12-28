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

"""Wall-time pacing for a stepped world: its stamps are wall time, and it steps to catch up to it."""

from collections.abc import Callable
import math
import select
import sys
import threading
import time
from typing import Any

# <sys/event.h>: a timer's data is in nanoseconds; a critical timer is never coalesced.
_NOTE_NSECONDS = 0x4
_NOTE_CRITICAL = 0x20


class Waker:
    """Waits to a loop's next due time, returning whether ``stop`` is set; on macOS a critical kqueue timer, as it coalesces a 20 ms wait to ~150 ms."""

    def __init__(self, stop: threading.Event) -> None:
        self._stop = stop
        self._kqueue: Any = None
        # The platform checks are plain `if sys.platform` blocks, so a type check for Linux skips the macOS-only calls.
        if sys.platform == "darwin":
            self._kqueue = select.kqueue()

    def wait(self, seconds: float) -> bool:
        if self._kqueue is None or seconds <= 0 or self._stop.is_set():
            return self._stop.wait(max(0.0, seconds))
        if sys.platform == "darwin":
            timer = select.kevent(
                0,
                filter=select.KQ_FILTER_TIMER,
                flags=select.KQ_EV_ADD | select.KQ_EV_ONESHOT,
                fflags=_NOTE_NSECONDS | _NOTE_CRITICAL,
                data=max(1, round(seconds * 1e9)),
            )
            self._kqueue.control([timer], 1, None)
        return self._stop.is_set()

    def close(self) -> None:
        if self._kqueue is not None:
            self._kqueue.close()


class WallClock:
    """The steps that catch a world up to wall time (times ``speed``); its stamps are ``start_ns + sim_ns``, rebased past a max burst."""

    def __init__(
        self,
        dt_ns: int,
        max_burst_ns: int,
        speed: float = 1.0,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
        time_ns: Callable[[], int] = time.time_ns,
    ) -> None:
        if dt_ns <= 0:
            raise ValueError("step must be positive")
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("speed must be finite and positive")
        if max_burst_ns < 0:
            raise ValueError("max burst must not be negative")
        self.dt_ns = dt_ns
        self.speed = speed
        self.max_steps = max(1, max_burst_ns // dt_ns)
        self._monotonic_ns = monotonic_ns
        self._time_ns = time_ns
        # Monotonic time at sim time 0, as the schedule runs; set by rebase().
        self._started_ns = float(monotonic_ns())
        self.start_ns = 0
        self.dropped_ns = 0
        self._rebase_pending = False

    def rebase(self, sim_ns: int) -> None:
        """Stamp ``sim_ns`` as now, so a world that paused counts no sim time for it and is on wall time again."""
        self._started_ns = self._monotonic_ns() - sim_ns / self.speed
        self._stamp(sim_ns)

    def steps_due(self, sim_ns: int) -> int:
        """The steps that catch ``sim_ns`` up to the schedule; past the max burst, the rest is dropped."""
        schedule_ns = (self._monotonic_ns() - self._started_ns) * self.speed
        due = int((schedule_ns - sim_ns) // self.dt_ns)
        if due > self.max_steps:
            excess = due - self.max_steps
            self._started_ns += excess * self.dt_ns / self.speed
            self.dropped_ns += excess * self.dt_ns
            self._rebase_pending = True
            due = self.max_steps
        return max(due, 0)

    def stepped(self) -> bool:
        """Call after the steps ``steps_due`` gave: rebases the stamps if time was dropped; True if it did."""
        if not self._rebase_pending:
            return False
        self._rebase_pending = False
        # The schedule's time, not the world's: stepping took time, which the next steps catch up.
        self._stamp(round((self._monotonic_ns() - self._started_ns) * self.speed))
        return True

    def wait_s(self, sim_ns: int) -> float:
        """Seconds until the step after ``sim_ns`` is due."""
        due = self._started_ns + (sim_ns + self.dt_ns) / self.speed
        return max(0.0, (due - self._monotonic_ns()) / 1e9)

    def _stamp(self, sim_ns: int) -> None:
        # Down to the step grid, so stamps are whole steps and never ahead of wall time; never backwards either.
        start = (self._time_ns() - sim_ns) // self.dt_ns * self.dt_ns
        self.start_ns = max(self.start_ns, start)
