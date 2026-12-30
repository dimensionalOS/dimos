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

"""A module's time source. Only accepted physics samples advance a simulated clock."""

from __future__ import annotations

import asyncio
from collections.abc import Callable, Iterator
import math
from threading import Condition, Event
import time

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader

NS = 1_000_000_000


class Clock:
    """Use time() for stamps and now() for elapsed time. Host deadlines stay monotonic.

    The first valid tick binds a simulated clock to one source. Zero is a valid
    stamp, so ready distinguishes startup. No extrapolation between messages.
    """

    def __init__(self, simulated: bool = False) -> None:
        self.simulated = simulated
        self._cv = Condition()
        self._source: int | None = None
        self._sequence = -1
        self._generation = 0
        self._ns = 0
        self._closed = False
        self._resets: list[Callable[[], None]] = []
        self._listeners: list[Callable[[], None]] = []
        self._timers: dict[asyncio.Future[None], int] = {}

    @property
    def ready(self) -> bool:
        with self._cv:
            return not self._closed and (not self.simulated or self._source is not None)

    def on_reset(self, clear: Callable[[], None]) -> None:
        """Register a state owner to discard its previous run's history."""
        with self._cv:
            self._resets.append(clear)

    def on_tick(self, notify: Callable[[], None]) -> None:
        """Wake a worker that also listens for I/O. Callbacks must not block."""
        with self._cv:
            self._listeners.append(notify)

    def advance(self, h: SampleHeader) -> bool:
        with self._cv:
            if (
                not self.simulated
                or self._closed
                or h.time_ns < 0
                or self._source not in (None, h.source_id)
                or h.sequence <= self._sequence
            ):
                return False
            # A newer tick can rewind time. Older sequence numbers are delayed packets.
            reset = h.time_ns < self._ns
            if reset:
                self._generation += 1
            self._source = h.source_id
            self._sequence, self._ns = h.sequence, h.time_ns
            callbacks = (tuple(self._resets) if reset else ()) + tuple(self._listeners)
            self._notify(reset)
        # User callbacks can take locks held by callers of now().
        for callback in callbacks:
            callback()
        return True

    def time(self) -> float:
        return self.now() if self.simulated else time.time()

    def now(self) -> float:
        if not self.simulated:
            return time.monotonic()
        with self._cv:
            return self._ns / NS

    def wait_until(self, deadline: float, interrupt: Event | None = None) -> bool:
        """Return True on shutdown, interruption or reset, False when due.

        Call wake() after setting an interrupt to release a paused waiter.
        """
        if not math.isfinite(deadline):
            raise ValueError("nonfinite clock deadline")
        with self._cv:
            generation = self._generation
            while not self._closed and generation == self._generation:
                if interrupt is not None and interrupt.is_set():
                    break
                if self.simulated:
                    if self._source is not None and self._ns >= round(deadline * NS):
                        return False
                    self._cv.wait()
                else:
                    remaining = deadline - self.now()
                    if remaining <= 0:
                        return False
                    # A host event can also be set without calling wake().
                    self._cv.wait(min(remaining, 0.05) if interrupt is not None else remaining)
            return True

    def sleep(self, seconds: float, interrupt: Event | None = None) -> bool:
        return self.wait_until(self.now() + seconds, interrupt)

    def ticks(self, period: float, interrupt: Event | None = None) -> Iterator[float]:
        """Run once per due sample. Skip missed intervals without a catch-up burst."""
        if not math.isfinite(period) or period < 1 / NS:
            raise ValueError("period must be at least one nanosecond")
        deadline = self.now()
        while not self.wait_until(deadline, interrupt):
            now = self.now()
            yield now
            deadline += (math.floor(max(0.0, now - deadline) / period) + 1) * period
            if deadline <= now + 0.5 / NS:
                deadline += period

    async def sleep_async(self, seconds: float) -> None:
        if not self.simulated:
            await asyncio.sleep(seconds)
            return
        if seconds <= 0:
            await asyncio.sleep(0)
            return
        timer = asyncio.get_running_loop().create_future()
        with self._cv:
            if self._closed:
                raise asyncio.CancelledError
            self._timers[timer] = self._ns + round(seconds * NS)
        try:
            await timer
        finally:
            with self._cv:
                self._timers.pop(timer, None)

    def wake(self) -> None:
        with self._cv:
            self._cv.notify_all()

    def _notify(self, reset: bool) -> None:
        self._cv.notify_all()
        for timer, due in tuple(self._timers.items()):
            if reset or self._ns >= due:
                del self._timers[timer]
                timer.get_loop().call_soon_threadsafe(_finish, timer, reset)

    def restart(self) -> None:
        """Reopen a stopped module's clock without stranding existing task references."""
        with self._cv:
            self._source = None
            self._sequence = -1
            self._ns = 0
            self._closed = False

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._generation += 1
            self._resets.clear()
            self._listeners.clear()
            self._notify(True)


def _finish(timer: asyncio.Future[None], cancelled: bool) -> None:
    if not timer.done():
        if cancelled:
            timer.cancel()
        else:
            timer.set_result(None)
