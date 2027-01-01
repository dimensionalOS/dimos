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

"""Modules that fail on request. The tests of the runtime break a running stack with them.

Faults are set by config, so `dimos run demo-faults` takes them as flags. A duration of
1e6 seconds stands for a call that never returns.
"""

import ctypes
import faulthandler
from functools import cache
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.utils.logging_config import setup_logger
from dimos.utils.testing.waiting import wait_until


@cache
def _logger() -> Any:
    return setup_logger()


# The tests look for these events in the log of a run.
START_BEGINS = "Demo module start begins"
STOP_BEGINS = "Demo module stop begins"
STOP_ENDS = "Demo module stop ends"
TICK_RECEIVED = "Tick received"
HOLDING_GIL = "Holding the GIL"

TICK_PERIOD_S = 0.2


class LoggedModule(Module):
    """Logs its PID when it starts, and when its stop() begins and ends."""

    def _log(self, event: str) -> None:
        _logger().info(event, module=type(self).__name__, pid=os.getpid())

    def _before_stop(self) -> None:
        """What a subclass does between the two records of stop()."""

    @rpc
    def start(self) -> None:
        self._log(START_BEGINS)
        super().start()

    @rpc
    def stop(self) -> None:
        self._log(STOP_BEGINS)
        self._before_stop()
        super().stop()
        self._log(STOP_ENDS)


class Ticker(LoggedModule):
    """Publishes a string a few times a second. It has no fault."""

    tick: Out[str]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stopping = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._thread = threading.Thread(target=self._publish_ticks, daemon=True, name="ticker")
        self._thread.start()

    def _publish_ticks(self) -> None:
        count = 0
        while not self._stopping.wait(TICK_PERIOD_S):
            count += 1
            self.tick.publish(f"tick {count}")

    def _before_stop(self) -> None:
        self._stopping.set()
        if self._thread is not None:
            self._thread.join()


class FaultyConfig(ModuleConfig):
    """Each `*_after` is in seconds since start(). None leaves that fault out."""

    callback_raises: bool = False
    # Subscribe through observable(), which calls back on a thread of its own.
    callback_through_observable: bool = False
    thread_exception_after: float | None = None
    stderr_after: float | None = None
    segfault_after: float | None = None
    exit_after: float | None = None
    exit_code: int = 3
    hold_gil_after: float | None = None
    hold_gil_seconds: int = 10


class Faulty(LoggedModule):
    """Logs the ticks it receives, and fails in the ways its config asks for."""

    config: FaultyConfig
    tick: In[str]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._timer_lock = threading.Lock()
        self._timers: list[threading.Timer] | None = []

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.callback_through_observable:
            self.register_disposable(self.tick.observable().subscribe(self._on_tick))
        else:
            self.tick.subscribe(self._on_tick)
        for delay, fault in (
            (self.config.thread_exception_after, self._raise_in_thread),
            (self.config.stderr_after, self._print_to_stderr),
            (self.config.segfault_after, faulthandler._sigsegv),  # type: ignore[attr-defined]
            (self.config.exit_after, self._exit),
            (self.config.hold_gil_after, self._hold_gil),
        ):
            if delay is not None:
                timer = threading.Timer(delay, fault)
                timer.daemon = True
                with self._timer_lock:
                    if self._timers is None:
                        return
                    timer.start()
                    self._timers.append(timer)

    def _before_stop(self) -> None:
        with self._timer_lock:
            timers, self._timers = self._timers or [], None
        for timer in timers:
            timer.cancel()
        for timer in timers:
            timer.join()

    def _on_tick(self, tick: str) -> None:
        _logger().info(TICK_RECEIVED, tick=tick, pid=os.getpid(), thread=threading.get_native_id())
        if self.config.callback_raises:
            raise ValueError(f"Faulty raises in its callback on {tick}")

    def _raise_in_thread(self) -> None:
        raise RuntimeError("Faulty raises in a thread")

    def _print_to_stderr(self) -> None:
        print("Faulty prints to stderr", file=sys.stderr, flush=True)

    @rpc
    def print_and_raise_in_thread(self) -> None:
        """Trigger both output faults once the caller knows the daemon is ready."""
        self._print_to_stderr()
        threading.Thread(target=self._raise_in_thread, daemon=True).start()

    def _exit(self) -> None:
        os._exit(self.config.exit_code)

    def _hold_gil(self) -> None:
        # Unlike CDLL, PyDLL keeps the GIL during the call.
        sleep = ctypes.PyDLL(None).sleep
        self._log(HOLDING_GIL)
        sleep(self.config.hold_gil_seconds)


class SlowStopConfig(ModuleConfig):
    stop_seconds: float = 0.0
    stop_when_file_exists: str | None = None


class SlowStop(LoggedModule):
    """Stands in for a robot driver whose stop() takes a while, such as one that lies down."""

    config: SlowStopConfig

    def _before_stop(self) -> None:
        # Raises if the output is a terminal that hung up.
        print("SlowStop stops")
        if self.config.stop_when_file_exists:
            wait_until(Path(self.config.stop_when_file_exists).exists, timeout=HUNG_TEST_TIMEOUT)
        time.sleep(self.config.stop_seconds)


class SlowStartConfig(ModuleConfig):
    construct_when_file_exists: str | None = None
    start_seconds: float = 0.0
    start_when_file_exists: str | None = None
    start_raises: bool = False


class SlowStart(LoggedModule):
    """Stands in for a driver that waits for its hardware in start(), or does not find it."""

    config: SlowStartConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        if self.config.construct_when_file_exists:
            self._log("Waiting in constructor")
            wait_until(
                Path(self.config.construct_when_file_exists).exists, timeout=HUNG_TEST_TIMEOUT
            )

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.start_when_file_exists:
            wait_until(Path(self.config.start_when_file_exists).exists, timeout=HUNG_TEST_TIMEOUT)
        time.sleep(self.config.start_seconds)
        if self.config.start_raises:
            raise RuntimeError("SlowStart raises in start()")
