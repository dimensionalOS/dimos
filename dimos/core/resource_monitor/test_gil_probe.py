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

from collections.abc import Callable, Iterator
from contextlib import contextmanager
import ctypes
import threading
import time

import pytest

from dimos.core.resource_monitor.gil_probe import GilProbe, GilStats, summarize


def test_no_samples_is_all_zero() -> None:
    assert summarize([]) == GilStats(0.0, 0.0, 0.0)


def test_an_idle_interpreter_has_no_share() -> None:
    # Wake-ups a fraction of a millisecond late are timer slack, not a held GIL.
    stats = summarize([(0.05, 0.0001)] * 20)

    assert stats.share == 0.0
    assert stats.wait_p99_ms == pytest.approx(0.1)


def test_a_sample_counts_with_its_sleep_plus_its_wait() -> None:
    # One of four samples is late, but it lasts 150 ms of the 300 ms.
    stats = summarize([(0.05, 0.0), (0.05, 0.0), (0.05, 0.0), (0.05, 0.1)])

    assert stats.share == pytest.approx(0.5)
    assert stats.wait_max_ms == pytest.approx(100)


def test_p99_leaves_out_one_long_wait_in_a_hundred() -> None:
    stats = summarize([(0.05, 0.005)] * 99 + [(0.05, 0.025)])

    assert stats.wait_p99_ms == pytest.approx(5)
    assert stats.wait_max_ms == pytest.approx(25)


def _python_loop(busy: float) -> Callable[[threading.Event], None]:
    """Pure Python that holds the GIL for ``busy`` of every 100 ms."""

    def run(stop: threading.Event) -> None:
        while not stop.is_set():
            end = time.perf_counter() + busy * 0.1
            while time.perf_counter() < end:
                pass
            time.sleep((1 - busy) * 0.1)

    return run


def _c_call(stop: threading.Event) -> None:
    """A C call that keeps the GIL for 30 ms, about four times a second."""
    # A PyDLL call keeps the GIL, unlike time.sleep. Its length does not depend on the machine.
    hold_gil = ctypes.PyDLL(None).usleep
    while not stop.is_set():
        hold_gil(30_000)
        time.sleep(0.2)


@contextmanager
def _probed(workload: Callable[[threading.Event], None]) -> Iterator[list[float]]:
    out = [0.0, 0.0, 0.0]
    stop = threading.Event()
    thread = threading.Thread(target=workload, args=(stop,))
    probe = GilProbe(out)
    thread.start()
    probe.start()
    try:
        yield out
    finally:
        probe.stop()
        stop.set()
        thread.join()


# Timing on a shared CI runner is too noisy for these, even with wide tolerances.
@pytest.mark.self_hosted
@pytest.mark.parametrize("busy", [0.0, 0.3, 0.6, 0.9])
def test_probe_reads_the_share_of_a_python_loop(busy: float) -> None:
    with _probed(_python_loop(busy)) as out:
        time.sleep(4)
        stats = GilStats(*out)

    assert stats.share == pytest.approx(busy, abs=0.15)


@pytest.mark.self_hosted
def test_probe_reports_a_long_hold_that_has_a_low_share() -> None:
    with _probed(_c_call) as out:
        time.sleep(4)
        stats = GilStats(*out)

    # The GIL is held 13% of the time, but a neighbor can wait for most of the 30 ms.
    assert stats.share < 0.35
    assert stats.wait_max_ms > 10
