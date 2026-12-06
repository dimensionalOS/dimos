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

from dataclasses import dataclass, field
import os
import time

import pytest
from structlog.testing import capture_logs

from dimos.core.resource_monitor import monitor as monitor_module
from dimos.core.resource_monitor.gil_probe import GilStats
from dimos.core.resource_monitor.monitor import StatsMonitor
from dimos.core.resource_monitor.stats import ProcessStats, WorkerStats


@dataclass
class FakeWorker:
    worker_id: int
    gil_share: float
    dedicated: bool = False
    pid: int | None = field(default_factory=os.getpid)
    module_requests: dict[str, float] = field(
        default_factory=lambda: {"Planner": 0.1, "Mapper": 0.3}
    )

    @property
    def module_names(self) -> list[str]:
        return list(self.module_requests)

    @property
    def cpu_requested(self) -> float:
        return sum(self.module_requests.values())

    @property
    def gil_stats(self) -> GilStats:
        return GilStats(self.gil_share, 5.0, 25.0)


@dataclass
class FakeSource:
    workers: list[FakeWorker]


class CapturingLogger:
    def __init__(self) -> None:
        self.workers: list[WorkerStats] = []

    def log_stats(self, coordinator: ProcessStats, workers: list[WorkerStats]) -> None:
        self.workers = workers

    def stop(self) -> None:
        pass


def test_worker_stats_carry_the_request_and_the_gil_stats() -> None:
    captured = CapturingLogger()
    workers = [FakeWorker(0, gil_share=0.35), FakeWorker(1, gil_share=0.9, pid=None)]
    monitor = StatsMonitor(FakeSource(workers), resource_logger=captured)

    monitor._collect_and_log()

    alive, dead = captured.workers
    assert alive.cpu_requested == pytest.approx(0.4)
    assert (alive.gil_share, alive.gil_wait_p99_ms, alive.gil_wait_max_ms) == (0.35, 5.0, 25.0)
    # A dead worker has no probe to read, but its modules still hold their requests.
    assert dead.cpu_requested == pytest.approx(0.4)
    assert (dead.alive, dead.gil_share, dead.gil_wait_max_ms) == (False, 0.0, 0.0)


def test_a_shared_worker_that_stays_overloaded_is_warned_about_once(monkeypatch) -> None:
    monkeypatch.setattr(monitor_module, "_OVERLOAD_SECONDS", 0.1)
    busy = FakeWorker(0, gil_share=0.9)
    workers = [busy, FakeWorker(1, gil_share=0.9, dedicated=True), FakeWorker(2, gil_share=0.8)]
    monitor = StatsMonitor(FakeSource(workers), resource_logger=CapturingLogger())

    def warnings_while_collecting() -> list[dict]:
        with capture_logs() as logs:
            monitor._collect_and_log()
        return [entry for entry in logs if entry["log_level"] == "warning"]

    # Over the limit, but not for long enough yet.
    assert warnings_while_collecting() == []
    time.sleep(0.15)
    (warning,) = warnings_while_collecting()
    assert warning["worker_id"] == 0
    assert warning["gil_share"] == 0.9
    assert warning["cpu_requests"] == {"Planner": 0.1, "Mapper": 0.3}
    assert warnings_while_collecting() == []

    # A new warning needs a new overload.
    busy.gil_share = 0.2
    assert warnings_while_collecting() == []
    busy.gil_share = 0.95
    assert warnings_while_collecting() == []
    time.sleep(0.15)
    assert [entry["worker_id"] for entry in warnings_while_collecting()] == [0]
