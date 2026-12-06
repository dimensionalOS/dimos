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

from __future__ import annotations

from dataclasses import asdict
import math
import os
import threading
import time
from typing import TYPE_CHECKING, Protocol, runtime_checkable

from dimos.core.resource import Resource
from dimos.core.resource_monitor.stats import (
    WorkerStats,
    collect_children_stats,
    collect_process_stats,
)
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Sequence

    from dimos.core.resource_monitor.gil_probe import GilStats
    from dimos.core.resource_monitor.logger import ResourceLogger

logger = setup_logger()

# A shared worker whose GIL share stays above this for this long gets a warning.
_OVERLOAD_SHARE = 0.8
_OVERLOAD_SECONDS = 10.0


@runtime_checkable
class WorkerInfo(Protocol):
    @property
    def pid(self) -> int | None: ...

    @property
    def worker_id(self) -> int: ...

    @property
    def module_names(self) -> list[str]: ...

    @property
    def dedicated(self) -> bool: ...

    @property
    def cpu_requested(self) -> float: ...

    @property
    def module_requests(self) -> dict[str, float]: ...

    @property
    def gil_stats(self) -> GilStats: ...


@runtime_checkable
class WorkerSource(Protocol):
    @property
    def workers(self) -> Sequence[WorkerInfo]: ...


class StatsMonitor(Resource):
    """Self-contained resource monitor that runs in a daemon thread.

    Collects stats for the coordinator process and all workers, then
    forwards them to a ``ResourceLogger``.
    """

    def __init__(
        self,
        worker_source: WorkerSource,
        resource_logger: ResourceLogger | None = None,
        interval: float = 1.0,
        coordinator_pid: int | None = None,
    ) -> None:
        self._worker_source = worker_source
        self._interval = interval
        self._coordinator_pid = coordinator_pid or os.getpid()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # Worker id -> when its GIL share went over the limit, or inf once warned.
        self._overloaded_since: dict[int, float] = {}

        if resource_logger is not None:
            self._logger = resource_logger
        else:
            from dimos.core.resource_monitor.logger import LCMResourceLogger

            self._logger = LCMResourceLogger()

    def start(self) -> None:
        """Start the monitoring daemon thread."""
        # Prime cpu_percent so the first real reading isn't 0.0.
        collect_process_stats(self._coordinator_pid)

        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Signal the monitor thread to stop and wait for it."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        self._logger.stop()

    def _loop(self) -> None:
        while not self._stop.wait(self._interval):
            try:
                self._collect_and_log()
            except Exception:
                logger.error("StatsMonitor collection failed", exc_info=True)

    def _collect_and_log(self) -> None:
        coordinator = collect_process_stats(self._coordinator_pid)

        worker_stats: list[WorkerStats] = []
        for w in self._worker_source.workers:
            pid = w.pid
            if pid is not None:
                ps = collect_process_stats(pid)
                children = collect_children_stats(pid)
                ps_dict = asdict(ps)
                ps_dict["cpu_percent"] += sum(c.cpu_percent for c in children)
                gil = w.gil_stats
                self._warn_if_overloaded(w, gil.share)
                worker_stats.append(
                    WorkerStats(
                        **ps_dict,
                        worker_id=w.worker_id,
                        modules=w.module_names,
                        dedicated=w.dedicated,
                        children=children,
                        cpu_requested=w.cpu_requested,
                        gil_share=gil.share,
                        gil_wait_p99_ms=gil.wait_p99_ms,
                        gil_wait_max_ms=gil.wait_max_ms,
                    )
                )
            else:
                worker_stats.append(
                    WorkerStats(
                        pid=0,
                        alive=False,
                        worker_id=w.worker_id,
                        modules=w.module_names,
                        dedicated=w.dedicated,
                        cpu_requested=w.cpu_requested,
                    )
                )

        self._logger.log_stats(coordinator, worker_stats)

    def _warn_if_overloaded(self, worker: WorkerInfo, gil_share: float) -> None:
        """Warn once each time a shared worker's interpreter stays too busy for its modules."""
        if worker.dedicated or gil_share <= _OVERLOAD_SHARE:
            self._overloaded_since.pop(worker.worker_id, None)
            return
        now = time.monotonic()
        if now - self._overloaded_since.setdefault(worker.worker_id, now) >= _OVERLOAD_SECONDS:
            self._overloaded_since[worker.worker_id] = math.inf
            logger.warning(
                "A shared worker is overloaded: its modules wait for each other. "
                "Raise the cpu_request of the busy module, or give it a dedicated worker.",
                worker_id=worker.worker_id,
                gil_share=round(gil_share, 2),
                cpu_requests=worker.module_requests,
            )
