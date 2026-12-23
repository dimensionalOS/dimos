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

"""Log a worker that exits without being asked to, and keep the state file of the run."""

from __future__ import annotations

from datetime import datetime, timezone
from multiprocessing.connection import wait
import os
import signal
import threading
from typing import TYPE_CHECKING, Protocol

from dimos.core.coordination.process_lifecycle import is_pid_alive
from dimos.core.run_state import UNKNOWN_EXIT_CODE, RunState, WorkerExit, WorkerState
from dimos.utils.logging_config import get_run_log_dir, setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.python_worker import PythonWorker

logger = setup_logger()

# The tests look for these events in the log of a run.
WORKER_DIED = "Worker died"
FORKSERVER_DIED = "Forkserver died, the worker is now watched by its PID"

# How long a new worker can go unwatched, and how often the PID of a worker is checked.
POLL_PERIOD_S = 1.0

_SIGKILL_HINT = "The kernel's OOM killer is the usual sender of SIGKILL. See `journalctl -k`."
_UNKNOWN_HINT = "The exit code is unknown if the forkserver died before the worker."


class WorkerSource(Protocol):
    @property
    def workers(self) -> list[PythonWorker]: ...


class WorkerWatcher:
    """A thread that waits for the exit of every worker of a manager."""

    def __init__(self, source: WorkerSource) -> None:
        self._source = source
        self._exits: dict[PythonWorker, WorkerExit] = {}
        # The forkserver reports the exit of a worker. These outlived it.
        self._orphans: set[PythonWorker] = set()
        self._written: RunState | None = None
        self._wake_r, self._wake_w = os.pipe()
        self._thread = threading.Thread(target=self._run, name="worker-watcher", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        os.write(self._wake_w, b"\0")
        self._thread.join()
        os.close(self._wake_r)
        os.close(self._wake_w)
        # For a worker that died since the last look, such as one that took the build with it.
        self._look()

    def _run(self) -> None:
        while True:
            sentinels = self._look()
            if self._wake_r in wait([*sentinels, self._wake_r], timeout=POLL_PERIOD_S):
                return

    def _look(self) -> list[int]:
        """Report the workers that died, and return what to wait on for the others."""
        workers = self._source.workers
        # A worker that the manager removed takes its exit with it.
        self._exits = {w: e for w, e in self._exits.items() if w in workers}
        self._orphans.intersection_update(workers)
        sentinels = []
        for worker in workers:
            sentinel = worker.sentinel
            # No sentinel: the manager asked for the exit.
            if sentinel is None or worker in self._exits:
                continue
            if worker in self._orphans:
                if not is_pid_alive(worker.started_pid):
                    self._report(worker, UNKNOWN_EXIT_CODE)
                continue
            code = worker.exit_code
            if code is None:
                sentinels.append(sentinel)
            elif code == UNKNOWN_EXIT_CODE and is_pid_alive(worker.started_pid):
                self._orphans.add(worker)
                logger.error(FORKSERVER_DIED, worker_id=worker.worker_id, pid=worker.started_pid)
            else:
                self._report(worker, code)
        self._write_state(workers)
        return sentinels

    def _report(self, worker: PythonWorker, code: int) -> None:
        how = WorkerExit(
            code=code,
            signal=_signal_name(code),
            time=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        )
        self._exits[worker] = how
        hint = {}
        if how.signal == "SIGKILL":
            hint["hint"] = _SIGKILL_HINT
        elif code == UNKNOWN_EXIT_CODE:
            hint["hint"] = _UNKNOWN_HINT
        logger.error(
            WORKER_DIED,
            worker_id=worker.worker_id,
            pid=worker.started_pid,
            exit_code=code,
            signal=how.signal,
            modules=worker.module_names,
            **hint,
        )

    def _write_state(self, workers: list[PythonWorker]) -> None:
        log_dir = get_run_log_dir()
        if log_dir is None:
            return
        state = RunState(
            workers=[
                WorkerState(
                    id=worker.worker_id,
                    pid=worker.started_pid,
                    modules=worker.module_names,
                    exit=self._exits.get(worker),
                )
                for worker in workers
            ]
        )
        if state == self._written:
            return
        # Also when the write fails, so that it is tried again at the next change and not every second.
        self._written = state
        try:
            state.save(log_dir)
        except OSError:
            logger.error("State file of the run could not be written", exc_info=True)


def _signal_name(code: int) -> str | None:
    if code >= 0:
        return None
    try:
        return signal.Signals(-code).name
    except ValueError:
        # A real-time signal has no name.
        return f"signal {-code}"
