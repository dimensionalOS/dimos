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

from collections.abc import Callable
from datetime import datetime, timezone
from multiprocessing.connection import wait
import os
from pathlib import Path
import signal
import threading
from typing import TYPE_CHECKING

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.coordination.process_lifecycle import is_pid_alive
from dimos.core.run_state import (
    UNKNOWN_EXIT_CODE,
    RunState,
    WorkerExit,
    WorkerState,
    state_host,
)
from dimos.utils.logging_config import get_run_log_dir, setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.python_worker import PythonWorker

logger = setup_logger()

# The tests look for these events in the log of a run.
WORKER_DIED = "Worker died"
FORKSERVER_DIED = "Forkserver died, the worker is now watched by its PID"
STATE_NOT_WRITTEN = "State file of the run could not be written"

# How long a new worker can go unwatched, and how often the PID of a worker is checked.
POLL_PERIOD_S = 1.0

_SIGKILL_HINT = "The kernel's OOM killer is the usual sender of SIGKILL. See `journalctl -k`."
_UNKNOWN_HINT = "The exit code is unknown if the forkserver died before the worker."


class WorkerWatcher:
    """A thread that waits for the exit of every worker that `workers()` returns."""

    def __init__(self, workers: Callable[[], list[PythonWorker]]) -> None:
        self._workers = workers
        # run_coordinator supplies this even when logging was configured for an earlier run.
        folder = os.environ.get("DIMOS_RUN_LOG_DIR")
        self._log_dir = Path(folder) if folder else get_run_log_dir()
        # Held for a look, which the manager also asks for from its own threads.
        self._lock = threading.Lock()
        self._exits: dict[PythonWorker, WorkerState] = {}
        # The forkserver reports the exit of a worker. These outlived it.
        self._orphans: set[PythonWorker] = set()
        self._final_state: RunState | None = None
        self._written: RunState | None = None
        self._write_failed = False
        self._wake_r, self._wake_w = os.pipe()
        self._thread = threading.Thread(target=self._run, name="worker-watcher", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self.request_stop()
        self.join()

    def request_stop(self) -> None:
        # Freeze the last snapshot before shutdown clears the worker list. Only
        # the watcher writes it, even when a previous save outlasts the join.
        self.look(final=True)
        os.close(self._wake_w)

    def join(self) -> None:
        self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

    def look(self, *, final: bool = False) -> tuple[RunState, list[int]]:
        """Report the workers that died, and return what to wait on for the others.

        The manager calls this before it shuts a worker down. A worker that is dead by then
        was not asked to exit, and is gone from the manager before the thread looks again.
        """
        with self._lock:
            if self._final_state is not None:
                return self._final_state, []
            workers = self._workers()
            # A worker that the manager removed takes its exit with it.
            self._exits = {
                worker: outcome for worker, outcome in self._exits.items() if worker in workers
            }
            self._orphans.intersection_update(workers)
            sentinels = []
            for worker in workers:
                if worker in self._exits:
                    continue
                code = self._exit_code(worker)
                # Read after the exit code. The manager sets its mark before it asks a worker
                # to exit, so an exit that was asked for has no sentinel by now.
                sentinel = worker.sentinel
                if sentinel is None:
                    continue
                if code is not None:
                    self._report(worker, code)
                elif worker not in self._orphans:
                    sentinels.append(sentinel)
            state = self._snapshot(workers)
            if final:
                self._final_state = state
            return state, sentinels

    def _run(self) -> None:
        try:
            while True:
                state, sentinels = self.look()
                self._write_state(state)
                if state is self._final_state:
                    return
                if self._final_state is None:
                    wait([*sentinels, self._wake_r], timeout=POLL_PERIOD_S)
        finally:
            os.close(self._wake_r)

    def _exit_code(self, worker: PythonWorker) -> int | None:
        """The exit code of a worker that is gone. 255 can stand for one that still runs."""
        if worker in self._orphans:
            return None if is_pid_alive(worker.started_pid) else UNKNOWN_EXIT_CODE
        code = worker.exit_code
        if code == UNKNOWN_EXIT_CODE and is_pid_alive(worker.started_pid):
            self._orphans.add(worker)
            logger.error(FORKSERVER_DIED, worker_id=worker.worker_id, pid=worker.started_pid)
            return None
        return code

    def _report(self, worker: PythonWorker, code: int) -> None:
        how = WorkerExit(
            code=code,
            signal=_signal_name(code),
            time=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        )
        self._exits[worker] = WorkerState(
            id=worker.worker_id, pid=worker.started_pid, modules=worker.instance_names, exit=how
        )
        hint = {}
        if worker.kill_reason is not None:
            hint["hint"] = f"The coordinator killed it: {worker.kill_reason}"
        elif how.signal == "SIGKILL":
            hint["hint"] = _SIGKILL_HINT
        elif code == UNKNOWN_EXIT_CODE:
            hint["hint"] = _UNKNOWN_HINT
        logger.error(
            WORKER_DIED,
            worker_id=worker.worker_id,
            pid=worker.started_pid,
            exit_code=code,
            signal=how.signal,
            modules=self._exits[worker].modules,
            **hint,
        )

    def _snapshot(self, workers: list[PythonWorker]) -> RunState:
        return RunState(
            host=state_host(),
            workers=[
                self._exits.get(worker)
                or WorkerState(
                    id=worker.worker_id, pid=worker.started_pid, modules=worker.instance_names
                )
                for worker in workers
            ],
        )

    def _write_state(self, state: RunState) -> None:
        log_dir = self._log_dir
        if log_dir is None or state == self._written:
            return
        try:
            state.save(log_dir)
        except OSError:
            # Tried again at every look. One record for a full disk, not one a second.
            if not self._write_failed:
                logger.error(STATE_NOT_WRITTEN, exc_info=True)
            self._write_failed = True
            return
        self._write_failed = False
        self._written = state


def _signal_name(code: int) -> str | None:
    if code >= 0:
        return None
    try:
        return signal.Signals(-code).name
    except ValueError:
        # A real-time signal has no name.
        return f"signal {-code}"
