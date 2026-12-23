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

from collections.abc import Iterator
from dataclasses import dataclass, field
import os
from pathlib import Path
import signal
import subprocess
from typing import Any, cast

import pytest
from pytest_mock import MockerFixture
from structlog.testing import capture_logs

from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.test_worker import SimpleModule
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.coordination.worker_watcher import (
    FORKSERVER_DIED,
    WORKER_DIED,
    WorkerSource,
    WorkerWatcher,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.run_state import RunState, WorkerState
from dimos.utils.testing.waiting import wait_until


@pytest.fixture
def state_dir(tmp_path: Path, mocker: MockerFixture) -> Path:
    mocker.patch("dimos.core.coordination.worker_watcher.get_run_log_dir", return_value=tmp_path)
    # A new worker is watched from the next pass on.
    mocker.patch("dimos.core.coordination.worker_watcher.POLL_PERIOD_S", 0.05)
    return tmp_path


@pytest.fixture
def manager(state_dir: Path) -> Iterator[WorkerManagerPython]:
    manager = WorkerManagerPython(GlobalConfig(n_workers=0))
    try:
        yield manager
    finally:
        manager.stop()


def _deaths(logs: list[Any]) -> list[Any]:
    return [entry for entry in logs if entry["event"] == WORKER_DIED]


def _wait_for_workers(state_dir: Path, expected: list[WorkerState]) -> None:
    def listed() -> bool:
        state = RunState.load(state_dir)
        return state is not None and state.workers == expected

    wait_until(listed, timeout=5, message=f"The state file does not list {expected}")


def test_a_killed_worker_is_logged_and_listed(
    manager: WorkerManagerPython, state_dir: Path
) -> None:
    proxy = manager.deploy(SimpleModule, global_config, {})
    [worker] = manager.workers
    running = WorkerState(id=worker.worker_id, pid=worker.started_pid, modules=["SimpleModule"])
    _wait_for_workers(state_dir, [running])

    with capture_logs() as logs:
        os.kill(worker.started_pid, signal.SIGKILL)
        wait_until(lambda: bool(_deaths(logs)), timeout=5)
    proxy.stop_rpc_client()

    [death] = _deaths(logs)
    assert "OOM killer" in death.pop("hint")
    assert death == {
        "event": WORKER_DIED,
        "log_level": "error",
        "worker_id": worker.worker_id,
        "pid": worker.started_pid,
        "exit_code": -signal.SIGKILL,
        "signal": "SIGKILL",
        "modules": ["SimpleModule"],
    }
    state = RunState.load(state_dir)
    assert state is not None
    [listed] = state.workers
    assert listed.exit is not None
    assert (listed.exit.code, listed.exit.signal) == (-signal.SIGKILL, "SIGKILL")
    assert listed.model_copy(update={"exit": None}) == running


def test_an_exit_that_was_asked_for_is_not_a_death(
    manager: WorkerManagerPython, state_dir: Path
) -> None:
    with capture_logs() as logs:
        first = manager.deploy(SimpleModule, global_config, {})
        _wait_for_workers(
            state_dir,
            [
                WorkerState(id=w.worker_id, pid=w.started_pid, modules=["SimpleModule"])
                for w in manager.workers
            ],
        )
        # Its worker is left empty, and is shut down.
        manager.undeploy(first)
        first.stop_rpc_client()
        _wait_for_workers(state_dir, [])

        second = manager.deploy(SimpleModule, global_config, {})
        second.stop_rpc_client()
        manager.stop()

    assert _deaths(logs) == []


def test_a_worker_that_died_since_the_last_look_is_logged_at_stop(
    manager: WorkerManagerPython, state_dir: Path, mocker: MockerFixture
) -> None:
    # The watcher looks once, and then learns of no new worker for a minute.
    mocker.patch("dimos.core.coordination.worker_watcher.POLL_PERIOD_S", 60)
    manager.start()
    _wait_for_workers(state_dir, [])
    manager.add_workers(1)
    [worker] = manager.workers
    os.kill(worker.started_pid, signal.SIGTERM)
    wait_until(lambda: worker.pid is None, timeout=5)

    with capture_logs() as logs:
        manager.stop()

    [death] = _deaths(logs)
    assert (death["worker_id"], death["signal"]) == (worker.worker_id, "SIGTERM")
    assert "hint" not in death


@dataclass(eq=False)
class _Orphan:
    """What a worker looks like once the forkserver died: an exit code, and a process that runs."""

    process: subprocess.Popen[bytes]
    sentinel: int
    worker_id: int = 7
    exit_code: int = 255
    module_names: list[str] = field(default_factory=lambda: ["Orphan"])

    @property
    def started_pid(self) -> int:
        return self.process.pid


@dataclass
class _Workers:
    workers: list[PythonWorker]


def test_a_worker_that_outlives_the_forkserver_is_watched_by_its_pid(state_dir: Path) -> None:
    read_fd, write_fd = os.pipe()
    # The sentinel of a worker is ready from then on.
    os.close(write_fd)
    process = subprocess.Popen(["sleep", "60"])
    orphan = _Orphan(process, read_fd)
    watcher = WorkerWatcher(cast("WorkerSource", _Workers([cast("PythonWorker", orphan)])))

    with capture_logs() as logs:
        watcher.start()
        try:
            wait_until(lambda: any(e["event"] == FORKSERVER_DIED for e in logs), timeout=5)
            state = RunState.load(state_dir)
            assert state is not None and state.workers[0].exit is None
            assert _deaths(logs) == []

            process.kill()
            process.wait()
            wait_until(lambda: bool(_deaths(logs)), timeout=5)
        finally:
            watcher.stop()
            process.kill()
            process.wait()
            os.close(read_fd)

    [death] = _deaths(logs)
    assert (death["pid"], death["exit_code"], death["signal"]) == (process.pid, 255, None)
    assert "forkserver" in death["hint"]
    assert len([e for e in logs if e["event"] == FORKSERVER_DIED]) == 1
