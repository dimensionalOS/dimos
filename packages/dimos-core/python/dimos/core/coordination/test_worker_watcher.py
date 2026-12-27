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
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import errno
from multiprocessing.connection import wait
import multiprocessing.forkserver
import os
from pathlib import Path
import signal
import subprocess
import threading
from typing import Any, cast

import pytest
from pytest_mock import MockerFixture
from structlog.testing import capture_logs

from dimos.core.coordination import python_worker
from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.test_worker import SimpleModule
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.coordination.worker_watcher import (
    FORKSERVER_DIED,
    STATE_NOT_WRITTEN,
    WORKER_DIED,
    WorkerWatcher,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.modules.faults import SlowStop
from dimos.core.run_state import RunState, WorkerState
from dimos.utils.testing.waiting import wait_until


class DiesInInit(Module):
    def __init__(self, **kwargs: Any) -> None:
        os._exit(3)


@pytest.fixture
def state_dir(tmp_path: Path, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.delenv("DIMOS_RUN_LOG_DIR", raising=False)
    mocker.patch("dimos.core.coordination.worker_watcher.get_run_log_dir", return_value=tmp_path)
    # A new worker is watched from the next look on.
    mocker.patch("dimos.core.coordination.worker_watcher.POLL_PERIOD_S", 0.05)
    return tmp_path


@pytest.fixture
def manager(state_dir: Path) -> Iterator[WorkerManagerPython]:
    manager = WorkerManagerPython(GlobalConfig(n_workers=0))
    try:
        yield manager
    finally:
        manager.stop()


@pytest.fixture
def unwatched_worker(
    manager: WorkerManagerPython, state_dir: Path, mocker: MockerFixture
) -> Iterator[PythonWorker]:
    """A worker of a manager whose watcher looked once, and does not look again by itself."""
    mocker.patch("dimos.core.coordination.worker_watcher.POLL_PERIOD_S", 60)
    manager.start()
    _wait_for_workers(state_dir, [])
    manager.add_workers(1)
    [worker] = manager.workers
    yield worker


def _deaths(logs: list[Any]) -> list[Any]:
    return [entry for entry in logs if entry["event"] == WORKER_DIED]


def _listed(state_dir: Path) -> list[WorkerState] | None:
    states = RunState.load_all(state_dir)
    return states[0].workers if states else None


def _wait_for_workers(state_dir: Path, expected: list[WorkerState]) -> None:
    wait_until(
        lambda: _listed(state_dir) == expected,
        timeout=5,
        message=f"The state file does not list {expected}",
    )


def _kill(worker: PythonWorker) -> None:
    os.kill(worker.started_pid, signal.SIGKILL)
    assert wait([worker.sentinel], timeout=5)


def test_worker_state_stays_in_the_coordinators_log_directory(
    manager: WorkerManagerPython, state_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    current = state_dir / "current"
    current.mkdir()
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", str(current))
    manager.start()
    monkeypatch.delenv("DIMOS_RUN_LOG_DIR")
    _wait_for_workers(current, [])
    manager.stop()
    assert _listed(state_dir) is None


def test_a_killed_worker_is_logged_and_listed(
    manager: WorkerManagerPython, state_dir: Path, request: pytest.FixtureRequest
) -> None:
    proxy = manager.deploy(SimpleModule, global_config, {"instance_name": "left/counter"})
    request.addfinalizer(proxy.stop_rpc_client)
    [worker] = manager.workers
    running = WorkerState(id=worker.worker_id, pid=worker.started_pid, modules=["left/counter"])
    _wait_for_workers(state_dir, [running])

    with capture_logs() as logs:
        os.kill(worker.started_pid, signal.SIGKILL)
        # The file is written after the record.
        wait_until(lambda: _listed(state_dir) != [running], timeout=5)
    with pytest.raises(BrokenPipeError):
        worker.deploy_module(SimpleModule, kwargs={"instance_name": "never-deployed"})
    assert worker.instance_names == ["left/counter"]

    [death] = _deaths(logs)
    assert "OOM killer" in death.pop("hint")
    assert death == {
        "event": WORKER_DIED,
        "log_level": "error",
        "worker_id": worker.worker_id,
        "pid": worker.started_pid,
        "exit_code": -signal.SIGKILL,
        "signal": "SIGKILL",
        "modules": ["left/counter"],
    }
    [listed] = _listed(state_dir) or []
    assert listed.exit is not None
    assert (listed.exit.code, listed.exit.signal) == (-signal.SIGKILL, "SIGKILL")
    assert listed.model_copy(update={"exit": None}) == running


def test_a_worker_killed_for_a_missed_deadline_is_logged_with_the_reason(
    manager: WorkerManagerPython,
    state_dir: Path,
    mocker: MockerFixture,
    request: pytest.FixtureRequest,
) -> None:
    mocker.patch.object(python_worker, "WORKER_SHUTDOWN_TIMEOUT", 0.5)
    proxy = manager.deploy(SlowStop, global_config, {"stop_seconds": 1e6})
    request.addfinalizer(proxy.stop_rpc_client)

    with capture_logs() as logs:
        with pytest.raises(TimeoutError, match="was killed"):
            manager.undeploy(proxy)
        wait_until(lambda: bool(_deaths(logs)), timeout=5)

    [death] = _deaths(logs)
    assert (death["signal"], death["modules"]) == ("SIGKILL", ["SlowStop"])
    assert death["hint"] == (
        "The coordinator killed it: no answer to UndeployModuleRequest for SlowStop within 0.5 s"
    )
    # The worker stays, and is listed as dead, until its module is unloaded.
    wait_until(lambda: any(worker.exit for worker in _listed(state_dir) or []), timeout=5)
    [listed] = _listed(state_dir) or []
    assert listed.modules == ["SlowStop"]


def test_an_exit_that_was_asked_for_is_not_a_death(
    manager: WorkerManagerPython, state_dir: Path, request: pytest.FixtureRequest
) -> None:
    with capture_logs() as logs:
        first = manager.deploy(SimpleModule, global_config, {})
        request.addfinalizer(first.stop_rpc_client)
        _wait_for_workers(
            state_dir,
            [
                WorkerState(id=worker.worker_id, pid=worker.started_pid, modules=["SimpleModule"])
                for worker in manager.workers
            ],
        )
        # Its worker is left empty, and is shut down.
        manager.undeploy(first)
        _wait_for_workers(state_dir, [])

        second = manager.deploy(SimpleModule, global_config, {})
        request.addfinalizer(second.stop_rpc_client)
        manager.stop()

    assert _deaths(logs) == []


def test_a_worker_that_died_since_the_last_look_is_logged_at_stop(
    manager: WorkerManagerPython, unwatched_worker: PythonWorker
) -> None:
    # Not SIGTERM, on which a worker stops its modules and exits with 0.
    os.kill(unwatched_worker.started_pid, signal.SIGUSR1)
    assert wait([unwatched_worker.sentinel], timeout=5)

    with capture_logs() as logs:
        manager.stop()

    [death] = _deaths(logs)
    assert (death["worker_id"], death["signal"]) == (unwatched_worker.worker_id, "SIGUSR1")
    assert "hint" not in death


def test_a_dead_worker_is_logged_before_its_module_is_undeployed(
    manager: WorkerManagerPython, unwatched_worker: PythonWorker, request: pytest.FixtureRequest
) -> None:
    proxy = manager.deploy(SimpleModule, global_config, {})
    request.addfinalizer(proxy.stop_rpc_client)
    _kill(unwatched_worker)

    with capture_logs() as logs:
        # What a restart of the module does first. The dead worker leaves the manager here.
        manager.undeploy(proxy)
        manager.stop()

    assert manager.workers == []
    [death] = _deaths(logs)
    assert (death["worker_id"], death["signal"]) == (unwatched_worker.worker_id, "SIGKILL")
    assert death["modules"] == ["SimpleModule"]


@pytest.mark.parametrize("sent", [False, True], ids=["before_send", "in_constructor"])
def test_worker_death_during_a_deploy_only_names_a_sent_module(
    manager: WorkerManagerPython,
    state_dir: Path,
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
    sent: bool,
) -> None:
    manager.start()
    manager.add_workers(1)
    [worker] = manager.workers
    watcher = manager._watcher
    assert watcher is not None
    assert worker._conn is not None
    send = worker._conn.send_bytes
    reporting = mocker.spy(watcher, "_report")

    def send_during_exit(payload: bytes) -> None:
        if sent:
            send(payload)
        else:
            _kill(worker)
        # Take the exit snapshot while the sender still holds the request.
        wait_until(lambda: reporting.called, timeout=5)
        if not sent:
            send(payload)

    with capture_logs() as logs, monkeypatch.context() as patch:
        patch.setattr(worker._conn, "send_bytes", send_during_exit)
        with pytest.raises(EOFError if sent else BrokenPipeError):
            manager.deploy(DiesInInit, global_config, {})
        wait_until(lambda: bool(_deaths(logs)), timeout=5)

    [death] = _deaths(logs)
    expected = ["DiesInInit"] if sent else []
    assert death["modules"] == expected
    assert death["exit_code"] == (3 if sent else -signal.SIGKILL)
    wait_until(lambda: any(worker.exit for worker in _listed(state_dir) or []), timeout=5)
    [listed] = _listed(state_dir) or []
    assert listed.modules == expected


def test_exit_during_a_deployment_rejection_excludes_the_rejected_module(
    manager: WorkerManagerPython, mocker: MockerFixture
) -> None:
    manager.start()
    manager.add_workers(1)
    [worker] = manager.workers
    worker.deploy_module(SimpleModule, kwargs={"instance_name": "working"})
    assert manager._watcher is not None
    reporting = mocker.spy(manager._watcher, "_report")
    decode = python_worker.decode

    def exit_before_processing(reply: bytes) -> Any:
        response = decode(reply)
        if response.error:
            _kill(worker)
            wait_until(lambda: reporting.called, timeout=5)
        return response

    mocker.patch.object(python_worker, "decode", side_effect=exit_before_processing)
    with capture_logs() as logs:
        with pytest.raises(RuntimeError, match="Failed to deploy module"):
            worker.deploy_module(
                SimpleModule, kwargs={"instance_name": "invalid", "no_such_setting": 1}
            )
        wait_until(lambda: bool(_deaths(logs)), timeout=5)
    assert _deaths(logs)[0]["modules"] == ["working"]


def test_a_failed_deploy_leaves_no_module_name() -> None:
    worker = PythonWorker()
    worker.start_process()
    try:
        with pytest.raises(RuntimeError, match="Failed to deploy module"):
            worker.deploy_module(SimpleModule, kwargs={"no_such_setting": 1})

        assert worker.instance_names == []
    finally:
        worker.shutdown()


def test_starting_a_worker_leaves_the_exit_code_of_another_alone(mocker: MockerFixture) -> None:
    dead, other = PythonWorker(), PythonWorker()
    dead.start_process()
    try:
        _kill(dead)
        read_signed = multiprocessing.forkserver.read_signed
        reading = threading.Event()
        contended = threading.Event()
        lock = python_worker._exit_code_lock

        def acquire() -> None:
            if not lock.acquire(blocking=False):
                contended.set()
                lock.acquire()

        def read_during_start(fd: int) -> int:
            # Keep the exit code in the pipe until startup tries to take the same lock.
            if fd == dead.sentinel:
                reading.set()
                assert contended.wait(timeout=5)
            return read_signed(fd)

        observed = mocker.patch.object(python_worker, "_exit_code_lock")
        observed.__enter__.side_effect = acquire
        observed.__exit__.side_effect = lambda *_: lock.release()
        mocker.patch("multiprocessing.forkserver.read_signed", side_effect=read_during_start)
        with ThreadPoolExecutor(max_workers=1) as pool:
            code = pool.submit(lambda: dead.exit_code)
            assert reading.wait(timeout=5)
            # Python looks at every other process when it starts one.
            other.start_process()
            assert code.result(timeout=5) == -signal.SIGKILL
    finally:
        dead.shutdown()
        other.shutdown()


@dataclass(eq=False)
class _Orphan:
    """What a worker looks like once the forkserver died: an exit code, and a process that runs."""

    process: subprocess.Popen[bytes]
    sentinel: int
    worker_id: int = 7
    exit_code: int = 255
    kill_reason: str | None = None
    instance_names: list[str] = field(default_factory=lambda: ["orphan"])

    @property
    def started_pid(self) -> int:
        return self.process.pid


def test_a_worker_that_outlives_the_forkserver_is_watched_by_its_pid(state_dir: Path) -> None:
    read_fd, write_fd = os.pipe()
    # The sentinel of a worker is ready from then on.
    os.close(write_fd)
    process = subprocess.Popen(["sleep", "60"])
    orphan = _Orphan(process, read_fd)
    watcher = WorkerWatcher(lambda: [cast("PythonWorker", orphan)])

    with capture_logs() as logs:
        watcher.start()
        try:
            wait_until(
                lambda: any(record["event"] == FORKSERVER_DIED for record in logs), timeout=5
            )
            _wait_for_workers(state_dir, [WorkerState(id=7, pid=process.pid, modules=["orphan"])])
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
    assert len([record for record in logs if record["event"] == FORKSERVER_DIED]) == 1


def test_a_state_file_that_could_not_be_written_is_written_later(
    state_dir: Path, mocker: MockerFixture
) -> None:
    disk_full = True
    real_save = RunState.save

    def save_unless_full(state: RunState, log_dir: Path) -> None:
        if disk_full:
            raise OSError(errno.ENOSPC, "No space left on device")
        real_save(state, log_dir)

    save = mocker.patch.object(RunState, "save", autospec=True, side_effect=save_unless_full)
    watcher = WorkerWatcher(lambda: [])

    with capture_logs() as logs:
        watcher.start()
        try:
            wait_until(lambda: save.call_count >= 3, timeout=5)
            assert _listed(state_dir) is None
            disk_full = False
            _wait_for_workers(state_dir, [])
        finally:
            watcher.stop()

    assert len([record for record in logs if record["event"] == STATE_NOT_WRITTEN]) == 1


def test_a_fragment_of_a_hosted_run_keeps_its_own_state_file(
    state_dir: Path, mocker: MockerFixture
) -> None:
    mocker.patch("dimos.core.coordination.worker_watcher.state_host", return_value="host-a")
    watcher = WorkerWatcher(lambda: [])

    watcher.start()
    watcher.stop()

    assert [path.name for path in state_dir.iterdir()] == ["state-host-a.json"]
    assert RunState.load_all(state_dir) == [RunState(host="host-a")]


def test_a_stalled_state_write_cannot_hold_up_worker_shutdown(
    manager: WorkerManagerPython, state_dir: Path, mocker: MockerFixture
) -> None:
    saving, release = threading.Event(), threading.Event()
    real_save = RunState.save

    def save(state: RunState, log_dir: Path) -> None:
        if state.workers:
            saving.set()
            assert release.wait(timeout=10.0)
        real_save(state, log_dir)

    mocker.patch.object(RunState, "save", autospec=True, side_effect=save)
    mocker.patch("dimos.core.coordination.worker_watcher.DEFAULT_THREAD_JOIN_TIMEOUT", 0.1)
    manager.start()
    manager.add_workers(1)
    [worker] = manager.workers
    watcher = manager._watcher
    assert watcher is not None
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            assert saving.wait(timeout=5.0)
            _kill(worker)
            pool.submit(manager.stop).result(timeout=5.0)
            assert worker.pid is None
        finally:
            release.set()
            watcher._thread.join(timeout=5.0)
    assert not watcher._thread.is_alive()
    [listed] = _listed(state_dir) or []
    assert listed.pid == worker.started_pid
    assert listed.exit is not None and listed.exit.signal == "SIGKILL"


def test_workers_receive_shutdown_before_waiting_for_the_last_write(
    manager: WorkerManagerPython, unwatched_worker: PythonWorker, mocker: MockerFixture
) -> None:
    watcher = manager._watcher
    assert watcher is not None
    joined: list[bool] = []
    join = watcher._thread.join

    def wait_for_state(timeout: float) -> None:
        joined.append(unwatched_worker.pid is None)
        join(timeout=timeout)

    mocker.patch.object(watcher._thread, "join", side_effect=wait_for_state)
    manager.stop()
    assert joined == [True]


def test_dead_workers_blocked_send_cannot_hold_up_healthy_worker_shutdown(
    manager: WorkerManagerPython, mocker: MockerFixture
) -> None:
    manager.start()
    manager.add_workers(2)
    dead, healthy = manager.workers
    assert dead._conn is not None
    blocked, resume = threading.Event(), threading.Event()

    def stalled_send(payload: bytes) -> None:
        blocked.set()
        assert resume.wait(10)
        raise BrokenPipeError

    mocker.patch.object(dead._conn, "send_bytes", side_effect=stalled_send)
    mocker.patch.object(python_worker, "DEFAULT_THREAD_JOIN_TIMEOUT", 0.1)
    with ThreadPoolExecutor(max_workers=2) as pool:
        deployment = pool.submit(dead.deploy_module, SimpleModule)
        try:
            assert blocked.wait(5)
            _kill(dead)
            pool.submit(manager.stop).result(timeout=5)
            assert healthy.pid is None
        finally:
            resume.set()
        with pytest.raises(BrokenPipeError):
            deployment.result(timeout=5)
