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
import os
from pathlib import Path
import threading
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.coordination import python_worker
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.utils.testing.waiting import wait_until


class RecordedTeardown(Module):
    """Record every stop attempt, including concurrent calls that return immediately."""

    def __init__(self, record: str, **kwargs: Any) -> None:
        self._record = record
        self._stop_started = False
        self._stop_lock = threading.Lock()
        super().__init__(**kwargs)

    def _note(self, event: str) -> None:
        with open(self._record, "a") as record:
            record.write(f"{event} {os.getpid()}:{id(self)}\n")

    @rpc
    def build(self) -> None:
        self._note("build")

    @rpc
    def start(self) -> None:
        super().start()
        self._note("start")

    @rpc
    def stop(self) -> None:
        self._note("stop")
        with self._stop_lock:
            if self._stop_started:
                return
            self._stop_started = True
        super().stop()
        self._note("stopped")


class Companion(Module):
    """Keep the old worker alive after its recorded module is unloaded."""


class GatedStop(Module):
    """Its stop() says that it began, and returns once a file exists."""

    def __init__(self, began: str, finish: str, **kwargs: Any) -> None:
        self._began = Path(began)
        self._finish = Path(finish)
        super().__init__(**kwargs)

    @rpc
    def pid(self) -> int:
        return os.getpid()

    @rpc
    def stop(self) -> None:
        self._began.touch()
        wait_until(self._finish.exists, timeout=HUNG_TEST_TIMEOUT)
        super().stop()


class GatedBuild(Module):
    """If it is told to wait, its build() says that it began, and returns once a file exists."""

    def __init__(self, began: str, finish: str, wait: bool = False, **kwargs: Any) -> None:
        self._began = Path(began)
        self._finish = Path(finish)
        self._wait = wait
        super().__init__(**kwargs)

    @rpc
    def build(self) -> None:
        if self._wait:
            self._began.touch()
            wait_until(self._finish.exists, timeout=HUNG_TEST_TIMEOUT)


@pytest.fixture
def pool() -> Iterator[ThreadPoolExecutor]:
    with ThreadPoolExecutor(max_workers=2) as pool:
        yield pool


@pytest.fixture
def gate(tmp_path: Path) -> Path:
    """The file that a GatedStop waits for in its stop()."""
    return tmp_path / "finish-stop"


@pytest.fixture
def coordinator(gate: Path, pool: ThreadPoolExecutor) -> Iterator[ModuleCoordinator]:
    """Stopped before the pool joins its threads, so that no call of a test is left waiting."""
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=2, viewer="none"))
    coordinator.start()
    yield coordinator
    gate.touch()
    coordinator.stop()


@pytest.fixture
def client(coordinator: ModuleCoordinator) -> Iterator[CoordinatorRPC]:
    coordinator.start_rpc_service()
    client = CoordinatorRPC.connect(timeout=5)
    yield client
    client.stop()


def test_the_modules_are_listed_while_a_restart_waits_for_a_stop(
    coordinator: ModuleCoordinator, gate: Path, pool: ThreadPoolExecutor, tmp_path: Path
) -> None:
    began = tmp_path / "stop-began"
    coordinator.load_blueprint(GatedStop.blueprint(began=str(began), finish=str(gate)))
    restart = pool.submit(coordinator.restart_module, GatedStop, reload_source=False)
    wait_until(began.exists, timeout=HUNG_TEST_TIMEOUT)

    listed = pool.submit(coordinator.list_modules).result(timeout=5)

    assert [module.class_name for module in listed] == ["GatedStop"]
    gate.touch()
    restart.result(timeout=HUNG_TEST_TIMEOUT)


def test_a_restart_whose_stop_does_not_return_fails_and_can_be_repeated(
    coordinator: ModuleCoordinator, gate: Path, tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(python_worker, "WORKER_SHUTDOWN_TIMEOUT", 0.5)
    coordinator.load_blueprint(
        GatedStop.blueprint(began=str(tmp_path / "stop-began"), finish=str(gate))
    )
    first_worker = coordinator.get_instance(GatedStop).pid()

    with pytest.raises(TimeoutError, match="did not answer UndeployModuleRequest for GatedStop"):
        coordinator.restart_module(GatedStop, reload_source=False)

    # The module stays listed. Its worker was killed, so the next restart has nothing to stop.
    assert coordinator.list_module_names() == ["GatedStop"]
    coordinator.restart_module(GatedStop, reload_source=False)
    assert coordinator.get_instance(GatedStop).pid() != first_worker


def test_restart_stops_old_instance_once_before_replacement_build(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    record = tmp_path / "events"
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=1, viewer="none"))
    coordinator.start()
    try:
        coordinator.load_blueprint(
            autoconnect(
                RecordedTeardown.blueprint(record=str(record)), Companion.blueprint()
            ).solidify()
        )
        old_proxy = coordinator.get_instance(RecordedTeardown)
        stop_rpc = mocker.spy(old_proxy, "stop")

        coordinator.restart_module(RecordedTeardown, reload_source=False)
        stop_rpc.assert_not_called()
    finally:
        coordinator.stop()

    events = [line.split() for line in record.read_text().splitlines()]
    builds = [instance for event, instance in events if event == "build"]
    assert len(builds) == 2 and builds[0] != builds[1], events
    assert [event for event, instance in events if instance == builds[0]] == [
        "build",
        "start",
        "stop",
        "stopped",
    ], events
    assert ["stopped", builds[0]] in events[: events.index(["build", builds[1]])], events


def test_stop_reaches_the_other_workers_while_a_restart_call_waits(
    coordinator: ModuleCoordinator,
    client: CoordinatorRPC,
    gate: Path,
    pool: ThreadPoolExecutor,
    tmp_path: Path,
    mocker: MockerFixture,
) -> None:
    # How long a shutdown tries to get the pipe of a busy worker.
    mocker.patch.object(python_worker, "DEFAULT_THREAD_JOIN_TIMEOUT", 0.1)
    began, record = tmp_path / "stop-began", tmp_path / "events"
    # One worker for each of the two.
    coordinator.load_blueprint(
        autoconnect(
            GatedStop.blueprint(began=str(began), finish=str(gate)),
            RecordedTeardown.blueprint(record=str(record)),
        ).solidify()
    )
    restart = pool.submit(
        client.call,
        "restart_module_by_class_name",
        "GatedStop",
        reload_source=False,
        rpc_timeout=HUNG_TEST_TIMEOUT,
    )
    wait_until(began.exists, timeout=HUNG_TEST_TIMEOUT)

    stop = pool.submit(coordinator.stop)

    wait_until(lambda: "stopped " in record.read_text(), timeout=5)
    assert not restart.done()
    gate.touch()
    stop.result(timeout=HUNG_TEST_TIMEOUT)
    with pytest.raises(RuntimeError, match="WorkerManager is closed"):
        restart.result(timeout=HUNG_TEST_TIMEOUT)


def test_a_restart_call_that_waits_for_a_build_ends_when_the_coordinator_stops(
    coordinator: ModuleCoordinator,
    client: CoordinatorRPC,
    gate: Path,
    pool: ThreadPoolExecutor,
    tmp_path: Path,
) -> None:
    began = tmp_path / "build-began"
    coordinator.load_blueprint(GatedBuild.blueprint(began=str(began), finish=str(gate)))
    restart = pool.submit(
        client.call,
        "restart_module_by_name",
        "gatedbuild",
        reload_source=False,
        config={"wait": True},
        rpc_timeout=HUNG_TEST_TIMEOUT,
    )
    wait_until(began.exists, timeout=HUNG_TEST_TIMEOUT)

    stop = pool.submit(coordinator.stop)

    # The build() still waits, and its worker exits after it.
    with pytest.raises(RuntimeError, match="The coordinator is stopping"):
        restart.result(timeout=HUNG_TEST_TIMEOUT)
    gate.touch()
    stop.result(timeout=HUNG_TEST_TIMEOUT)


def test_no_change_begins_once_the_coordinator_stops(coordinator: ModuleCoordinator) -> None:
    coordinator.load_blueprint(Companion.blueprint())
    coordinator.stop()

    with pytest.raises(RuntimeError, match="The coordinator is stopping"):
        coordinator.restart_module(Companion, reload_source=False)


@pytest.mark.parametrize("rpc_name", [None, "shared-alias"])
def test_companion_stack_lifecycle_calls_reach_only_its_own_module(
    tmp_path: Path, rpc_name: str | None
) -> None:
    first_record = tmp_path / "first"
    second_record = tmp_path / "second"
    with ModuleCoordinator(g=GlobalConfig(n_workers=1, viewer="none")) as first:
        first.start_rpc_service()
        first.load_blueprint(
            RecordedTeardown.blueprint(record=str(first_record), rpc_name=rpc_name)
        )
        with ModuleCoordinator(
            g=GlobalConfig(n_workers=1, viewer="none", serve_coordinator_rpc=False)
        ) as second:
            second.start_rpc_service()
            second.load_blueprint(
                RecordedTeardown.blueprint(record=str(second_record), rpc_name=rpc_name)
            )
            assert [line.split()[0] for line in first_record.read_text().splitlines()] == [
                "build",
                "start",
            ]
            second.get_instance(RecordedTeardown).stop()
            wait_until(lambda: "stopped " in second_record.read_text(), timeout=5)

        first.get_instance(RecordedTeardown).build()
        assert [line.split()[0] for line in first_record.read_text().splitlines()] == [
            "build",
            "start",
            "build",
        ]
