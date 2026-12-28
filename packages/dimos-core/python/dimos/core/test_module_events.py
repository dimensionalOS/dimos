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
import os
import queue
import signal

import pytest

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.core.module_events import (
    ModuleEvent,
    ModuleEventPublisher,
    ModuleEventWatcher,
    run_namespace,
)
from dimos.utils.safe_thread_map import ExceptionGroup
from dimos.utils.testing.waiting import wait_until

Events = queue.Queue[ModuleEvent]
Watch = Callable[[str], Events]

# Covers the wait for the last event of a publisher that went.
EVENT_TIMEOUT_S = 10.0


class Steady(Module):
    pass


class FailsToStart(Module):
    @rpc
    def start(self) -> None:
        raise RuntimeError("no camera")


class ReadyLater(Module):
    ready_when_started = False

    @rpc
    def warm_up(self) -> None:
        self.announce_ready()


@pytest.fixture
def coordinator() -> Iterator[ModuleCoordinator]:
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=0, viewer="none"))
    coordinator.start()
    yield coordinator
    coordinator.stop()


@pytest.fixture
def watch() -> Iterator[Watch]:
    """Start a watcher on a namespace and return the queue its events go to."""
    watchers: list[ModuleEventWatcher] = []

    def start(namespace: str) -> Events:
        events: Events = queue.Queue()
        watchers.append(ModuleEventWatcher(events.put, namespace))
        watchers[-1].start()
        return events

    yield start
    for watcher in watchers:
        watcher.stop()


def _watch_run(coordinator: ModuleCoordinator, module: type[Module], watch: Watch) -> Events:
    return watch(run_namespace(coordinator.get_instance(module).remote_name))


def _next(events: Events, count: int) -> list[tuple[str, str]]:
    return [
        (event.event, event.name)
        for event in [events.get(timeout=EVENT_TIMEOUT_S) for _ in range(count)]
    ]


def test_a_watcher_that_joins_late_gets_the_events_of_a_running_module(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    coordinator.load_module(Steady)
    address = coordinator.get_instance(Steady).remote_name

    events = _watch_run(coordinator, Steady, watch)

    started = events.get(timeout=EVENT_TIMEOUT_S)
    assert (started.event, started.name, started.rpc_name) == ("module_started", "Steady", address)
    assert "get_skills" in started.rpcs
    assert _next(events, 1) == [("module_ready", "Steady")]


def test_a_module_that_is_unloaded_says_it_stopped(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    coordinator.load_module(Steady)
    events = _watch_run(coordinator, Steady, watch)
    _next(events, 2)

    coordinator.unload_module(Steady)

    assert _next(events, 1) == [("module_stopped", "Steady")]


def test_a_restarted_module_stops_and_starts_again(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    coordinator.load_module(Steady)
    events = _watch_run(coordinator, Steady, watch)
    running = _next(events, 2)

    coordinator.restart_module(Steady, reload_source=False)

    assert _next(events, 3) == [("module_stopped", "Steady"), *running]


def test_a_module_whose_process_dies_is_reported_as_crashed(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    coordinator.load_module(Steady)
    events = _watch_run(coordinator, Steady, watch)
    # A watcher only reports the end of a module it has heard from.
    _next(events, 2)
    (worker,) = coordinator._managers["python"].workers

    os.kill(worker.started_pid, signal.SIGKILL)

    crashed = events.get(timeout=EVENT_TIMEOUT_S)
    assert (crashed.event, crashed.name) == ("module_crashed", "Steady")
    assert crashed.error == "The module went away without stopping"


def test_a_module_restarted_after_its_process_died_is_not_reported_as_crashed(
    watch: Watch,
) -> None:
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=2, viewer="none"))
    coordinator.start()
    try:
        coordinator.load_module(Steady)
        coordinator.load_module(ReadyLater)
        events = _watch_run(coordinator, Steady, watch)
        _next(events, 3)
        workers = {
            name: worker
            for worker in coordinator._managers["python"].workers
            for name in worker.module_names
        }

        os.kill(workers["Steady"].started_pid, signal.SIGKILL)
        # A restart needs the exit code of the dead worker, which comes a moment later.
        wait_until(lambda: workers["Steady"].has_exited, timeout=EVENT_TIMEOUT_S, interval=0.01)
        coordinator.restart_module(Steady, reload_source=False)
        # The report of this death is due after the one that a restart made obsolete.
        os.kill(workers["ReadyLater"].started_pid, signal.SIGKILL)

        after_the_kill = _next(events, 3)
    finally:
        coordinator.stop()
    assert after_the_kill == [
        ("module_started", "Steady"),
        ("module_ready", "Steady"),
        ("module_crashed", "ReadyLater"),
    ]


def test_a_start_that_raises_is_published_with_its_error(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    with pytest.raises(ExceptionGroup, match="safe_thread_map failed"):
        coordinator.load_module(FailsToStart)

    crashed = _watch_run(coordinator, FailsToStart, watch).get(timeout=EVENT_TIMEOUT_S)

    assert (crashed.event, crashed.name) == ("module_crashed", "FailsToStart")
    assert crashed.error == "RuntimeError: no camera"
    assert crashed.traceback.startswith("Traceback")


def test_a_module_can_say_it_is_ready_after_it_started(
    coordinator: ModuleCoordinator, watch: Watch
) -> None:
    coordinator.load_module(ReadyLater)
    coordinator.load_module(Steady)
    events = _watch_run(coordinator, ReadyLater, watch)

    coordinator.get_instance(ReadyLater).warm_up()

    names = _next(events, 4)
    assert [event for event, name in names if name == "ReadyLater"] == [
        "module_started",
        "module_ready",
    ]


def test_a_watcher_gets_only_the_modules_under_its_namespace(watch: Watch) -> None:
    other = ModuleEventPublisher("camera", "runs/other/modules/camera", ["start"])
    mine = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    events = watch(run_namespace("runs/mine/modules/planner"))
    try:
        other.publish("module_started")
        mine.publish("module_started")
        mine.publish("module_ready")

        got = [events.get(timeout=EVENT_TIMEOUT_S) for _ in range(2)]
    finally:
        other.close()
        mine.close()
    assert [(event.event, event.rpc_name) for event in got] == [
        ("module_started", "runs/mine/modules/camera"),
        ("module_ready", "runs/mine/modules/camera"),
    ]
