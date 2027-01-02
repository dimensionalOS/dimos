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

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
import os
import queue
import signal
import threading

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.module_events import (
    ModuleEvent,
    ModuleEventPublisher,
    ModuleEventWatcher,
    SkillInfo,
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


class Gated(Module):
    """Its start() returns only once the gate is open."""

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._gate = threading.Event()

    @rpc
    def start(self) -> None:
        super().start()
        self._gate.wait(EVENT_TIMEOUT_S)

    @rpc
    def open_gate(self) -> None:
        self._gate.set()


class WaitsForAll(Module):
    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._all_started = threading.Event()
        self._all_ready = threading.Event()
        self._steady_ready = threading.Event()

    @rpc
    def start(self) -> None:
        super().start()
        self.when_modules_started(self._all_started.set)
        self.when_modules_ready(self._all_ready.set)
        self.when_modules_ready(self._steady_ready.set, names=["Steady"])

    @rpc
    def all_started(self) -> bool:
        return self._all_started.is_set()

    @rpc
    def all_ready(self) -> bool:
        return self._all_ready.is_set()

    @rpc
    def steady_ready(self) -> bool:
        return self._steady_ready.is_set()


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


def test_a_module_restarted_after_its_process_died_is_not_reported_as_crashed() -> None:
    events: Events = queue.Queue()
    restarted = threading.Event()

    def hold_at_the_ready(event: ModuleEvent) -> None:
        events.put(event)
        if (event.event, event.name) == ("module_ready", "ReadyLater"):
            # A restart can take longer than a watcher waits before it reports a death,
            # so this one learns of the death once the module has started again.
            restarted.wait()

    namespace = "runs/restarted/modules"
    coordinator = ModuleCoordinator(
        g=GlobalConfig(n_workers=2, viewer="none"), module_rpc_namespace=namespace
    )
    watcher = ModuleEventWatcher(hold_at_the_ready, namespace)
    coordinator.start()
    watcher.start()
    try:
        coordinator.load_module(Steady)
        coordinator.load_module(ReadyLater)
        _next(events, 3)
        workers = {
            name: worker
            for worker in coordinator._managers["python"].workers
            for name in worker.module_names
        }
        coordinator.get_instance(ReadyLater).warm_up()
        _next(events, 1)

        os.kill(workers["Steady"].started_pid, signal.SIGKILL)
        # A restart needs the exit code of the dead worker, which comes a moment later.
        wait_until(lambda: workers["Steady"].has_exited, timeout=EVENT_TIMEOUT_S, interval=0.01)
        coordinator.restart_module(Steady, reload_source=False)
        restarted.set()
        # The report of this death is due after the one that a restart made obsolete.
        os.kill(workers["ReadyLater"].started_pid, signal.SIGKILL)

        after_the_kill = _next(events, 3)
    finally:
        restarted.set()
        watcher.stop()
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


def test_a_watcher_can_follow_one_module_by_its_rpc_address(watch: Watch) -> None:
    lidar = ModuleEventPublisher("lidar", "runs/mine/modules/lidar", ["start"])
    camera = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    events = watch("runs/mine/modules/camera")
    try:
        lidar.publish("module_started")
        camera.publish("module_started")
        camera.publish("module_ready")

        got = _next(events, 2)
    finally:
        lidar.close()
        camera.close()
    assert got == [("module_started", "camera"), ("module_ready", "camera")]


def test_an_event_has_the_rpc_address_when_the_domain_is_named_like_the_events_key(
    watch: Watch, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "domain_id", "my_module_events")
    camera = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    events = watch("runs/mine/modules")
    try:
        camera.publish("module_started")

        started = events.get(timeout=EVENT_TIMEOUT_S)
    finally:
        camera.close()
    assert started.rpc_name == "runs/mine/modules/camera"


def test_a_late_watcher_learns_of_a_module_however_often_it_said_ready(watch: Watch) -> None:
    camera = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    try:
        camera.publish("module_started", skills=[SkillInfo("Camera", "snap", "{}")])
        for _ in range(3):
            camera.publish("module_ready")

        events = watch("runs/mine/modules")
        started = events.get(timeout=EVENT_TIMEOUT_S)
        ready = events.get(timeout=EVENT_TIMEOUT_S)
    finally:
        camera.close()
    assert (started.event, [skill.func_name for skill in started.skills]) == (
        "module_started",
        ["snap"],
    )
    # Only the last ready came, so the stop is next.
    assert [ready.event, *_next(events, 1)] == ["module_ready", ("module_stopped", "camera")]


def test_a_start_that_fails_where_another_module_stopped_is_reported(watch: Watch) -> None:
    first = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    second = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    events = watch("runs/mine/modules")
    try:
        first.publish("module_started")
        first.close()
        before = _next(events, 2)

        second.publish("module_crashed", error=RuntimeError("no camera"))

        crashed = events.get(timeout=EVENT_TIMEOUT_S)
    finally:
        first.close()
        second.close()
    assert before == [("module_started", "camera"), ("module_stopped", "camera")]
    assert (crashed.event, crashed.error) == ("module_crashed", "RuntimeError: no camera")


def test_nothing_is_delivered_once_a_watcher_is_stopped() -> None:
    camera = ModuleEventPublisher("camera", "runs/mine/modules/camera", ["start"])
    delivered: list[str] = []
    stopped = threading.Event()

    def stop_at_the_first(event: ModuleEvent) -> None:
        delivered.append(event.event)
        watcher.stop()
        stopped.set()

    watcher = ModuleEventWatcher(stop_at_the_first, "runs/mine/modules")
    try:
        # A watcher that joins late has the start and the ready of the module to deliver.
        camera.publish("module_started")
        camera.publish("module_ready")
        watcher.start()

        assert stopped.wait(EVENT_TIMEOUT_S)
    finally:
        camera.close()
        # From this thread the stop waits for the watcher's thread, so nothing can follow.
        watcher.stop()
    assert delivered == ["module_started"]


def test_a_module_is_told_once_every_module_deployed_with_it_has_started(watch: Watch) -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(n_workers=0, viewer="none"), module_rpc_namespace="runs/gated/modules"
    )
    coordinator.start()
    events = watch("runs/gated/modules")
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            loading = pool.submit(
                coordinator.load_blueprint, autoconnect(Gated.blueprint(), WaitsForAll.blueprint())
            )
            assert _next(events, 2) == [
                ("module_started", "WaitsForAll"),
                ("module_ready", "WaitsForAll"),
            ]
            waiting = coordinator.get_instance(WaitsForAll)
            told_early = waiting.all_started()

            coordinator.get_instance(Gated).open_gate()
            loading.result(timeout=EVENT_TIMEOUT_S)

            wait_until(waiting.all_started, timeout=EVENT_TIMEOUT_S, interval=0.01)
        finally:
            coordinator.stop()
    assert told_early is False


def test_a_module_is_told_once_the_modules_it_waits_on_are_ready(watch: Watch) -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(n_workers=0, viewer="none"), module_rpc_namespace="runs/ready/modules"
    )
    coordinator.start()
    try:
        coordinator.load_blueprint(
            autoconnect(ReadyLater.blueprint(), Steady.blueprint(), WaitsForAll.blueprint())
        )
        waiting = coordinator.get_instance(WaitsForAll)
        # Waiting on Steady alone, it is told while ReadyLater is not ready yet.
        wait_until(waiting.steady_ready, timeout=EVENT_TIMEOUT_S, interval=0.01)
        told_early = waiting.all_ready()

        coordinator.get_instance(ReadyLater).warm_up()

        wait_until(waiting.all_ready, timeout=EVENT_TIMEOUT_S, interval=0.01)
    finally:
        coordinator.stop()
    assert told_early is False
