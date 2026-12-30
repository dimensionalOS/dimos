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

"""Shared bounded input/lifecycle for independent camera and lidar modules."""

from abc import ABC, abstractmethod
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time
from typing import Any, ClassVar

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import STARTUP_LOG_DECIMALS
from dimos.sim2.description import SceneConfig, compose_scene, when_scene_modules_started
from dimos.sim2.devices import meeting
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def renderer_names(namespace: str, configured: str) -> set[str]:
    """A shared renderer may live beside a device or above its mount namespace."""
    if configured.startswith("/"):
        return {configured.lstrip("/")}
    names = {configured}
    while namespace:
        names.add(f"{namespace}/{configured}")
        namespace = namespace.rpartition("/")[0]
    return names


def watch_renderer(
    module: Module, configured: str, kind: str, bind: Callable[[RPCClient | None], None]
) -> None:
    """Validate the assigned renderer at startup and use its announced RPC address."""
    names = renderer_names(module.namespace, configured).intersection(
        module.config.deployed_modules
    )
    if not names:
        raise ValueError(f"no {kind} renderer named {configured!r}")
    if len(names) != 1:
        raise ValueError(f"ambiguous {kind} renderer, specify an absolute renderer_name")

    def receive(event: ModuleEvent) -> None:
        if event.name not in names:
            return
        if event.gone:
            bind(None)
        elif event.event == "module_started" and f"{kind}_statistics" in event.rpcs:
            bind(module.module_client(event))

    module.watch_modules(receive)


class PoseSensorConfig(SceneConfig):
    # Observations kept while acquisition is busy; the oldest is dropped past this. Raise it for a sensor that needs a longer pose history.
    observation_backlog: int = Field(default=128, gt=0)
    # Seconds stop() waits for the worker after interrupting it: raise it for a renderer that is slow to tear down, or None to wait however long it takes.
    stop_timeout: float | None = Field(default=5.0, gt=0)


class _PoseSensorModule(Module, ABC):
    config: PoseSensorConfig
    dedicated_worker: ClassVar[bool] = True
    ready_when_started: ClassVar[bool] = False
    observations: In[WorldState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # None wakes the worker to stop.
        self._queue: Queue[WorldState | None] = Queue(self.config.observation_backlog)
        self._done = threading.Event()
        self._thread: threading.Thread | None = None
        self._lifecycle_lock = threading.Lock()
        self._stats_lock = threading.Lock()
        self._stats: dict[str, Any] = {
            "acquisitions": 0,
            "dropped_inputs": 0,
            "gaps": 0,
            "overruns": 0,
            "error": "",
        }
        # The last reason warned about: a sensor that keeps falling behind warns once, not every frame.
        self._warned: str | None = None
        # Seconds from every scene provider starting to having the scene.
        self._scene_s = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        # Rolling sensors need history, before the async handler's LATEST mailbox.
        self.register_disposable(Disposable(self.observations.subscribe(self._on_observations)))

        when_scene_modules_started(self, self._begin_scene, self._fail)

    def _fail(self, error: BaseException) -> None:
        """Log ``error``, keep it in statistics() and report this module crashed, since start() has already returned."""
        logger.error(
            "Simulated sensor failed", sensor=type(self).__name__, error=repr(error), exc_info=True
        )
        with self._stats_lock:
            self._stats["error"] = repr(error)
        if not self._done.is_set():
            self._events.publish("module_crashed", error=error)

    def _begin_scene(self, modules: list[Any]) -> None:
        if self._done.is_set():
            return
        try:
            self._configure(modules)
        except Exception as error:
            self._fail(error)

    def _configure(self, modules: list[Any]) -> None:
        if self._thread is not None:
            return
        started = time.monotonic()
        scene = self.config.scene
        worlds = meeting(SimulatedWorldSpec, modules)
        if scene is not None:
            self._scene = UsdModel.from_file(scene) if isinstance(scene, Path) else scene
        elif len(worlds) == 1:
            # The simulator's own scene, so the poses it sends match it even when it was given one explicitly.
            self._scene = UsdModel.from_layer(worlds[0].get_world_usd())
        else:
            self._scene = compose_scene(modules, self.config)
        self._scene_s = time.monotonic() - started
        self._start_sensor()

    def _start_sensor(self) -> None:
        with self._lifecycle_lock:
            if self._done.is_set() or self._thread is not None:
                return
            worker = threading.Thread(target=self._run, daemon=True)
            worker.start()
            self._thread = worker

    def _on_observations(self, sample: WorldState | None) -> None:
        try:
            self._queue.put_nowait(sample)
        except Full:
            self.count("dropped_inputs")
            try:
                self._queue.get_nowait()
            except Empty:
                pass
            self._queue.put_nowait(sample)

    def _run(self) -> None:
        if self._done.is_set():
            return
        try:
            started = time.monotonic()
            self.open_sensor(self._scene)
            logger.info(
                "Simulated sensor opened",
                sensor=self.config.instance_name or type(self).__name__,
                scene_s=round(self._scene_s, STARTUP_LOG_DECIMALS),
                open_s=round(time.monotonic() - started, STARTUP_LOG_DECIMALS),
            )
            try:
                if self._done.is_set():
                    return
                self.announce_ready()
                while (sample := self._queue.get()) is not None and not self._done.is_set():
                    self.acquire(sample, latest=self._queue.empty())
            finally:
                self.close_sensor()
        except BaseException as error:
            # Worker boundary: a scene that will not load fails loudly, as a crash of this module (a native panic is a BaseException).
            if isinstance(error, (KeyboardInterrupt, SystemExit)):
                raise
            self._fail(error)

    @abstractmethod
    def open_sensor(self, scene: UsdModel) -> None:
        raise NotImplementedError

    @abstractmethod
    def acquire(self, sample: WorldState, *, latest: bool) -> None:
        raise NotImplementedError

    @abstractmethod
    def close_sensor(self) -> None:
        raise NotImplementedError

    def count(self, key: str) -> None:
        with self._stats_lock:
            self._stats[key] += 1
            if (
                key in ("dropped_inputs", "dropped_sweeps", "gaps", "overruns")
                and key != self._warned
            ):
                logger.warning(
                    "Simulated sensor cannot keep up with its input or acquisition rate",
                    sensor=self.config.instance_name or type(self).__name__,
                    reason=key,
                    count=self._stats[key],
                )
                self._warned = key

    @rpc
    def statistics(self) -> dict[str, Any]:
        with self._stats_lock:
            return dict(self._stats)

    def interrupt_sensor(self) -> None:
        """Wake an optional blocking native acquisition before joining its worker."""

    @rpc
    def stop(self) -> None:
        with self._lifecycle_lock:
            self._done.set()
            worker = self._thread
        # Each step runs even if an earlier one raises, so a failed interrupt or join still releases the module.
        with ExitStack() as cleanup:
            cleanup.callback(super().stop)
            if worker is not None:
                cleanup.callback(self._join, worker)
            self._on_observations(None)
            self.interrupt_sensor()

    def _join(self, worker: threading.Thread) -> None:
        worker.join(timeout=self.config.stop_timeout)
        if worker.is_alive():
            raise RuntimeError("sensor worker did not stop")
