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
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time
from typing import Any, ClassVar

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import SceneConfig, compose_scene, when_scene_modules_started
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
    pass


class _PoseSensorModule(Module, ABC):
    config: PoseSensorConfig
    dedicated_worker: ClassVar[bool] = True
    ready_when_started: ClassVar[bool] = False
    observations: In[WorldState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._queue: Queue[WorldState] = Queue(128)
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
        self._next_warning = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        # Rolling sensors need history, before the async handler's LATEST mailbox.
        self.register_disposable(Disposable(self.observations.subscribe(self._on_observations)))

        when_scene_modules_started(self, self._begin_scene, self._fail_scene)

    def _fail_scene(self, error: Exception) -> None:
        # A scene provider crashed before the scene was built: logged and kept in statistics(), as a worker failure is.
        logger.error("Simulated sensor has no scene", sensor=type(self).__name__, error=repr(error))
        with self._stats_lock:
            self._stats["error"] = repr(error)

    def _begin_scene(self, modules: list[Any]) -> None:
        if self._done.is_set():
            return
        try:
            self._configure(modules)
        except Exception as error:
            with self._stats_lock:
                self._stats["error"] = repr(error)
            raise

    def _configure(self, modules: list[Any]) -> None:
        if self._thread is not None:
            return
        scene = self.config.scene
        self._scene = (
            (UsdModel.from_file(scene) if isinstance(scene, Path) else scene)
            if scene is not None
            else compose_scene(modules, self.config)
        )
        self._start_sensor()

    def _start_sensor(self) -> None:
        with self._lifecycle_lock:
            if self._done.is_set() or self._thread is not None:
                return
            worker = threading.Thread(target=self._run, daemon=True)
            worker.start()
            self._thread = worker

    def _on_observations(self, sample: WorldState) -> None:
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
            self.open_sensor(self._scene)
            try:
                self.announce_ready()
                while not self._done.is_set():
                    try:
                        sample = self._queue.get(timeout=0.1)
                    except Empty:
                        continue
                    self.acquire(sample, latest=self._queue.empty())
            finally:
                self.close_sensor()
        except Exception as error:
            # Worker boundary: logged as an error (a scene that will not load fails loudly) and kept in statistics().
            logger.error(
                "Simulated sensor stopped",
                sensor=type(self).__name__,
                error=repr(error),
                exc_info=True,
            )
            with self._stats_lock:
                self._stats["error"] = repr(error)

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
            now = time.monotonic()
            if (
                key in ("dropped_inputs", "dropped_sweeps", "gaps", "overruns")
                and now >= self._next_warning
            ):
                logger.warning(
                    "Simulated sensor cannot keep up with its input or acquisition rate",
                    sensor=self.config.instance_name or type(self).__name__,
                    reason=key,
                    count=self._stats[key],
                )
                self._next_warning = now + 5.0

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
        self.interrupt_sensor()
        if worker is not None:
            worker.join(timeout=5)
            if worker.is_alive():
                raise RuntimeError("sensor worker did not stop")
        super().stop()
