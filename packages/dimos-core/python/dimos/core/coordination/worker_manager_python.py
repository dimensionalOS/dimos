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

from __future__ import annotations

from collections.abc import Iterable
import threading
from typing import TYPE_CHECKING, Any
from uuid import uuid4

from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.worker_watcher import WorkerWatcher
from dimos.core.global_config import GlobalConfig
from dimos.core.module import ModuleBase, ModuleSpec
from dimos.core.resource_monitor.logger import RESOURCE_STATS_TOPIC
from dimos.core.rpc_client import ModuleProxyProtocol, RPCClient
from dimos.utils.logging_config import setup_logger
from dimos.utils.safe_thread_map import safe_thread_map

if TYPE_CHECKING:
    from dimos.core.resource_monitor.monitor import StatsMonitor

logger = setup_logger()


class WorkerManagerPython:
    deployment_identifier: str = "python"

    def __init__(self, g: GlobalConfig, *, module_rpc_namespace: str | None = None) -> None:
        self._cfg = g
        # Each coordinator owns its worker pool, including dynamically loaded modules.
        self._module_rpc_namespace = module_rpc_namespace or f"runs/{uuid4().hex}/modules"
        self._n_workers = g.n_workers
        self._workers: list[PythonWorker] = []
        self._pool_lock = threading.Lock()
        self._closed = False
        self._started = False
        self._console_off = False
        self._stats_monitor: StatsMonitor | None = None
        self._watcher: WorkerWatcher | None = None

    def start(self) -> None:
        with self._pool_lock:
            if self._closed:
                raise RuntimeError("WorkerManager is closed")
            self._start()

    def _start(self) -> None:
        if self._started:
            return
        self._started = True
        for _ in range(self._n_workers):
            worker = PythonWorker()
            worker.start_process()
            self._workers.append(worker)
        logger.info("Worker pool started.", n_workers=self._n_workers)
        self._watcher = WorkerWatcher(lambda: self.workers)
        self._watcher.start()

        if self._cfg.dtop:
            from dimos.core.resource_monitor.monitor import StatsMonitor

            self._stats_monitor = StatsMonitor(self)
            self._stats_monitor.start()
            logger.info("Resource monitor started", topic=RESOURCE_STATS_TOPIC)

    def _spawn_worker(self, *, spawn: bool = False) -> PythonWorker:
        worker = PythonWorker(spawn=spawn)
        worker.start_process(console_off=self._console_off)
        # Shutdown can take its snapshot while the forkserver starts the child.
        # Either it owns this worker, or we reap it before accepting a deployment.
        with self._pool_lock:
            if not self._closed:
                self._workers.append(worker)
                self._n_workers += 1
                return worker
        worker.shutdown()
        raise RuntimeError("WorkerManager is closed")

    def add_workers(self, n: int) -> None:
        """Spawn *n* additional worker processes into the pool."""
        if self._closed:
            raise RuntimeError("WorkerManager is closed")
        if not self._started:
            raise RuntimeError("WorkerManager not started; call start() first")
        for _ in range(n):
            self._spawn_worker()
        logger.info("Added workers to pool.", added=n, total=self._n_workers)

    def deploy(
        self,
        module_class: type[ModuleBase],
        global_config: GlobalConfig,
        kwargs: dict[str, Any],
    ) -> ModuleProxyProtocol:
        if self._closed:
            raise RuntimeError("WorkerManager is closed")

        if not self._started:
            self.start()

        self._ensure_capacity_for_dedicated([(module_class, global_config, kwargs)])
        worker = self._select_worker(module_class)
        return self._deploy_on(worker, (module_class, global_config, kwargs))

    def deploy_fresh(
        self,
        module_class: type[ModuleBase],
        global_config: GlobalConfig,
        kwargs: dict[str, Any],
    ) -> ModuleProxyProtocol:
        """Spawn a brand-new worker process and deploy *module_class* on it.

        Used by restart so the new module is imported by a Python process with
        a clean ``sys.modules`` — existing workers would reuse the old class
        object even after ``importlib.reload`` in the parent.
        """
        if self._closed:
            raise RuntimeError("WorkerManager is closed")
        if not self._started:
            self.start()

        worker = self._spawn_worker(spawn=module_class.spawn_worker)
        if module_class.dedicated_worker or module_class.spawn_worker:
            worker.dedicated = True
        return self._deploy_on(worker, (module_class, global_config, kwargs))

    def _deploy_on(self, worker: PythonWorker, spec: ModuleSpec) -> RPCClient:
        module_class, global_config, kwargs = spec
        instance_name = kwargs.get("instance_name") or module_class.__name__
        # A compiled hosted address already carries this coordinator's namespace.
        # Local aliases always live under the fresh namespace chosen for their run.
        prefix = self._module_rpc_namespace + "/"
        alias = kwargs.get("rpc_name") or instance_name
        rpc_name = prefix + alias.removeprefix(prefix).lstrip("/")
        actor = worker.deploy_module(module_class, global_config, {**kwargs, "rpc_name": rpc_name})
        return RPCClient(actor, module_class, rpc_name, instance_name=instance_name)

    def undeploy(self, proxy: ModuleProxyProtocol) -> None:
        """Undeploy a module and shut down its worker if it is now empty."""
        actor = getattr(proxy, "actor_instance", None)
        if actor is None:
            raise ValueError("Proxy has no actor_instance. Cannot undeploy.")

        module_id = actor._module_id
        target: PythonWorker | None = None
        for worker in self._workers:
            if module_id in worker._modules:
                target = worker
                break
        if target is None:
            raise ValueError(f"No worker holds module_id={module_id}")

        target.undeploy_module(module_id)

        if not target._modules:
            # A worker that is dead by now was not asked to exit. Report it while it is known.
            if self._watcher is not None:
                self._watcher.look()
            target.shutdown()
            self._workers.remove(target)
            self._n_workers = max(0, self._n_workers - 1)

    def deploy_parallel(self, specs: Iterable[ModuleSpec]) -> list[ModuleProxyProtocol]:
        if self._closed:
            raise RuntimeError("WorkerManager is closed")

        specs = list(specs)
        if len(specs) == 0:
            return []

        if not self._started:
            self.start()

        self._ensure_capacity_for_dedicated(specs)

        # Pre-assign workers sequentially (so least-loaded accounting is
        # correct), then deploy concurrently via threads. The per-worker lock
        # serializes deploys that land on the same worker process.
        # Process dedicated specs first so they claim empty workers before
        # non-dedicated specs land on them; preserve input order in output.
        workers_by_index: dict[int, PythonWorker] = {}
        order = sorted(range(len(specs)), key=lambda i: not specs[i][0].dedicated_worker)
        for i in order:
            module_class, _, _ = specs[i]
            worker = self._select_worker(module_class)
            worker.reserve_slot()
            workers_by_index[i] = worker

        assignments = [(workers_by_index[i], specs[i]) for i in range(len(specs))]

        def _deploy(item: tuple[PythonWorker, ModuleSpec]) -> ModuleProxyProtocol:
            return self._deploy_on(*item)

        try:
            return safe_thread_map(assignments, _deploy)
        except:
            self.stop()
            raise

    def health_check(self) -> bool:
        if len(self._workers) == 0:
            logger.error("health_check: no workers found")
            return False
        for w in self._workers:
            if w.pid is None:
                logger.error("health_check: worker died", worker_id=w.worker_id)
                return False
        return True

    def suppress_console(self) -> None:
        """Send what the workers print to files, also for workers started later."""
        self._console_off = True
        for worker in self._workers:
            worker.suppress_console()

    @property
    def workers(self) -> list[PythonWorker]:
        return list(self._workers)

    def stop(self) -> None:
        with self._pool_lock:
            if self._closed:
                return
            self._closed = True
            workers = tuple(reversed(self._workers))

        if self._stats_monitor is not None:
            self._stats_monitor.stop()
            self._stats_monitor = None

        logger.info("Shutting down all workers...")

        def _shutdown_worker(worker: PythonWorker) -> None:
            try:
                worker.shutdown()
            except Exception as e:
                logger.error(f"Error shutting down worker: {e}", exc_info=True)

        # Take the last look immediately before asking the workers to exit.
        # Waiting for the state write here would leave live workers unwatched.
        if self._watcher is not None:
            self._watcher.request_stop()
        safe_thread_map(workers, _shutdown_worker)
        self._workers.clear()
        if self._watcher is not None:
            self._watcher.join()
            self._watcher = None

        logger.info("All workers shut down")

    def _select_worker(self, module_class: type[ModuleBase]) -> PythonWorker:
        """Pick a worker for a new module and mark it dedicated if needed."""
        if module_class.spawn_worker:
            # The pool's workers come from the forkserver, so this module gets a new one.
            worker = self._spawn_worker(spawn=True)
            worker.dedicated = True
            return worker
        if module_class.dedicated_worker:
            for w in self._workers:
                if not w.dedicated and w.module_count == 0:
                    w.dedicated = True
                    return w
            self.add_workers(1)
            w = self._workers[-1]
            w.dedicated = True
            return w

        candidates = [w for w in self._workers if not w.dedicated]
        if not candidates:
            self.add_workers(1)
            return self._workers[-1]
        return min(candidates, key=lambda w: w.module_count)

    def _ensure_capacity_for_dedicated(self, specs: Iterable[ModuleSpec]) -> None:
        """Grow the pool so non-dedicated workers >= dedicated workers.

        If the total number of dedicated modules (already deployed + about to be)
        exceeds half the worker pool, scale up to `2 * total_dedicated` workers.
        """
        # Spawn workers are started per module, so they never take a pool worker.
        new_dedicated = sum(
            1 for spec in specs if spec[0].dedicated_worker and not spec[0].spawn_worker
        )
        already_dedicated = sum(1 for w in self._workers if w.dedicated and not w.spawn)
        total_dedicated = already_dedicated + new_dedicated
        if total_dedicated == 0:
            return
        total_workers = len(self._workers)
        if total_dedicated * 2 > total_workers:
            n_to_add = total_dedicated * 2 - total_workers
            logger.info(
                "Auto-scaling worker pool for dedicated modules.",
                dedicated=total_dedicated,
                before=total_workers,
                added=n_to_add,
            )
            self.add_workers(n_to_add)
