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

from __future__ import annotations

from collections.abc import Iterable, Sequence
import threading
from typing import Any
from uuid import uuid4

from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.worker_placement import place_modules, usable_cores
from dimos.core.global_config import GlobalConfig
from dimos.core.module import ModuleBase, ModuleSpec
from dimos.core.resource_monitor.logger import RESOURCE_STATS_TOPIC
from dimos.core.resource_monitor.monitor import StatsMonitor
from dimos.core.rpc_client import ModuleProxyProtocol, RPCClient
from dimos.utils.logging_config import setup_logger
from dimos.utils.safe_thread_map import safe_thread_map

logger = setup_logger()


class WorkerManagerPython:
    deployment_identifier: str = "python"

    def __init__(self, g: GlobalConfig, *, module_rpc_namespace: str | None = None) -> None:
        self._cfg = g
        # Each coordinator owns its worker pool, including dynamically loaded modules.
        self._module_rpc_namespace = module_rpc_namespace or f"runs/{uuid4().hex}/modules"
        # 0 sizes the pool from the modules' cpu_request. A positive number fixes the number
        # of shared workers. Read once, so a blueprint loaded later cannot change the mode.
        self._n_workers = g.n_workers
        self._workers: list[PythonWorker] = []
        self._lock = threading.RLock()
        self._console_suppressed = False
        self._closed = False
        self._started = False
        self._stats_monitor: StatsMonitor | None = None

    def start(self) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("WorkerManager is closed")
            if self._started:
                return
            if self._cfg.dtop:
                monitor = StatsMonitor(self)
                try:
                    monitor.start()
                except BaseException:
                    monitor.stop()
                    raise
                self._stats_monitor = monitor
                logger.info("Resource monitor started", topic=RESOURCE_STATS_TOPIC)
            self._started = True

    def deploy(
        self,
        module_class: type[ModuleBase],
        global_config: GlobalConfig,
        kwargs: dict[str, Any],
        *,
        previous: ModuleProxyProtocol | None = None,
    ) -> ModuleProxyProtocol:
        with self._lock:
            self.start()
            if previous is not None:
                # A config-only restart can reuse the interpreter that had this
                # class. Another worker may have an older import after a source reload.
                actor = getattr(previous, "actor_instance", None)
                if actor is None:
                    raise ValueError("The previous deployment has no worker actor")
                for worker in self._workers:
                    if worker.worker_id == actor._worker_id and not worker.has_exited:
                        return self._deploy_one(worker, (module_class, global_config, kwargs))
                return self.deploy_fresh(module_class, global_config, kwargs)
            (worker,) = self._place([module_class])
            return self._deploy_one(worker, (module_class, global_config, kwargs))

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
        with self._lock:
            self.start()
            if module_class.worker_group and any(
                module_class.worker_group in w.worker_groups for w in self._workers
            ):
                raise ValueError(
                    f"A fresh worker would split worker group {module_class.worker_group!r}"
                )
            worker = self._start_worker(dedicated=module_class.dedicated_worker)
            return self._deploy_one(worker, (module_class, global_config, kwargs))

    def _deploy_one(self, worker: PythonWorker, spec: ModuleSpec) -> RPCClient:
        """Deploy outside a batch. A worker started for a module that fails to deploy is stopped."""
        try:
            return self._deploy_on(worker, spec)
        except BaseException:
            self._stop_if_empty(worker)
            raise

    def _deploy_on(self, worker: PythonWorker, spec: ModuleSpec) -> RPCClient:
        module_class, global_config, kwargs = spec
        instance_name = kwargs.get("instance_name") or module_class.__name__
        # A compiled hosted address already carries this coordinator's namespace.
        # Local aliases always live under the fresh namespace chosen for their run.
        prefix = self._module_rpc_namespace + "/"
        alias = kwargs.get("rpc_name") or instance_name
        rpc_name = prefix + alias.removeprefix(prefix).lstrip("/")
        actor = worker.deploy_module(module_class, global_config, {**kwargs, "rpc_name": rpc_name})
        try:
            return RPCClient(actor, module_class, rpc_name, instance_name=instance_name)
        except BaseException:
            worker.undeploy_module(actor._module_id)
            raise

    def undeploy(self, proxy: ModuleProxyProtocol) -> None:
        """Undeploy a module and shut down its worker if it is now empty."""
        with self._lock:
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
            self._stop_if_empty(target)

    def _stop_if_empty(self, worker: PythonWorker) -> None:
        if worker.module_count == 0:
            worker.shutdown()
            self._workers.remove(worker)

    def deploy_parallel(self, specs: Iterable[ModuleSpec]) -> list[ModuleProxyProtocol]:
        with self._lock:
            if self._closed:
                raise RuntimeError("WorkerManager is closed")

            specs = list(specs)
            if len(specs) == 0:
                return []

            self.start()

            def _deploy(item: tuple[PythonWorker, ModuleSpec]) -> ModuleProxyProtocol:
                return self._deploy_on(*item)

            try:
                # Place the whole batch first, then deploy concurrently via threads. The
                # per-worker lock serializes deploys that land on the same worker process.
                workers = self._place([spec[0] for spec in specs])
                return safe_thread_map(list(zip(workers, specs, strict=True)), _deploy)
            except:
                self.stop()
                raise

    def health_check(self) -> bool:
        with self._lock:
            if not self._started or self._closed:
                return False
            for w in self._workers:
                if w.pid is None or w.has_exited:
                    logger.error("health_check: worker died", worker_id=w.worker_id)
                    return False
            return True

    def suppress_console(self) -> None:
        with self._lock:
            self._console_suppressed = True
            for worker in self._workers:
                worker.suppress_console()

    @property
    def workers(self) -> list[PythonWorker]:
        return list(self._workers)

    def stop(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True

            if self._stats_monitor is not None:
                self._stats_monitor.stop()
                self._stats_monitor = None

            logger.info("Shutting down all workers...")

            def _shutdown_worker(worker: PythonWorker) -> None:
                try:
                    worker.shutdown()
                except Exception as e:
                    logger.error(f"Error shutting down worker: {e}", exc_info=True)

            safe_thread_map(tuple(reversed(self._workers)), _shutdown_worker)
            self._workers.clear()

            logger.info("All workers shut down")

    def _place(self, module_classes: Sequence[type[ModuleBase]]) -> list[PythonWorker]:
        """Pick the worker of each module, starting the workers that are missing.

        A dedicated module gets a new worker of its own. The others share workers
        by ``cpu_request`` (see ``place_modules``).
        """
        shared_workers = [w for w in self._workers if not w.dedicated]
        # Treat modules sharing process-local state as one request. Members loaded
        # later must join the worker that already owns their group.
        assigned: dict[str | int, int] = {
            group: i for i, worker in enumerate(shared_workers) for group in worker.worker_groups
        }
        loads = [worker.cpu_requested for worker in shared_workers]
        pending: dict[str | int, float] = {}
        for i, cls in enumerate(module_classes):
            if cls.dedicated_worker:
                if cls.worker_group:
                    raise ValueError(f"{cls.__name__} cannot share a group on a dedicated worker")
                continue
            key = cls.worker_group or i
            if key in assigned:
                loads[assigned[key]] += cls.cpu_request
            else:
                pending[key] = pending.get(key, 0.0) + cls.cpu_request

        cores = self._n_workers or usable_cores()
        placement = place_modules(
            list(pending.values()), loads, n_workers=self._n_workers, max_workers=cores
        )
        if placement.overcommitted:
            logger.warning(
                "Shared worker placement is overcommitted at the CPU limit.",
                usable_cores=cores,
            )
        shared_workers += [self._start_worker() for _ in range(placement.n_new)]
        assigned.update(zip(pending, placement.workers, strict=True))
        return [
            self._start_worker(dedicated=True)
            if cls.dedicated_worker
            else shared_workers[assigned[cls.worker_group or i]]
            for i, cls in enumerate(module_classes)
        ]

    def _start_worker(self, *, dedicated: bool = False) -> PythonWorker:
        # The probe is only worth its thread when the monitor reads it.
        worker = PythonWorker(wakeup_probe=self._stats_monitor is not None)
        worker.dedicated = dedicated
        worker.start_process(suppress_console=self._console_suppressed)
        self._workers.append(worker)
        logger.info("Started worker.", worker_id=worker.worker_id, dedicated=dedicated)
        return worker
