# Copyright 2025-2026 Dimensional Inc.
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

from collections import defaultdict
from collections.abc import Callable, Iterator, Mapping
from concurrent.futures import Future, wait
from contextlib import contextmanager, suppress
import dataclasses
from functools import partial
import importlib
import inspect
import shutil
import sys
import threading
import time
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, NamedTuple, cast

from dimos.constants import RUNTIME_MODULES_DIR
from dimos.core.coordination.blueprint_config.fields import (
    module_config_cls,
    validate_module_config,
)
from dimos.core.coordination.blueprint_config.values import deep_merge, plain
from dimos.core.coordination.blueprints import (
    MetaBlueprint,
    config_defaults,
    transport_config_name,
)
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.worker_manager import WorkerManager
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.introspection.module.info import StreamDescriptor
from dimos.core.module import ModuleBase, ModuleSpec, is_module_type
from dimos.core.process_output import begin_shutdown
from dimos.core.resource import Resource
from dimos.core.stream import Transport, TransportSpec
from dimos.core.transport import (
    LCMTransport,
    PubSubTransport,
    ZenohTransport,
    pLCMTransport,
    pZenohTransport,
)
from dimos.core.transport_factory import make_transport, zenoh_prefix
from dimos.protocol.service.lcmservice import default_lcm_url
from dimos.spec.utils import (
    is_spec,
    spec_annotation_compliance,
    spec_methods_without_rpc,
    spec_structural_compliance,
)
from dimos.utils.generic import short_id
from dimos.utils.logging_config import setup_logger
from dimos.utils.safe_thread_map import ExceptionGroup, safe_thread_map
from dimos.visualization.rerun.constants import is_rerun_bridge

if TYPE_CHECKING:
    from dimos.core.coordination.blueprint_config.parsed import ParsedBlueprintConfig
    from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
    from dimos.core.rpc_client import ModuleProxy, ModuleProxyProtocol, RpcCall, RPCClient

logger = setup_logger()

# every module is asked at once with this deadline, under the 2 s a hosted run gives each fragment's list_streams
STREAM_QUERY_TIMEOUT_S = 1.5


class ModuleDescriptor(NamedTuple):
    """Returned by `Coordinator/list_modules` so a remote client can build a proxy."""

    class_name: str
    qualified_path: str
    rpc_names: list[str]
    # Wire address and human-readable deployed name, defaulted for older descriptors.
    rpc_name: str = ""
    instance_name: str = ""

    @property
    def display_name(self) -> str:
        return self.instance_name or self.rpc_name or self.class_name


class ModuleCoordinator(Resource):
    _managers: dict[str, WorkerManager]
    _global_config: GlobalConfig
    _deployed_modules: dict[str, ModuleProxyProtocol]

    def __init__(
        self,
        g: GlobalConfig = global_config,
        *,
        module_rpc_namespace: str | None = None,
    ) -> None:
        self._global_config = g
        # The process config may later be updated by another embedded coordinator.
        self._serve_coordinator_rpc = g.serve_coordinator_rpc
        manager_types: list[type[WorkerManager]] = [WorkerManagerPython]
        self._managers = {
            cls.deployment_identifier: cls(g=g, module_rpc_namespace=module_rpc_namespace)
            for cls in manager_types
        }
        self._deployed_modules = {}
        # in-flight stream queries by proxy: reused while running, so a silent module holds one thread
        self._stream_queries: dict[ModuleProxyProtocol, Future[list[StreamDescriptor]]] = {}
        # stream queries whose module missed a listing's deadline
        self._missed_queries: set[Future[list[StreamDescriptor]]] = set()
        # guards the stream query bookkeeping; held only briefly, never through a restart or deploy
        self._stream_queries_lock = threading.Lock()
        self._instance_classes: dict[str, type[ModuleBase]] = {}
        self._deployed_atoms: dict[str, BlueprintAtom] = {}
        self._resolved_module_refs: dict[tuple[str, str], str] = {}
        self._transport_registry: dict[tuple[str, type], Transport[Any]] = {}
        self._transport_observers: list[Callable[[str, type, Transport[Any]], None]] = []
        self._class_aliases: dict[type[ModuleBase], type[ModuleBase]] = {}
        self._module_transports: dict[str, dict[str, Transport[Any]]] = {}
        self._remote_module_ref_clients: list[RPCClient] = []
        self._started = False
        self._stopped = False
        # One change of the module set (deploy, load, unload, restart) at a time. A change
        # waits on workers, so stop() and the listings never take this lock. A change takes
        # it with `_change()`.
        self._changes_lock = threading.RLock()
        # Held to write the tables of the deployed modules, and to read them outside a
        # change. Never held across a wait on a worker.
        self._modules_lock = threading.RLock()
        self._rpc_lock = threading.RLock()
        self._coordinator_rpc: CoordinatorRPC | None = None
        self._shutdown_event = threading.Event()

    def start(self) -> None:
        # A worker gets the coordinator's sys.path when it starts, so add this first.
        RUNTIME_MODULES_DIR.mkdir(parents=True, exist_ok=True)
        if str(RUNTIME_MODULES_DIR) not in sys.path:
            sys.path.append(str(RUNTIME_MODULES_DIR))
        for m in self._managers.values():
            m.start()
        self._started = True

    def stop(self) -> None:
        with self._modules_lock:
            if self._stopped:
                return
            self._stopped = True

        begin_shutdown()

        def _stop_manager(m: WorkerManager) -> None:
            try:
                m.stop()
            except Exception:
                logger.error("Error stopping manager", manager=type(m).__name__, exc_info=True)

        # Before the RPC service, whose stop waits for the calls that are running. A load or
        # a restart among them can wait on a module for a long time. A request to a worker
        # ends with the worker, and a build() or a start() is given up on from now on.
        safe_thread_map(tuple(self._managers.values()), _stop_manager)

        with self._rpc_lock:
            if self._coordinator_rpc is not None:
                self._coordinator_rpc.stop()
                self._coordinator_rpc = None

        # Workers own module.stop(). Sending fire-and-forget stop RPCs here
        # races their cleanup and invokes module-specific teardown twice.
        with self._modules_lock:
            modules = dict(self._deployed_modules)
        for name, module in modules.items():
            try:
                module.stop_rpc_client()
            except Exception:
                logger.error("Error closing module RPC client", module=name, exc_info=True)

        for client in self._remote_module_ref_clients:
            client.stop_rpc_client()
        self._remote_module_ref_clients.clear()

    @contextmanager
    def _change(self) -> Iterator[None]:
        """Hold the lock of a change. None begins once stop() was called."""
        with self._changes_lock:
            self._raise_if_stopping()
            yield

    def _raise_if_stopping(self) -> None:
        if self._stopped:
            raise RuntimeError("The coordinator is stopping")

    def start_rpc_service(self, *, name: str | None = None) -> None:
        """Expose the coordinator's API as RPC methods under an optional name."""
        if name in (None, CoordinatorRPC.NAME) and not self._serve_coordinator_rpc:
            # Deliberate: the default name is bus-wide, and this stack shares the bus with
            # one that owns it. Costs remote introspection of THIS stack, nothing else.
            logger.info("serve_coordinator_rpc is off; not claiming the Coordinator name")
            return
        with self._rpc_lock:
            if self._coordinator_rpc is None:
                self._coordinator_rpc = CoordinatorRPC.serve(self, name=name)
            elif name is not None and self._coordinator_rpc.name != name:
                raise RuntimeError(
                    f"Coordinator RPC is already running as {self._coordinator_rpc.name!r}"
                )
            else:
                self._coordinator_rpc.publish(self)

    @property
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        """Methods exposed via the Coordinator @rpc service."""
        return {
            "ping": self.ping,
            "list_modules": self.list_modules,
            "list_streams": self.list_streams,
            "load_blueprint_by_name": self.load_blueprint_by_name,
            "load_blueprint": self.load_blueprint,
            "restart_module_by_class_name": self.restart_module_by_class_name,
            "restart_module_by_name": self.restart_module_by_name,
            "unload_module_by_class_name": self.unload_module_by_class_name,
            "unload_module_by_name": self.unload_module_by_name,
            "shutdown": self.shutdown,
        }

    def ping(self) -> str:
        """Used by clients to check if the coordinator is alive and responsive."""
        return "pong"

    def shutdown(self, *, requesting_module: str | None = None) -> None:
        """Unblock loop(). A module requesting shutdown must belong to this stack."""
        if requesting_module is not None:
            with self._modules_lock:
                if not any(
                    m.remote_name == requesting_module for m in self._deployed_modules.values()
                ):
                    raise ValueError(
                        f"Module {requesting_module!r} belongs to a different coordinator"
                    )
        self._shutdown_event.set()

    def list_modules(self) -> list[ModuleDescriptor]:
        with self._modules_lock:
            descriptors: list[ModuleDescriptor] = []
            for name, cls in self._instance_classes.items():
                qualified = f"{cls.__module__}.{cls.__name__}"
                descriptors.append(
                    ModuleDescriptor(
                        class_name=cls.__name__,
                        qualified_path=qualified,
                        rpc_names=list(cls.rpcs.keys()),
                        rpc_name=self._deployed_modules[name].remote_name,
                        instance_name=self._deployed_modules[name].instance_name,
                    )
                )
            return descriptors

    def list_streams(self) -> list[StreamDescriptor]:
        """Describe the wired streams of deployed modules using their existing RPCs."""

        def ask(module: ModuleProxyProtocol) -> list[StreamDescriptor]:
            query = cast("RpcCall", module.get_stream_descriptors)
            answer = query.call_with_timeout(STREAM_QUERY_TIMEOUT_S)
            # None: the module was unloaded or restarted after the snapshot, which closed its client
            return [descriptor._replace(module=module.instance_name) for descriptor in answer or []]

        # one shared deadline, and unfinished asks are left behind, so a send blocked by congestion can't hold the answer
        def start(module: ModuleProxyProtocol) -> Future[list[StreamDescriptor]]:
            # its own daemon thread, so a send blocked by congestion can't crowd out other modules' asks or hold exit
            query: Future[list[StreamDescriptor]] = Future()

            def run() -> None:
                try:
                    query.set_result(ask(module))
                except BaseException as error:
                    query.set_exception(error)

            threading.Thread(target=run, name="stream-query", daemon=True).start()
            return query

        def timed_out(query: Future[list[StreamDescriptor]]) -> bool:
            return query.done() and isinstance(query.exception(), TimeoutError)

        # snapshot and cache under one lock, so a stale listing can't replace a restarted module's query
        asks: dict[Future[list[StreamDescriptor]], ModuleProxyProtocol] = {}
        waited: set[Future[list[StreamDescriptor]]] = set()
        with self._modules_lock, self._stream_queries_lock:
            for module in self._deployed_modules.values():
                previous = self._stream_queries.get(module)
                if previous is None:
                    query = start(module)
                elif not previous.done() or previous in self._missed_queries:
                    # still out, or a retry that answered after it was given up on: read it as it is
                    query = previous if not timed_out(previous) else start(module)
                else:
                    query = start(module)
                # a module that missed a deadline is asked again unwaited; one still within its time is waited on
                gave_up = previous is not None and (
                    previous in self._missed_queries or timed_out(previous)
                )
                if not gave_up:
                    waited.add(query)
                elif query is not previous:
                    self._missed_queries.add(query)
                asks[query] = module
            self._stream_queries = {module: query for query, module in asks.items()}
            self._missed_queries &= set(asks)
        wait(waited, timeout=STREAM_QUERY_TIMEOUT_S)
        descriptors: list[StreamDescriptor] = []
        with self._stream_queries_lock:
            for future, module in asks.items():
                # done read once, so a retry finishing mid-check can't make result() raise
                answered = future.done() and not isinstance(future.exception(), TimeoutError)
                if not answered:
                    if future in waited:
                        logger.warning(
                            "module never answered its stream query", module=module.instance_name
                        )
                    if future.done() or future in waited:
                        self._missed_queries.add(future)
                    continue
                # answered: it is read now, and the next listing asks this module afresh
                self._missed_queries.discard(future)
                descriptors.extend(future.result())
        return descriptors

    def load_blueprint_by_name(self, name: str) -> None:
        # Avoid circular import.
        from dimos.robot.get_all_blueprints import get_by_name

        self.load_blueprint(get_by_name(name))

    def list_module_names(self) -> list[str]:
        with self._modules_lock:
            return [module.instance_name for module in self._deployed_modules.values()]

    def health_check(self) -> bool:
        return all(m.health_check() for m in self._managers.values())

    @property
    def n_modules(self) -> int:
        return len(self._deployed_modules)

    def suppress_console(self) -> None:
        for m in self._managers.values():
            m.suppress_console()

    def deploy(
        self,
        module_class: type[ModuleBase],
        global_config: GlobalConfig = global_config,
        **kwargs: Any,
    ) -> ModuleProxy:
        if not self._managers:
            raise ValueError("Trying to dimos.deploy before the client has started")

        with self._change():
            deployed_module = self._managers[module_class.deployment].deploy(
                module_class, global_config, kwargs
            )
            name = kwargs.get("instance_name") or module_class.name
            with self._modules_lock:
                self._deployed_modules[name] = deployed_module
                self._instance_classes[name] = module_class
        return deployed_module  # type: ignore[return-value]

    def deploy_parallel(self, module_specs: list[ModuleSpec]) -> list[ModuleProxy]:
        if not self._managers:
            raise ValueError("Not started")

        # Group specs by deployment type, tracking original indices for reassembly
        indices_by_deployment: dict[str, list[int]] = {}
        specs_by_deployment: dict[str, list[ModuleSpec]] = {}
        for index, spec in enumerate(module_specs):
            # spec = (module_class, global_config, kwargs)
            dep = spec[0].deployment
            indices_by_deployment.setdefault(dep, []).append(index)
            specs_by_deployment.setdefault(dep, []).append(spec)

        results: list[Any] = [None] * len(module_specs)

        def _deploy_group(dep: str) -> None:
            deployed = self._managers[dep].deploy_parallel(specs_by_deployment[dep])
            for index, module in zip(indices_by_deployment[dep], deployed, strict=True):
                results[index] = module

        with self._change():
            try:
                safe_thread_map(list(specs_by_deployment.keys()), _deploy_group)
            except:
                self.stop()
                raise

            with self._modules_lock:
                for (cls, _, kwargs), mod in zip(module_specs, results, strict=True):
                    if mod is None:
                        continue
                    name = kwargs.get("instance_name") or cls.name
                    self._deployed_modules[name] = mod
                    self._instance_classes[name] = cls
        return results

    def build_all_modules(self, check_startup: Callable[[], None] | None = None) -> None:
        """Call build() on all deployed modules in parallel.

        build() handles heavy one-time work (docker builds, LFS downloads, etc.)
        with a very long timeout. Must be called after deploy and stream wiring
        but before start_all_modules().
        """
        if not self._deployed_modules:
            raise ValueError("No modules deployed. Call deploy() before build_all_modules().")

        try:
            self._startup_calls(
                {name: module.build for name, module in self._deployed_modules.items()},
                check_startup,
            )
        except BaseException:
            self.stop()
            raise

    def start_all_modules(
        self, check_startup: Callable[[], None] | None = None
    ) -> dict[str, float]:
        """Start every deployed module in parallel and return each start() duration in seconds."""
        if not self._deployed_modules:
            raise ValueError("No modules deployed. Call deploy() before start_all_modules().")

        durations = self._startup_calls(
            {name: module.start for name, module in self._deployed_modules.items()}, check_startup
        )
        self._send_on_system_modules(check_startup)
        return durations

    @staticmethod
    def _startup_calls(
        calls: dict[str, Callable[[], Any]], check_startup: Callable[[], None] | None
    ) -> dict[str, float]:
        # Build, start and discovery RPCs may wait for hardware for minutes. On
        # hangup, shut down the workers without joining blocked client threads.
        def run(call: Callable[[], Any], duration: Future[float]) -> None:
            try:
                t0 = time.perf_counter()
                call()
                duration.set_result(time.perf_counter() - t0)
            except BaseException as error:
                duration.set_exception(error)

        if check_startup is not None:
            check_startup()
        pending: dict[str, Future[float]] = {}
        for name, call in calls.items():
            pending[name] = Future()
            threading.Thread(target=run, args=(call, pending[name]), daemon=True).start()
        if check_startup is not None:
            while wait(pending.values(), timeout=0.1).not_done:
                check_startup()
        else:
            wait(pending.values())
        errors = [
            exc for call in pending.values() if isinstance(exc := call.exception(), Exception)
        ]
        if len(errors) == 1:
            raise errors[0]
        if errors:
            raise ExceptionGroup("Module startup failed", errors)
        return {name: call.result() for name, call in pending.items()}

    def _resolve_class(self, cls: type[ModuleBase]) -> type[ModuleBase]:
        return self._class_aliases.get(cls, cls)

    def _instance_keys_of(self, module: type[ModuleBase]) -> list[str]:
        cls = self._resolve_class(module)
        return [
            n for n, c in self._instance_classes.items() if issubclass(self._resolve_class(c), cls)
        ]

    def _resolve_instance_key(self, module: type[ModuleBase] | str) -> str:
        """Resolve a module class or instance name to the deployed instance name."""
        if isinstance(module, str):
            if module not in self._deployed_modules:
                raise ValueError(f"{module!r} is not deployed")
            return module
        names = self._instance_keys_of(module)
        if not names:
            raise ValueError(f"{module.__name__} is not deployed")
        if len(names) > 1:
            raise ValueError(
                f"Multiple instances of {module.__name__} are deployed "
                f"({', '.join(sorted(names))}); pass the instance name."
            )
        return names[0]

    def get_instance(self, module: type[ModuleBase] | str) -> ModuleProxy:
        with self._modules_lock:
            if isinstance(module, str):
                return self._deployed_modules.get(module)  # type: ignore[return-value]
            names = self._instance_keys_of(module)
            if len(names) > 1:
                raise ValueError(
                    f"Multiple instances of {module.__name__} are deployed "
                    f"({', '.join(sorted(names))}); pass the instance name."
                )
            return self._deployed_modules.get(names[0]) if names else None  # type: ignore[return-value]

    @property
    def transports(self) -> Mapping[tuple[str, type], Transport[Any]]:
        """Every wired stream ``(name, type)`` and the transport carrying it."""
        return MappingProxyType(self._transport_registry)

    @contextmanager
    def observe_transports(
        self, callback: Callable[[str, type, Transport[Any]], None]
    ) -> Iterator[None]:
        """Visit existing transports and new ones before their modules build/start.

        A transport that a runtime blueprint load adds is reported exactly once per
        observer, also when the load runs during the registration.
        """
        with self._modules_lock:
            for (name, stream_type), transport in self._transport_registry.items():
                callback(name, stream_type, transport)
            self._transport_observers.append(callback)
        try:
            yield
        finally:
            with self._modules_lock:
                self._transport_observers.remove(callback)

    def _send_on_system_modules(self, check_startup: Callable[[], None] | None = None) -> None:
        """Refresh module discovery, then notify consumers of the completed discovery.

        Both phases run on startup and whenever the deployed module list changes.
        """
        modules = list(self._deployed_modules.values())
        for hook in ("on_system_modules", "on_system_modules_ready"):
            for module in modules:
                # Only an @rpc counts: a plain method would be fetched over the worker
                # pipe as a bound method, which cannot cross it.
                if hook in getattr(module, "rpcs", ()):
                    callback = partial(getattr(module, hook), modules)
                    if check_startup is None:
                        callback()
                    else:
                        self._startup_calls({hook: callback}, check_startup)

    def _connect_streams(
        self, blueprint: Blueprint, transports: Mapping[tuple[str, type], Transport[Any]]
    ) -> None:
        streams: dict[tuple[str, type], list[tuple[str, str]]] = defaultdict(list)

        for bp in blueprint.active_blueprints:
            for conn in bp.streams:
                remapped_name = blueprint.remapping_map.get((bp.name, conn.name), conn.name)
                if isinstance(remapped_name, str):
                    streams[remapped_name, conn.type].append((bp.name, conn.name))

        for remapped_name, stream_type in streams.keys():
            key = (remapped_name, stream_type)
            with self._modules_lock:
                if key in self._transport_registry:
                    transport = self._transport_registry[key]
                else:
                    transport = transports.get(key) or _get_transport_for(
                        blueprint, remapped_name, stream_type
                    )
                    self._transport_registry[key] = transport
                    for callback in self._transport_observers:
                        callback(remapped_name, stream_type, transport)
            for instance_key, original_name in streams[key]:
                instance = self.get_instance(instance_key)  # type: ignore[assignment]
                instance.set_transport(original_name, transport)  # type: ignore[union-attr]
                with self._modules_lock:
                    self._module_transports.setdefault(instance_key, {})[original_name] = transport
                logger.debug(
                    "Transport",
                    name=remapped_name,
                    original_name=original_name,
                    topic=str(getattr(transport, "topic", None)),
                    type=f"{stream_type.__module__}.{stream_type.__qualname__}",
                    module=instance_key,
                    transport=transport.__class__.__name__,
                )

    @classmethod
    def build(
        cls,
        blueprint: Blueprint | MetaBlueprint,
        parsed_config: ParsedBlueprintConfig | None = None,
        *,
        reserve_rpc_name: str | None = None,
        check_startup: Callable[[], None] | None = None,
        module_rpc_namespace: str | None = None,
        remote_module_refs: Mapping[tuple[str, str], tuple[type[ModuleBase] | frozenset[str], str]]
        | None = None,
    ) -> ModuleCoordinator:
        """Resolve an unresolved composition, then build its concrete blueprint.

        With ``parsed_config`` this resets the process-global ``global_config``
        singleton to the full parsed resolution (schema defaults plus all
        sources); :meth:`load_blueprint` instead applies only explicitly-set
        fields. Passing ``reserve_rpc_name`` claims the Coordinator address before
        deploying. The default address honors ``serve_coordinator_rpc``. Hosted
        fragments pass the ``module_rpc_namespace`` assigned at compilation.
        """
        if isinstance(blueprint, MetaBlueprint):
            blueprint = blueprint.solidify()
        check_module_dependencies(blueprint, parsed_config)
        logger.info("Building the blueprint")
        global_values, module_kwargs, transport_overrides = _resolve_blueprint_config(
            blueprint, parsed_config
        )
        global_config.update(**global_values)
        coordinator = cls(g=global_config, module_rpc_namespace=module_rpc_namespace)
        if parsed_config is None:
            _validate_module_configs(blueprint, module_kwargs, global_config)
        # The admission RPC itself needs the configured multicast route and OS limits.
        _run_configurators(blueprint)
        _check_requirements(blueprint)
        verify_no_name_conflicts(blueprint)

        try:
            if reserve_rpc_name is not None and (
                reserve_rpc_name != CoordinatorRPC.NAME or coordinator._serve_coordinator_rpc
            ):
                coordinator._coordinator_rpc = CoordinatorRPC.reserve(reserve_rpc_name)
            transports = _materialize_transports(blueprint, transport_overrides)
            logger.info("Starting the modules")
            coordinator.start()
            t0 = time.perf_counter()
            remote_ref_proxies = coordinator._create_remote_module_ref_clients(
                remote_module_refs or {}
            )

            def deploy() -> None:
                _deploy_all_modules(blueprint, coordinator, global_config, module_kwargs)

            def wire() -> None:
                coordinator._connect_streams(blueprint, transports)
                _connect_module_refs(blueprint, coordinator, remote_module_refs=remote_ref_proxies)

            if check_startup is None:
                deploy()
            else:
                coordinator._startup_calls({"deploy": deploy}, check_startup)
            t1 = time.perf_counter()
            if check_startup is None:
                wire()
            else:
                coordinator._startup_calls({"wire": wire}, check_startup)
            t2 = time.perf_counter()
            coordinator.build_all_modules(check_startup)
            t3 = time.perf_counter()
            start_durations = coordinator.start_all_modules(check_startup)
            t4 = time.perf_counter()
        except BaseException:
            # The caller never gets a coordinator to stop, so stop it here.
            with suppress(Exception):
                coordinator.stop()
            raise

        _log_blueprint_graph(blueprint, coordinator)

        slowest = sorted(start_durations.items(), key=lambda item: item[1], reverse=True)[:5]
        logger.info(
            "Blueprint started",
            deploy_s=round(t1 - t0, 3),
            wire_s=round(t2 - t1, 3),
            build_s=round(t3 - t2, 3),
            start_s=round(t4 - t3, 3),
            slowest_starts={name: round(secs, 3) for name, secs in slowest},
        )

        return coordinator

    def _create_remote_module_ref_clients(
        self,
        targets: Mapping[tuple[str, str], tuple[type[ModuleBase] | frozenset[str], str]],
    ) -> dict[tuple[str, str], RPCClient]:
        """A client per target: the provider's class, or just its rpc names to keep it unimported."""
        from dimos.core.rpc_client import RPCClient

        clients: dict[tuple[str, str], RPCClient] = {}
        for key, (provider, rpc_name) in targets.items():
            if isinstance(provider, type):
                client = RPCClient.remote(provider, remote_name=rpc_name)
            else:
                client = RPCClient(None, None, rpc_name, provider)
            self._remote_module_ref_clients.append(client)
            clients[key] = client
        return clients

    def load_blueprint(
        self,
        blueprint: Blueprint | MetaBlueprint,
        parsed_config: ParsedBlueprintConfig | None = None,
    ) -> None:
        """Load a blueprint into an already-running coordinator.

        Deploys, wires, builds and starts the modules described by *blueprint*.
        Workers are added automatically based on the blueprint's ``n_workers``
        global-config override (additive). ``parsed_config``, when provided,
        must have been produced for this exact blueprint.
        """
        if not self._started:
            raise RuntimeError("ModuleCoordinator not started; call start() first")

        if isinstance(blueprint, MetaBlueprint):
            blueprint = blueprint.solidify()
        with self._change():
            self._load_blueprint(blueprint, parsed_config)

    def _load_blueprint(
        self,
        blueprint: Blueprint,
        parsed_config: ParsedBlueprintConfig | None = None,
    ) -> None:
        check_module_dependencies(blueprint, parsed_config)
        global_values, module_kwargs, transport_overrides = _resolve_blueprint_config(
            blueprint, parsed_config, sparse_globals=True
        )
        self._global_config.update(**global_values)
        if "serve_coordinator_rpc" in global_values:
            self._serve_coordinator_rpc = self._global_config.serve_coordinator_rpc
        _validate_module_configs(blueprint, module_kwargs, self._global_config)
        transports = _materialize_transports(blueprint, transport_overrides)

        # Scale worker pool.
        n_extra = int(blueprint.global_config_overrides.get("n_workers", 0))
        python_wm = cast("WorkerManagerPython", self._managers["python"])
        if n_extra:
            python_wm.add_workers(n_extra)
        if not python_wm.workers and blueprint.active_blueprints:
            python_wm.add_workers(1)

        _run_configurators(blueprint)
        _check_requirements(blueprint)
        verify_no_name_conflicts(blueprint)
        _verify_no_conflicts_with_existing(blueprint, self._transport_registry)

        # Reject duplicate modules.
        for bp in blueprint.active_blueprints:
            if bp.name in self._deployed_modules:
                raise ValueError(
                    f"{bp.name} is already deployed; cannot load the same module twice"
                )

        before = set(self._deployed_modules)
        existing_atoms = tuple(
            atom for name in before if (atom := self._deployed_atoms.get(name)) is not None
        )
        existing_classes = {self._instance_classes[name] for name in before}

        _deploy_all_modules(blueprint, self, self._global_config, module_kwargs)
        self._connect_streams(blueprint, transports)
        _connect_module_refs(
            blueprint,
            self,
            existing_atoms=existing_atoms,
            existing_modules=existing_classes,
        )

        new_modules = {
            name: proxy for name, proxy in self._deployed_modules.items() if name not in before
        }
        # Not waited for once stop() begins. A module that was stopped never answers.
        stopping = self._raise_if_stopping
        self._startup_calls({name: proxy.build for name, proxy in new_modules.items()}, stopping)
        self._startup_calls({name: proxy.start for name, proxy in new_modules.items()}, stopping)
        self._send_on_system_modules(stopping)

    def load_module(self, module_class: type[ModuleBase]) -> None:
        self.load_blueprint(module_class.blueprint())

    def unload_module(self, module: type[ModuleBase] | str) -> None:
        """Stop and tear down a single deployed module.

        Accepts a module class (must have exactly one deployed instance) or an
        instance name. Removes the module from coordinator state, stops its
        worker-side instance, and shuts down the worker process if it becomes
        empty. Stream transports and other modules' references are left
        intact — callers that expect the module to come back (e.g.
        ``restart_module``) are responsible for rewiring. Modules that track
        the system (e.g. ``McpServer``) receive the remaining module list.
        """
        with self._change():
            self._unload_module(module)
            self._send_on_system_modules(self._raise_if_stopping)

    def unload_module_by_class_name(self, class_name: str) -> None:
        with self._change():
            self.unload_module(self._instance_key_of_class_name(class_name))

    def unload_module_by_name(self, name: str) -> None:
        """Unload one instance by its name (``robot0/go2connection``), not every copy of its class."""
        self.unload_module(name)

    def _instance_key_of_class_name(self, class_name: str) -> str:
        names = [n for n, c in self._instance_classes.items() if c.__name__ == class_name]
        if len(names) > 1:
            raise ValueError(
                f"Multiple instances of {class_name!r} are deployed ({', '.join(sorted(names))})"
            )
        if not names:
            raise ValueError(f"No deployed module with class name {class_name!r}")
        return names[0]

    def _unload_module(self, module: type[ModuleBase] | str) -> None:
        name = self._resolve_instance_key(module)
        module_class = self._instance_classes[name]
        if module_class.deployment != "python":
            raise NotImplementedError(
                f"unload_module only supports python deployment, got {module_class.deployment!r}"
            )

        proxy = self._deployed_modules[name]

        # The worker owns module.stop() and undeploy waits for it. A fire-and-forget
        # stop RPC here would race that stop, and a NativeModule short-circuits the
        # second stop() call, so the worker would report the module gone while the
        # old instance still answers on the RPC name its replacement is about to use.
        python_wm = cast("WorkerManagerPython", self._managers["python"])
        # Propagate failures so restart cannot replace an instance that may still be running.
        python_wm.undeploy(proxy)
        try:
            proxy.stop_rpc_client()
        except Exception:
            logger.error("Error closing module RPC client", module=name, exc_info=True)

        with self._modules_lock:
            del self._deployed_modules[name]
            del self._instance_classes[name]
            self._deployed_atoms.pop(name, None)
            self._module_transports.pop(name, None)
            if not any(c is module_class for c in self._instance_classes.values()):
                self._class_aliases = {
                    k: v for k, v in self._class_aliases.items() if v is not module_class
                }
            self._resolved_module_refs = {
                key: target
                for key, target in self._resolved_module_refs.items()
                if key[0] != name and target != name
            }

    def restart_module_by_class_name(
        self,
        class_name: str,
        *,
        reload_source: bool = True,
    ) -> None:
        with self._change():
            self._restart_module(
                self._instance_key_of_class_name(class_name), reload_source=reload_source
            )

    def restart_module_by_name(
        self,
        name: str,
        *,
        reload_source: bool = True,
        config: Mapping[str, Any] | None = None,
    ) -> None:
        with self._change():
            self._restart_module(name, reload_source=reload_source, config=config)

    def restart_module(
        self,
        module: type[ModuleBase] | str,
        *,
        reload_source: bool = True,
        config: Mapping[str, Any] | None = None,
    ) -> ModuleProxyProtocol:
        """Restart a single deployed module in place.

        Accepts a module class (must have exactly one deployed instance) or an
        instance name. Unloads the module, optionally reloads its source file
        via ``importlib.reload`` so edited code is picked up, then redeploys it
        onto a fresh worker process, reconnects its streams to the existing
        transports, and re-injects the new proxy into every other module that
        held a reference to it. ``config`` (field -> value) is merged over the
        module's config first, so a changed setting takes effect, and is kept for
        later restarts.
        """
        with self._change():
            return self._restart_module(module, reload_source=reload_source, config=config)

    def _restart_module(
        self,
        module: type[ModuleBase] | str,
        *,
        reload_source: bool = True,
        config: Mapping[str, Any] | None = None,
    ) -> ModuleProxyProtocol:
        name = self._resolve_instance_key(module)
        module_class = self._instance_classes[name]
        if module_class.deployment != "python":
            raise NotImplementedError(
                f"restart_module only supports python deployment, got {module_class.deployment!r}"
            )

        old_atom = self._deployed_atoms[name]
        kwargs = {**old_atom.kwargs, **(config or {})}
        saved_transports = dict(self._module_transports.get(name, {}))
        inbound_refs = [
            (consumer, ref_name)
            for (consumer, ref_name), target in self._resolved_module_refs.items()
            if target == name
        ]
        outbound_refs = [
            (ref_name, target)
            for (consumer, ref_name), target in self._resolved_module_refs.items()
            if consumer == name
        ]

        self._unload_module(name)

        if reload_source:
            source_mod = sys.modules.get(module_class.__module__)
            if source_mod is None:
                source_mod = importlib.import_module(module_class.__module__)
            importlib.reload(source_mod)
            new_class = cast("type[ModuleBase]", getattr(source_mod, module_class.__name__))
        else:
            new_class = module_class

        if new_class is not module_class:
            with self._modules_lock:
                for old_cls in list(self._class_aliases):
                    if self._class_aliases[old_cls] is module_class:
                        self._class_aliases[old_cls] = new_class
                self._class_aliases[module_class] = new_class

        new_bp = new_class.blueprint(**kwargs)
        new_atom = new_bp.active_blueprints[0]
        if old_atom.instance_name is not None:
            new_atom = dataclasses.replace(new_atom, instance_name=old_atom.instance_name)

        python_wm = cast("WorkerManagerPython", self._managers["python"])
        new_proxy = python_wm.deploy_fresh(new_class, self._global_config, kwargs)
        with self._modules_lock:
            self._deployed_modules[name] = new_proxy
            self._instance_classes[name] = new_class
            self._deployed_atoms[name] = new_atom

        for stream_ref in new_atom.streams:
            transport = saved_transports.get(stream_ref.name)
            if transport is not None:
                new_proxy.set_transport(stream_ref.name, transport)
        with self._modules_lock:
            self._module_transports[name] = {
                s.name: t
                for s in new_atom.streams
                if (t := saved_transports.get(s.name)) is not None
            }

        for consumer_key, ref_name in inbound_refs:
            consumer_proxy = self._deployed_modules.get(consumer_key)
            if consumer_proxy is None:
                continue
            setattr(consumer_proxy, ref_name, new_proxy)
            consumer_proxy.set_module_ref(ref_name, new_proxy)  # type: ignore[attr-defined]
            with self._modules_lock:
                self._resolved_module_refs[consumer_key, ref_name] = name

        for ref_name, target_key in outbound_refs:
            target_proxy = self._deployed_modules.get(target_key)
            if target_proxy is None:
                continue
            setattr(new_proxy, ref_name, target_proxy)
            new_proxy.set_module_ref(ref_name, target_proxy)  # type: ignore[attr-defined]
            with self._modules_lock:
                self._resolved_module_refs[name, ref_name] = target_key

        # Not waited for once stop() begins. A module that was stopped never answers.
        self._startup_calls({name: new_proxy.build}, self._raise_if_stopping)
        self._startup_calls({name: new_proxy.start}, self._raise_if_stopping)
        self._send_on_system_modules(self._raise_if_stopping)

        return new_proxy

    def loop(self) -> None:
        """Serve coordinator RPC and block until interrupted or shut down.

        Owning service startup here gives CLI and direct Python ``build().loop()``
        launches the same attachment behavior. ``shutdown()`` (also exposed over
        RPC) unblocks the wait; either way every module is stopped on the way
        out.
        """
        try:
            self.start_rpc_service()
            self._shutdown_event.wait()
        except KeyboardInterrupt:
            return
        finally:
            self.stop()


def stream_name_types(blueprint: Blueprint) -> set[tuple[str, type]]:
    """Every wired stream ``(name, type)`` in *blueprint*, remappings applied. No workers needed."""
    result = set()
    for bp in blueprint.active_blueprints:
        for conn in bp.streams:
            remapped_name = blueprint.remapping_map.get((bp.name, conn.name), conn.name)
            if isinstance(remapped_name, str):
                result.add((remapped_name, conn.type))
    return result


def _is_name_unique(blueprint: Blueprint, name: str) -> bool:
    return sum(1 for n, _ in stream_name_types(blueprint) if n == name) == 1


def _get_transport_for(blueprint: Blueprint, name: str, stream_type: type) -> PubSubTransport[Any]:
    topic = f"/{name}" if _is_name_unique(blueprint, name) else f"/{short_id()}"
    return make_transport(topic, stream_type)


def _coerce_transport_to_backend(transport: Transport[Any]) -> Transport[Any]:
    """Rebuild an explicitly-mapped LCM/Zenoh transport for the active backend.

    Blueprints pin specific channels in their `transport_map` with e.g. `LCMTransport.spec(
    "/cmd_vel", Twist)`. So the global transport switch reaches those too, rebuild the plain
    LCM<->Zenoh pair via the factory when it doesn't match `global_config.transport`. Deliberate
    non-default choices (`JpegLcmTransport`, ROS, DDS, WebRTC, ...) are exact-type-checked
    out and left untouched.
    """
    want = global_config.transport
    prefix = zenoh_prefix(global_config)
    is_untyped = type(transport) in (pLCMTransport, pZenohTransport)
    is_lcm = type(transport) in (LCMTransport, pLCMTransport)
    is_zenoh = type(transport) in (ZenohTransport, pZenohTransport)
    if not isinstance(transport, PubSubTransport) or not (is_lcm or is_zenoh):
        return transport
    if is_untyped:
        raw, msg_type = transport.topic, None
    else:
        raw, msg_type = transport.topic.topic, transport.topic.lcm_type
    mismatched = (want == "zenoh" and is_lcm) or (want == "lcm" and is_zenoh)
    # A run with a domain keeps every plain zenoh transport inside its key prefix,
    # and rescopes unpinned LCM transports onto the active domain's multicast URL.
    outside_zenoh = (
        want == "zenoh"
        and is_zenoh
        and bool(global_config.domain_id)
        and not raw.startswith(prefix)
    )
    outside_lcm = (
        want == "lcm"
        and is_lcm
        and isinstance(transport, (LCMTransport, pLCMTransport))
        and "url" not in transport.lcm.config.model_fields_set
        and transport.lcm.config.url != default_lcm_url(global_config)
    )
    if not mismatched and not outside_zenoh and not outside_lcm:
        return transport

    # Strip the zenoh namespace back to the logical name; the factory re-applies the right one.
    logical = next((raw[len(p) :] for p in (prefix, "dimos/") if raw.startswith(p)), raw)
    return make_transport(logical, msg_type, qos=is_zenoh and transport.cbor_encode()["qos"])


def _materialize_transports(
    blueprint: Blueprint, overrides: Mapping[str, Mapping[str, Any]]
) -> dict[tuple[str, type], Transport[Any]]:
    """Build the blueprint's declared transports, merging CLI/env config overrides.

    WebRTC transports get a freshly constructed provider config from the
    resolved ``transports.<name>.*`` overrides; everything else builds from the
    spec as-is, then gets coerced to the active pubsub backend. Returns
    ready-to-use instances sent into module workers.
    """
    materialized: dict[tuple[str, type], Transport[Any]] = {}
    for key, spec in blueprint.transport_map.items():
        if not isinstance(spec, TransportSpec):
            # Plain transport instance pinned directly in the blueprint — use
            # as-is (modulo the global lcm/zenoh backend switch).
            materialized[key] = _coerce_transport_to_backend(spec)
            continue
        config = None
        config_cls = spec.config_cls
        if config_cls is not None:
            # Config-field kwargs pinned on the spec, sparse overrides on top.
            spec_fields = {
                k: plain(v) for k, v in spec.kwargs.items() if k in config_cls.model_fields
            }
            deep_merge(spec_fields, overrides.get(transport_config_name(config_cls), {}))
            config = config_cls(**spec_fields)
        materialized[key] = _coerce_transport_to_backend(spec.build(config=config))
    return materialized


def _resolve_blueprint_config(
    blueprint: Blueprint,
    parsed_config: ParsedBlueprintConfig | None,
    *,
    sparse_globals: bool = False,
) -> tuple[
    dict[str, Any],
    dict[str, dict[str, Any]],
    dict[str, dict[str, Any]],
]:
    """Return the config values one build or dynamic load should apply.

    A bare coordinator build remains convenient for programmatic callers:
    module arguments pinned by the blueprint and its GlobalConfig overrides
    are used directly. All external configuration sources must first be
    resolved and validated by ``BlueprintConfigParser``. ``sparse_globals``
    restricts the parsed path to GlobalConfig fields a configuration source
    explicitly set, so loading into a live coordinator does not reset
    unrelated fields to schema defaults.
    """
    if parsed_config is None:
        return dict(blueprint.global_config_overrides), {}, {}

    from dimos.core.coordination.blueprint_config.parsed import ParsedBlueprintConfig

    if not isinstance(parsed_config, ParsedBlueprintConfig):
        raise TypeError(
            "parsed_config must be a ParsedBlueprintConfig; "
            "resolve overrides with BlueprintConfigParser.parse()"
        )

    parsed_config.assert_matches(blueprint)
    global_values = (
        parsed_config.explicit_global_config_values()
        if sparse_globals
        else parsed_config.global_config_values()
    )
    return (
        global_values,
        {atom.name: parsed_config.module_kwargs(atom.name) for atom in blueprint.active_blueprints},
        cast("dict[str, dict[str, Any]]", parsed_config.transport_overrides()),
    )


def verify_no_name_conflicts(blueprint: Blueprint) -> None:
    name_to_types: dict[Any, set[type]] = defaultdict(set)
    name_to_modules: dict[Any, list[tuple[type, type]]] = defaultdict(list)

    for bp in blueprint.active_blueprints:
        for conn in bp.streams:
            stream_name = blueprint.remapping_map.get((bp.name, conn.name), conn.name)
            name_to_types[stream_name].add(conn.type)
            name_to_modules[stream_name].append((bp.module, conn.type))

    conflicts: dict[Any, dict[type, list[type]]] = {}
    for conn_name, types in name_to_types.items():
        if len(types) > 1:
            modules_by_type: dict[type, list[type]] = defaultdict(list)
            for module, conn_type in name_to_modules[conn_name]:
                modules_by_type[conn_type].append(module)
            conflicts[conn_name] = modules_by_type

    if not conflicts:
        return

    error_lines = ["Blueprint cannot start because there are conflicting streams."]
    for name, modules_by_type in conflicts.items():
        type_entries = []
        for conn_type, modules in modules_by_type.items():
            for module in modules:
                type_str = f"{conn_type.__module__}.{conn_type.__name__}"
                module_str = module.__name__
                type_entries.append((type_str, module_str))
        if len(type_entries) >= 2:
            locations = ", ".join(f"{type_} in {module}" for type_, module in type_entries)
            error_lines.append(f"    - '{name}' has conflicting types. {locations}")

    raise ValueError("\n".join(error_lines))


def _verify_no_conflicts_with_existing(
    blueprint: Blueprint,
    existing_registry: dict[tuple[str, type], Transport[Any]],
) -> None:
    """Check that a new blueprint's streams don't conflict with already-registered transports."""
    if not existing_registry:
        return

    existing_names: dict[str, set[type]] = defaultdict(set)
    for name, stream_type in existing_registry:
        existing_names[name].add(stream_type)

    for bp in blueprint.active_blueprints:
        for conn in bp.streams:
            remapped_name = blueprint.remapping_map.get((bp.name, conn.name), conn.name)
            if isinstance(remapped_name, str) and remapped_name in existing_names:
                for existing_type in existing_names[remapped_name]:
                    if existing_type != conn.type:
                        raise ValueError(
                            f"Stream '{remapped_name}' in {bp.module.__name__} has type "
                            f"{conn.type.__module__}.{conn.type.__name__} but an existing "
                            f"transport uses {existing_type.__module__}.{existing_type.__name__}"
                        )


def _run_configurators(blueprint: Blueprint) -> None:
    from dimos.protocol.service.system_configurator.base import configure_system
    from dimos.protocol.service.system_configurator.lcm_config import lcm_configurators
    from dimos.protocol.service.system_configurator.zenoh_config import zenoh_configurators

    lcm_checks = lcm_configurators() if global_config.transport == "lcm" else []
    zenoh_checks = zenoh_configurators() if global_config.transport == "zenoh" else []
    configurators = [*lcm_checks, *zenoh_checks, *blueprint.configurator_checks]

    try:
        configure_system(configurators)
    except SystemExit:
        labels = [type(c).__name__ for c in configurators]
        print(
            f"Required system configuration was declined: {', '.join(labels)}",
            file=sys.stderr,
        )
        sys.exit(1)


def check_module_dependencies(
    blueprint: Blueprint, parsed_config: ParsedBlueprintConfig | None = None
) -> None:
    """Check active modules' dependencies before allocating runtime resources."""
    _, module_kwargs, _ = _resolve_blueprint_config(blueprint, parsed_config)
    for atom in blueprint.active_blueprints:
        kwargs = dict(atom.kwargs)
        kwargs.update(module_kwargs.get(atom.name, {}))
        atom.module.check_dependencies(**kwargs)


def _check_requirements(blueprint: Blueprint) -> None:
    errors = []
    red = "\033[31m"
    reset = "\033[0m"

    for check in blueprint.requirement_checks:
        error = check()
        if error:
            errors.append(error)

    if errors:
        for error in errors:
            print(f"{red}Error: {error}{reset}", file=sys.stderr)
        sys.exit(1)


def _validate_module_configs(
    blueprint: Blueprint,
    module_kwargs: Mapping[str, Mapping[str, Any]],
    g: GlobalConfig,
) -> None:
    for atom in blueprint.active_blueprints:
        # Pinned kwargs may also hold constructor arguments that are not config fields.
        config_fields = module_config_cls(atom).model_fields
        pinned = {key: value for key, value in atom.kwargs.items() if key in config_fields}
        validate_module_config(atom, {**pinned, **module_kwargs.get(atom.name, {})}, g)


def _deploy_all_modules(
    blueprint: Blueprint,
    module_coordinator: ModuleCoordinator,
    gc: GlobalConfig,
    module_kwargs: Mapping[str, Mapping[str, Any]],
) -> None:
    module_specs: list[ModuleSpec] = []
    deployed_atoms: dict[str, BlueprintAtom] = {}
    for bp in blueprint.active_blueprints:
        # Shallow copies: pinned kwargs may hold objects that cannot be
        # deep-copied, and parsed values are already independent snapshots.
        kwargs = dict(bp.kwargs)
        kwargs.update(module_kwargs.get(bp.name, {}))
        # Instance identity belongs to blueprint composition, not user config.
        kwargs.pop("instance_name", None)
        if bp.instance_name is not None:
            kwargs["instance_name"] = bp.instance_name
        module_specs.append((bp.module, gc, kwargs))
        deployed_atoms[bp.name] = dataclasses.replace(bp, kwargs=dict(kwargs))

    # Checks see every config field, defaults included, not just the ones someone set.
    atoms = [
        dataclasses.replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in [*module_coordinator._deployed_atoms.values(), *deployed_atoms.values()]
    ]
    # Every base's own check (so mixins each keep theirs), and each distinct function once.
    checkers = list(
        dict.fromkeys(
            vars(base)["blueprint_checks"]
            for atom in atoms
            for base in atom.module.__mro__
            if "blueprint_checks" in vars(base)
        )
    )
    errors = []
    for checker in checkers:
        try:
            checker(atoms)
        except Exception as error:
            errors.append(error)
    # One failed check raises its own error; several raise them together.
    if len(errors) == 1:
        raise errors[0]
    if errors:
        raise ExceptionGroup("blueprint checks failed", errors)
    module_coordinator.deploy_parallel(module_specs)

    with module_coordinator._modules_lock:
        module_coordinator._deployed_atoms.update(deployed_atoms)


def _ref_msg(module_name: str, ref: object, spec_name: str, detail: str) -> str:
    return (
        f"{module_name} has a module reference ({ref}) requesting a module that "
        f"satisfies the {spec_name} spec. {detail}"
    )


def _atom_namespace(instance_name: str) -> str:
    return instance_name.rsplit("/", 1)[0] if "/" in instance_name else ""


def _namespace_levels(consumer_namespace: str) -> list[str]:
    """Ref search order: the consumer's namespace, enclosing ones, then global."""
    levels = []
    namespace = consumer_namespace
    while namespace:
        levels.append(namespace)
        namespace = _atom_namespace(namespace)
    levels.append("")
    return levels


def resolve_module_refs(blueprint: Blueprint) -> dict[tuple[str, str], str]:
    """Each (consumer, ref) an active atom of ``blueprint`` provides, as the coordinator wires it."""
    disabled = set(blueprint.disabled_modules_tuple)
    resolved: dict[tuple[str, str], str] = {}
    for consumer in blueprint.active_blueprints:
        for reference in consumer.module_refs:
            replacement = blueprint.remapping_map.get((consumer.name, reference.name))
            spec = (
                replacement
                if is_module_type(replacement) or is_spec(replacement)
                else reference.spec
            )
            provider = _resolve_single_ref(consumer, reference, spec, blueprint, disabled)
            if isinstance(provider, str):
                resolved[consumer.name, reference.name] = provider
    return resolved


def _resolve_single_ref(
    bp: Any,
    module_ref: Any,
    spec: Any,
    blueprint: Blueprint,
    disabled_set: set[type],
    existing_atoms: tuple[BlueprintAtom, ...] = (),
    existing_modules: set[type[ModuleBase]] | None = None,
) -> Any:
    """Resolve a module ref to its provider.

    Returns an instance name, a module type (provider outside the blueprint),
    a ``DisabledModuleProxy``, or *None* (skip).
    """
    from dimos.core.coordination.blueprints import BlueprintAtom, DisabledModuleProxy

    m = bp.module.__name__
    s = module_ref.spec.__name__
    is_class_ref = is_module_type(spec)

    def satisfies(cls: type) -> bool:
        # A subclass IS-A the declared provider, so a deployment that swaps in a
        # subclass (extra ports, per-instance I/O) still satisfies the ref. Exact
        # identity would resolve to None here, silently.
        if is_class_ref:
            return isinstance(cls, type) and issubclass(cls, spec)
        return spec_structural_compliance(cls, spec)

    def module_of(candidate: Any) -> type[ModuleBase]:
        return candidate.module if isinstance(candidate, BlueprintAtom) else candidate

    def result_of(candidate: Any) -> Any:
        """The resolved provider, once a proxy can call every spec method on it."""
        if not is_class_ref:
            missing = spec_methods_without_rpc(module_of(candidate), spec)
            if missing:
                raise Exception(
                    _ref_msg(
                        m,
                        module_ref,
                        s,
                        f"{module_of(candidate).__name__} has {', '.join(missing)} without @rpc, "
                        "and a module reference can only call @rpc methods. Add @rpc to them.",
                    )
                )
        return candidate.name if isinstance(candidate, BlueprintAtom) else candidate

    def display(candidate: Any) -> str:
        return candidate.name if isinstance(candidate, BlueprintAtom) else candidate.__name__

    active_atoms = tuple(blueprint.active_blueprints)
    atom_candidates = active_atoms + existing_atoms
    atom_module_set = {candidate.module for candidate in atom_candidates}

    # Search the consumer's own namespace first so a per-robot consumer binds
    # to its own robot's provider instead of colliding with the other robots'.
    possible: list[Any] = []
    for level in _namespace_levels(_atom_namespace(bp.name)):
        possible = [
            other
            for other in atom_candidates
            if other != bp and _atom_namespace(other.name) == level and satisfies(other.module)
        ]
        if level == "" and existing_modules:
            possible += [
                mod_cls
                for mod_cls in existing_modules
                if mod_cls != bp.module and mod_cls not in atom_module_set and satisfies(mod_cls)
            ]
        if possible:
            break

    if not possible:
        if module_ref.optional:
            return None
        if is_class_ref:
            # The provider class is not in the blueprint; keep the class and
            # let get_instance resolve it (legacy behavior, possibly None).
            return spec
        disabled = next(
            (
                other.module
                for other in blueprint.blueprints
                if other.module in disabled_set and spec_structural_compliance(other.module, spec)
            ),
            None,
        )
        if disabled is not None:
            logger.warning(
                "Module ref unsatisfied because provider is disabled; installing no-op proxy",
                ref=module_ref.name,
                consumer=m,
                disabled_provider=disabled.__name__,
                spec=s,
            )
            return DisabledModuleProxy(s)
        raise Exception(_ref_msg(m, module_ref, s, "No module met that spec."))

    valid = [c for c in possible if is_class_ref or spec_annotation_compliance(module_of(c), spec)]

    if len(possible) == 1:
        if not valid:
            logger.warning(
                _ref_msg(
                    m,
                    module_ref,
                    s,
                    f"{display(possible[0])} met the spec structurally but had "
                    f"annotation mismatches.\nPlease either change the {s} spec "
                    f"or the {module_of(possible[0]).__name__} module.",
                )
            )
        return result_of(possible[0])

    if len(valid) == 1:
        return result_of(valid[0])

    if len(valid) > 1:
        raise Exception(
            _ref_msg(
                m,
                module_ref,
                s,
                f"Multiple modules met that spec: {[display(c) for c in valid]}.\n"
                f"To fix this use .remappings, for example:\n"
                f"    autoconnect(...).remappings([ ({m}, {module_ref.name!r}, "
                f"<ModuleThatHasTheRpcCalls>) ])",
            )
        )

    names = ", ".join(display(c) for c in possible)
    raise Exception(
        _ref_msg(
            m,
            module_ref,
            s,
            f"Some modules ({names}) met the spec structurally but had annotation mismatches.",
        )
    )


def _connect_module_refs(
    blueprint: Blueprint,
    module_coordinator: ModuleCoordinator,
    existing_atoms: tuple[BlueprintAtom, ...] = (),
    existing_modules: set[type[ModuleBase]] | None = None,
    remote_module_refs: Mapping[tuple[str, str], ModuleProxyProtocol] | None = None,
) -> None:
    from dimos.core.coordination.blueprints import DisabledModuleProxy
    from dimos.core.module import is_module_type
    from dimos.core.rpc_client import AsyncSpecProxy

    external_refs = dict(remote_module_refs or {})
    mod_and_mod_ref_to_proxy: dict[tuple[str, str], Any] = {
        (instance_key, name): replacement
        for (instance_key, name), replacement in blueprint.remapping_map.items()
        if is_spec(replacement) or is_module_type(replacement)
    }

    # Track the consumer's declared spec for each ref so we can wrap the proxy
    # below if the spec contains async-declared methods.
    declared_spec: dict[tuple[str, str], Any] = {}

    disabled_ref_proxies: dict[tuple[str, str], DisabledModuleProxy] = {}
    disabled_set = set(blueprint.disabled_modules_tuple)

    for bp in blueprint.active_blueprints:
        for module_ref in bp.module_refs:
            ref_key = (bp.name, module_ref.name)
            declared_spec[ref_key] = module_ref.spec
            if ref_key in external_refs:
                mod_and_mod_ref_to_proxy[ref_key] = external_refs.pop(ref_key)
                continue
            spec = mod_and_mod_ref_to_proxy.get((bp.name, module_ref.name), module_ref.spec)

            result = _resolve_single_ref(
                bp,
                module_ref,
                spec,
                blueprint,
                disabled_set,
                existing_atoms,
                existing_modules,
            )
            if result is None:
                mod_and_mod_ref_to_proxy.pop((bp.name, module_ref.name), None)
                continue
            if isinstance(result, DisabledModuleProxy):
                disabled_ref_proxies[bp.name, module_ref.name] = result
                mod_and_mod_ref_to_proxy.pop((bp.name, module_ref.name), None)
            else:
                mod_and_mod_ref_to_proxy[bp.name, module_ref.name] = result

    if external_refs:
        names = ", ".join(f"{module}.{ref}" for module, ref in sorted(external_refs))
        raise ValueError(f"Remote module references do not exist in the Blueprint: {names}")

    for (base_key, ref_name), target in mod_and_mod_ref_to_proxy.items():
        base_instance = module_coordinator.get_instance(base_key)
        is_remote = (base_key, ref_name) in (remote_module_refs or {})
        target_instance: Any = (
            target if is_remote else module_coordinator.get_instance(target)  # type: ignore[arg-type]
        )
        async_methods = _async_methods_of_spec(declared_spec.get((base_key, ref_name)))
        if async_methods:
            target_instance = AsyncSpecProxy(target_instance, async_methods)
        setattr(base_instance, ref_name, target_instance)
        base_instance.set_module_ref(ref_name, target_instance)
        with module_coordinator._modules_lock:
            if is_remote:
                module_coordinator._resolved_module_refs[base_key, ref_name] = target.remote_name
            elif isinstance(target, str):
                module_coordinator._resolved_module_refs[base_key, ref_name] = target
            else:
                target_keys = module_coordinator._instance_keys_of(cast("type[ModuleBase]", target))
                if target_keys:
                    module_coordinator._resolved_module_refs[base_key, ref_name] = target_keys[0]

    for (base_key, ref_name), proxy in disabled_ref_proxies.items():
        base_instance = module_coordinator.get_instance(base_key)
        setattr(base_instance, ref_name, proxy)
        base_instance.set_module_ref(ref_name, cast("Any", proxy))


def _async_methods_of_spec(spec: Any) -> frozenset[str]:
    if not is_spec(spec):
        return frozenset()
    names: set[str] = set()
    for cls in spec.__mro__:
        if cls is object:
            continue
        for attr_name, value in vars(cls).items():
            if attr_name.startswith("_"):
                continue
            if inspect.iscoroutinefunction(value):
                names.add(attr_name)
    return frozenset(names)


def _log_blueprint_graph(blueprint: Blueprint, module_coordinator: ModuleCoordinator) -> None:
    """Log the module graph to Rerun if a RerunBridgeModule is active."""
    bridges = [bp.name for bp in blueprint.active_blueprints if is_rerun_bridge(bp.module)]
    if not bridges:
        return

    if not shutil.which("dot"):
        logger.info(
            "graphviz not found, skipping blueprint graph. Install: sudo apt install graphviz"
        )
        return

    try:
        from dimos.core.introspection.blueprint.dot import render

        dot_code = render(blueprint)
        module_names = [bp.module.__name__ for bp in blueprint.active_blueprints]
        for name in bridges:
            module_coordinator.get_instance(name).log_blueprint_graph(dot_code, module_names)
    except Exception:
        logger.error("Failed to log blueprint graph to Rerun", exc_info=True)
