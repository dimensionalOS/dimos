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

"""A hosted fragment's coordinator: discovery also lists the run's modules on other Hosts."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from functools import partial
import threading
from typing import TYPE_CHECKING, Any, ClassVar

import zenoh

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator, ModuleDescriptor
from dimos.core.global_config import global_config
from dimos.core.rpc_client import RPCClient
from dimos.hosted.protocol import RUN_READY_KEY, RUN_WIRED_KEY, run_module_rpc_namespace
from dimos.protocol.service.zenohservice import ZenohConfig, default_session_pool
from dimos.utils.logging_config import setup_logger
from dimos.utils.safe_thread_map import safe_thread_map

if TYPE_CHECKING:
    from dimos.core.introspection.module.info import StreamDescriptor

logger = setup_logger()


class RunBoards:
    """The run's other fragments, present while their wired liveliness token is."""

    def __init__(self, run_id: str, host_id: str, other_host_ids: Iterable[str]) -> None:
        self.run_id = run_id
        self.host_id = host_id
        self.other_host_ids = tuple(other_host_ids)
        self._lock = threading.Lock()
        self._present: set[str] = set()
        self._waiting = set(self.other_host_ids)
        self._all_wired = threading.Event()
        self._on_leave: dict[str, list[Callable[[], None]]] = {}
        # The fragment's session's liveliness, opened by join().
        self._liveliness: zenoh.Liveliness
        # How to take back each token and subscriber this fragment declared.
        self._undeclare: list[Callable[[], None]] = []

    def join(self) -> None:
        """Mark this fragment wired, then wait until every other fragment has been."""
        # The fragment's own session: its config is only known once the build applied the run's pins.
        self._liveliness = default_session_pool.acquire(ZenohConfig()).liveliness()
        liveliness = self._liveliness
        token = liveliness.declare_token(
            RUN_WIRED_KEY.format(run_id=self.run_id, host_id=self.host_id)
        )
        subscriber = liveliness.declare_subscriber(
            RUN_WIRED_KEY.format(run_id=self.run_id, host_id="*"), self._on_token, history=True
        )
        self._undeclare += [subscriber.undeclare, token.undeclare]
        self._all_wired.wait()

    def present(self) -> set[str]:
        with self._lock:
            return set(self._present)

    def when_gone(self, host_id: str, callback: Callable[[], None]) -> Callable[[], None]:
        """Call ``callback`` once ``host_id`` leaves the run (now, if it is not in it); returns an unregister."""
        with self._lock:
            if host_id not in self._present:
                gone_now = True
            else:
                gone_now = False
                self._on_leave.setdefault(host_id, []).append(callback)
        if gone_now:
            callback()
            return lambda: None

        def forget() -> None:
            with self._lock:
                callbacks = self._on_leave.get(host_id, [])
                if callback in callbacks:
                    callbacks.remove(callback)

        return forget

    def mark_ready(self) -> None:
        """Say this fragment's modules ran their discovery hooks."""
        token = self._liveliness.declare_token(
            RUN_READY_KEY.format(run_id=self.run_id, host_id=self.host_id)
        )
        self._undeclare.append(token.undeclare)

    def when_all_ready(self, callback: Callable[[], None]) -> None:
        """Call ``callback`` once, on a thread of its own, when every other fragment is ready."""
        waiting = set(self.other_host_ids)
        lock = threading.Lock()

        def on_ready(sample: zenoh.Sample) -> None:
            if sample.kind != zenoh.SampleKind.PUT:
                return
            with lock:
                if not waiting:
                    return
                waiting.discard(str(sample.key_expr).rsplit("/", 1)[1])
                if waiting:
                    return
            threading.Thread(target=callback, name="run-all-ready", daemon=True).start()

        subscriber = self._liveliness.declare_subscriber(
            RUN_READY_KEY.format(run_id=self.run_id, host_id="*"), on_ready, history=True
        )
        self._undeclare.append(subscriber.undeclare)

    def close(self) -> None:
        # Only this fragment's own handles: the pooled session is shared and closes at exit.
        for undeclare in reversed(self._undeclare):
            undeclare()
        # This fragment is leaving the run, so every wait on another board's departure ends now.
        with self._lock:
            leaving = [callback for callbacks in self._on_leave.values() for callback in callbacks]
            self._on_leave.clear()
            self._present.clear()
        for callback in leaving:
            callback()

    def _on_token(self, sample: zenoh.Sample) -> None:
        host = str(sample.key_expr).rsplit("/", 1)[1]
        if host == self.host_id:
            return
        with self._lock:
            if sample.kind == zenoh.SampleKind.PUT:
                self._present.add(host)
                self._waiting.discard(host)
                if not self._waiting:
                    self._all_wired.set()
                return
            self._present.discard(host)
            leaving = self._on_leave.pop(host, [])
        for callback in leaving:
            callback()


class HostedModuleCoordinator(ModuleCoordinator):
    """Lists the run's modules on other Hosts beside its own, so a module finds them by discovery."""

    remote_modules: ClassVar[tuple[ModuleDescriptor, ...]] = ()
    boards: ClassVar[RunBoards | None] = None

    @classmethod
    def for_fragment(
        cls, remote_modules: Iterable[ModuleDescriptor], boards: RunBoards | None
    ) -> type[HostedModuleCoordinator]:
        """The class one fragment builds: ``build`` constructs it, so its inputs ride on the class."""
        return type(
            cls.__name__, (cls,), {"remote_modules": tuple(remote_modules), "boards": boards}
        )

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._run_ready = threading.Event()
        self._run_service: CoordinatorRPC | None = None
        # Held while serving or withdrawing the run's Coordinator, so a stop never misses one served late.
        self._run_service_lock = threading.Lock()
        # Set again by each start: whether this board joined the run, and the other boards' modules and streams.
        self._joined = False
        self._remote_modules: list[RPCClient] = []
        self._remote_streams: dict[str, list[StreamDescriptor]] = {}

    def serve_run(self) -> str | None:
        """Answer ``Coordinator`` for the whole run once every other board is ready; else say why not."""
        boards = type(self).boards
        if boards is not None and global_config.serve_coordinator_rpc:
            all_ready = threading.Event()

            def on_all_ready() -> None:
                all_ready.set()
                self._run_ready.set()

            boards.when_all_ready(on_all_ready)
            forget = [boards.when_gone(host, self._run_ready.set) for host in boards.other_host_ids]
            self._run_ready.wait()
            for forget_one in forget:
                forget_one()
            if not all_ready.is_set() and not self._shutdown_event.is_set():
                return "A board left the run before it was ready"
        with self._run_service_lock:
            if self._shutdown_event.is_set():
                return "Stopped before every board was ready"
            self._run_service = _serve_run_coordinator(self)
        return None

    def shutdown(self, *, requesting_module: str | None = None) -> None:
        super().shutdown(requesting_module=requesting_module)
        self._run_ready.set()

    def stop(self) -> None:
        # Outside clients lose the run's Coordinator before its workers stop; one not yet served never is.
        with self._run_service_lock:
            self._shutdown_event.set()
            if self._run_service is not None:
                self._run_service.stop()
                self._run_service = None
        self._run_ready.set()
        super().stop()

    def start(self) -> None:
        super().start()
        self._joined = False
        self._remote_modules = []
        for module in self.remote_modules:
            client = RPCClient(
                None,
                None,
                module.rpc_name,
                frozenset(module.rpc_names),
                instance_name=module.instance_name,
            )
            # Its stream list waits for the reply or the board's departure, so the query never expires on its own.
            client.rpc.rpc_timeouts["get_stream_descriptors"] = threading.TIMEOUT_MAX
            # The base stops these with its own remote clients.
            self._remote_module_ref_clients.append(client)
            self._remote_modules.append(client)
        # Fetched once per board join: a remote module's streams are fixed by its fragment.
        self._remote_streams = {}

    def list_modules(self) -> list[ModuleDescriptor]:
        live = [module for module in self.remote_modules if self._on_live_board(module.rpc_name)]
        return [*super().list_modules(), *live]

    def list_streams(self) -> list[StreamDescriptor]:
        boards = type(self).boards
        present = boards.present() if boards is not None else set()
        remote = [found for host, found in self._remote_streams.items() if host in present]
        return [*super().list_streams(), *(stream for found in remote for stream in found)]

    def _send_on_system_modules(self, check_startup: Callable[[], None] | None = None) -> None:
        boards = type(self).boards
        if boards is not None:
            # Through the startup calls, so a hangup while another board is still wiring ends the wait.
            self._startup_calls({"join_run": lambda: self._join_run(boards)}, check_startup)
        local = list(self._deployed_modules.values())
        live = [
            module for module in self._remote_modules if self._on_live_board(module.remote_name)
        ]
        modules = [*local, *live]
        for hook in ("on_system_modules", "on_system_modules_ready"):
            for module in local:
                if hook in getattr(module, "rpcs", ()):
                    callback = partial(getattr(module, hook), modules)
                    if check_startup is None:
                        callback()
                    else:
                        self._startup_calls({hook: callback}, check_startup)

    def _on_live_board(self, rpc_name: str) -> bool:
        """Whether the module at ``rpc_name`` is on a board still in the run."""
        boards = type(self).boards
        if boards is None:
            return False
        return any(
            rpc_name.startswith(run_module_rpc_namespace(boards.run_id, host) + "/")
            for host in boards.present()
        )

    def _join_run(self, boards: RunBoards) -> None:
        if not self._joined:
            boards.join()
            self._joined = True
        self._refresh_remote_streams(boards)

    def _refresh_remote_streams(self, boards: RunBoards) -> None:
        present = boards.present()
        streams = {host: found for host, found in self._remote_streams.items() if host in present}
        joined = [
            (module, host)
            for module in self._remote_modules
            for host in present - streams.keys()
            if module.remote_name.startswith(run_module_rpc_namespace(boards.run_id, host) + "/")
        ]
        fetched = safe_thread_map(joined, lambda pair: _streams_until_gone(boards, *pair))
        for (_module, host), found in zip(joined, fetched, strict=True):
            streams.setdefault(host, []).extend(found)
        self._remote_streams = streams


class RunCoordinatorListings:
    """The run's public ``Coordinator``: listings only, since one board cannot stop or change the whole run."""

    def __init__(self, coordinator: ModuleCoordinator) -> None:
        # Served by attribute name, so each RPC is an attribute here too.
        self.ping = coordinator.ping
        self.list_modules = coordinator.list_modules
        self.list_streams = coordinator.list_streams

    @property
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        return {
            "ping": self.ping,
            "list_modules": self.list_modules,
            "list_streams": self.list_streams,
        }


def _serve_run_coordinator(coordinator: ModuleCoordinator) -> CoordinatorRPC | None:
    """Answer ``Coordinator`` for the whole run, unless off or another stack owns the name."""
    if not global_config.serve_coordinator_rpc:
        return None
    try:
        return CoordinatorRPC.serve(RunCoordinatorListings(coordinator))
    except RuntimeError as error:
        logger.warning(f"hosted run: not serving Coordinator: {error}")
        return None


def _streams_until_gone(boards: RunBoards, module: RPCClient, host: str) -> list[StreamDescriptor]:
    """A module's streams on another board; none once that board leaves the run before answering."""
    answered = threading.Event()
    reply: list[Any] = []

    def on_reply(value: Any) -> None:
        reply.append(value)
        answered.set()

    unsubscribe = module.rpc.call(
        f"{module.remote_name}/get_stream_descriptors", ((), {}), on_reply
    )
    forget = boards.when_gone(host, answered.set)
    answered.wait()
    forget()
    unsubscribe()
    if not reply or isinstance(reply[0], BaseException):
        logger.warning("No stream list from a module on another Host", module=module.instance_name)
        return []
    return [descriptor._replace(module=module.instance_name) for descriptor in reply[0]]
