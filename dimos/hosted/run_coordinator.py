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

"""The ``Coordinator`` RPC service for a hosted run: one view over every fragment's coordinator.

A hosted run has no single coordinator; each Host's fragment serves its own under
``runs/<run>/hosts/<host>/coordinator``. Clients that look for ``Coordinator`` (``Dimos.connect()``,
Desktop's gateway, the Controller's RPC buttons) get this instead: ``list_modules`` and ``list_streams``
gathered from every fragment, and restart and unload sent to the fragment that runs the module. Module RPCs
need nothing more, their names are global.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from concurrent.futures import ThreadPoolExecutor
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.module_coordinator import ModuleDescriptor
    from dimos.core.introspection.module.info import StreamDescriptor
    from dimos.protocol.rpc.spec import RPCSpec

logger = setup_logger()

# A fragment that doesn't answer within this is left out of a listing rather than stalling it. Fragments are asked
# at the same time, and this stays well under the 5 s a client allows for the whole call.
FRAGMENT_TIMEOUT_S = 2.0


class HostedRunCoordinator:
    """``Coordinator`` for a hosted run over ``owners``: module name to its fragment's coordinator."""

    def __init__(self, rpc: RPCSpec, owners: Mapping[str, str]) -> None:
        fragments = {name: CoordinatorRPC(rpc, name) for name in sorted(set(owners.values()))}
        self._fragments = list(fragments.values())
        self._owners = {module: fragments[name] for module, name in owners.items()}

    @property
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        return {
            "ping": self.ping,
            "list_modules": self.list_modules,
            "list_streams": self.list_streams,
            "restart_module_by_name": self.restart_module_by_name,
            "restart_module_by_class_name": self.restart_module_by_class_name,
            "unload_module_by_name": self.unload_module_by_name,
            "unload_module_by_class_name": self.unload_module_by_class_name,
        }

    def ping(self) -> str:
        return "pong"

    def list_modules(self) -> list[ModuleDescriptor]:
        return self._gather("list_modules")

    def list_streams(self) -> list[StreamDescriptor]:
        return self._gather("list_streams")

    def restart_module_by_name(
        self, name: str, *, reload_source: bool = True, config: Mapping[str, Any] | None = None
    ) -> None:
        self._owner(name).call(
            "restart_module_by_name", name, reload_source=reload_source, config=config
        )

    def restart_module_by_class_name(self, class_name: str, *, reload_source: bool = True) -> None:
        self._owner_of_class(class_name).call(
            "restart_module_by_class_name", class_name, reload_source=reload_source
        )

    def unload_module_by_name(self, name: str) -> None:
        self._owner(name).call("unload_module_by_name", name)

    def unload_module_by_class_name(self, class_name: str) -> None:
        self._owner_of_class(class_name).call("unload_module_by_class_name", class_name)

    def _owner(self, name: str) -> CoordinatorRPC:
        if name not in self._owners:
            raise ValueError(f"{name!r} is not deployed")
        return self._owners[name]

    def _owner_of_class(self, class_name: str) -> CoordinatorRPC:
        answers = self._ask_all("list_modules")
        silent = [fragment.name for fragment, modules in answers if modules is None]
        if silent:
            # A silent fragment may run the class too, so picking among the rest could act on the wrong one.
            raise TimeoutError(f"Can't find {class_name!r}: {', '.join(silent)} did not answer")
        owners = [
            fragment
            for fragment, modules in answers
            if modules is not None and any(module.class_name == class_name for module in modules)
        ]
        if not owners:
            raise ValueError(f"No deployed module with class name {class_name!r}")
        if len(owners) > 1:
            raise ValueError(f"Multiple instances of {class_name!r} are deployed")
        return owners[0]

    def _gather(self, method: str) -> list[Any]:
        return [item for _, answer in self._ask_all(method) for item in answer or []]

    def _ask_all(self, method: str) -> list[tuple[CoordinatorRPC, list[Any] | None]]:
        if not self._fragments:
            return []

        def ask(fragment: CoordinatorRPC) -> list[Any] | None:
            try:
                return list(fragment.call(method, rpc_timeout=FRAGMENT_TIMEOUT_S))
            except TimeoutError:
                logger.warning(f"hosted run: {fragment.name} did not answer {method}")
                return None

        with ThreadPoolExecutor(max_workers=len(self._fragments)) as pool:
            answers = list(pool.map(ask, self._fragments))
        return list(zip(self._fragments, answers, strict=True))


def serve_hosted_run_coordinator(rpc: RPCSpec, owners: Mapping[str, str]) -> CoordinatorRPC | None:
    """Publish a ``Coordinator`` over the given fragment coordinators; None (with a warning) if one already answers.

    ``rpc`` reaches the fragments: the client of the Host router that deployed them (``root_rpc``). A default peer
    session would not link to that router, which has multicast off, and every fragment would time out.
    """
    try:
        served = CoordinatorRPC.serve(HostedRunCoordinator(rpc, owners))
    except RuntimeError as error:
        logger.warning(f"hosted run: not serving Coordinator: {error}")
        return None
    return served
