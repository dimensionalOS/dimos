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
from dimos.core.coordination.module_coordinator import STREAM_QUERY_TIMEOUT_S
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.module_coordinator import ModuleDescriptor
    from dimos.core.introspection.module.info import StreamDescriptor
    from dimos.protocol.rpc.spec import RPCSpec

logger = setup_logger()

# a fragment that doesn't answer within its modules' wait plus half a second for the reply is left out of a listing
FRAGMENT_TIMEOUT_S = STREAM_QUERY_TIMEOUT_S + 0.5


class HostedRunCoordinator:
    """``Coordinator`` for a hosted run; ``owners`` maps each module to its fragment, ``fragment_timeout`` bounds each one's answer."""

    def __init__(
        self,
        rpc: RPCSpec,
        owners: Mapping[str, str],
        fragment_timeout: float = FRAGMENT_TIMEOUT_S,
    ) -> None:
        fragments = {name: CoordinatorRPC(rpc, name) for name in sorted(set(owners.values()))}
        self._owners = {module: fragments[name] for module, name in owners.items()}
        self._fragment_timeout = fragment_timeout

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
        self._fragment_of_class(class_name).call(
            "restart_module_by_class_name", class_name, reload_source=reload_source
        )

    def unload_module_by_name(self, name: str) -> None:
        self._owner(name).call("unload_module_by_name", name)
        # pop, not del: an overlapping unload of the same name may have removed it already.
        self._owners.pop(name, None)

    def unload_module_by_class_name(self, class_name: str) -> None:
        # Names it removed stay here: their board answers "not deployed" for them.
        self._fragment_of_class(class_name).call("unload_module_by_class_name", class_name)

    def _owner(self, name: str) -> CoordinatorRPC:
        if name not in self._owners:
            raise ValueError(f"{name!r} is not deployed")
        return self._owners[name]

    def _fragment_of_class(self, class_name: str) -> CoordinatorRPC:
        # Asked now, not remembered from launch: a failed restart or a lost unload reply would leave a memory stale.
        fragments = self._fragments()
        answers = self._ask_each("list_modules", fragments)
        silent = [
            fragment.name
            for fragment, modules in zip(fragments, answers, strict=True)
            if modules is None
        ]
        if silent:
            # A silent board may run the class too, so "none" and "this one" can't be told apart.
            raise TimeoutError(f"Can't find {class_name!r}: {', '.join(silent)} did not answer")
        holders = [
            fragment
            for fragment, modules in zip(fragments, answers, strict=True)
            for module in modules or []
            if module.class_name == class_name
        ]
        if not holders:
            raise ValueError(f"No deployed module with class name {class_name!r}")
        if len(holders) > 1:
            raise ValueError(f"Multiple instances of {class_name!r} are deployed")
        return holders[0]

    def _gather(self, method: str) -> list[Any]:
        fragments = self._fragments()
        return [item for answer in self._ask_each(method, fragments) for item in answer or []]

    def _fragments(self) -> list[CoordinatorRPC]:
        """The fragments that still run a module; one whose modules were all unloaded by name has none to ask about."""
        return list({id(fragment): fragment for fragment in list(self._owners.values())}.values())

    def _ask_each(self, method: str, fragments: list[CoordinatorRPC]) -> list[list[Any] | None]:
        """Each fragment's answer, in order; None for one that did not answer."""
        if not fragments:
            return []

        def ask(fragment: CoordinatorRPC) -> list[Any] | None:
            try:
                return list(fragment.call(method, rpc_timeout=self._fragment_timeout))
            except TimeoutError:
                logger.warning(f"hosted run: {fragment.name} did not answer {method}")
                return None

        with ThreadPoolExecutor(max_workers=len(fragments)) as pool:
            return list(pool.map(ask, fragments))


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
