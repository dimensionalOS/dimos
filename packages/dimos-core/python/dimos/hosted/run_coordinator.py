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

from collections.abc import Callable, Iterable, Mapping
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
    """``Coordinator`` for a hosted run over the named fragments; ``fragment_timeout`` bounds each one's answer."""

    def __init__(
        self,
        rpc: RPCSpec,
        fragment_names: Iterable[str],
        fragment_timeout: float = FRAGMENT_TIMEOUT_S,
    ) -> None:
        # Only the fragments are kept: what each runs is asked when needed, since loads and unloads change it.
        self._fragments = [CoordinatorRPC(rpc, name) for name in sorted(set(fragment_names))]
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
        self._fragment_running(name).call(
            "restart_module_by_name", name, reload_source=reload_source, config=config
        )

    def restart_module_by_class_name(self, class_name: str, *, reload_source: bool = True) -> None:
        self._fragment_running(class_name, by_class=True).call(
            "restart_module_by_class_name", class_name, reload_source=reload_source
        )

    def unload_module_by_name(self, name: str) -> None:
        self._fragment_running(name).call("unload_module_by_name", name)

    def unload_module_by_class_name(self, class_name: str) -> None:
        self._fragment_running(class_name, by_class=True).call(
            "unload_module_by_class_name", class_name
        )

    def _fragment_running(self, wanted: str, *, by_class: bool = False) -> CoordinatorRPC:
        """The one fragment running the module (or class) ``wanted``; asked now, as a remembered map would go stale."""
        answers = self._ask_each("list_modules")
        silent = [fragment.name for fragment, modules in answers if modules is None]
        if silent:
            # A silent board may run it too, so "none" and "this one" can't be told apart.
            raise TimeoutError(f"Can't find {wanted!r}: {', '.join(silent)} did not answer")
        holders = [
            fragment
            for fragment, modules in answers
            if any(
                module.class_name == wanted
                if by_class
                else wanted in (module.instance_name, module.rpc_name)
                for module in modules or []
            )
        ]
        if not holders:
            raise ValueError(
                f"No deployed module with class name {wanted!r}"
                if by_class
                else f"{wanted!r} is not deployed"
            )
        if len(holders) > 1:
            raise ValueError(f"Multiple instances of {wanted!r} are deployed")
        return holders[0]

    def _gather(self, method: str) -> list[Any]:
        return [item for _, answer in self._ask_each(method) for item in answer or []]

    def _ask_each(self, method: str) -> list[tuple[CoordinatorRPC, list[Any] | None]]:
        """Each fragment with its answer; None for one that did not answer."""
        if not self._fragments:
            return []

        def ask(fragment: CoordinatorRPC) -> tuple[CoordinatorRPC, list[Any] | None]:
            try:
                return fragment, list(fragment.call(method, rpc_timeout=self._fragment_timeout))
            except TimeoutError:
                logger.warning(f"hosted run: {fragment.name} did not answer {method}")
                return fragment, None

        with ThreadPoolExecutor(max_workers=len(self._fragments)) as pool:
            return list(pool.map(ask, self._fragments))


def serve_hosted_run_coordinator(
    rpc: RPCSpec, fragment_names: Iterable[str]
) -> CoordinatorRPC | None:
    """Publish a ``Coordinator`` over the given fragment coordinators; None (with a warning) if one already answers.

    ``rpc`` reaches the fragments: the client of the Host router that deployed them (``root_rpc``). A default peer
    session would not link to that router, which has multicast off, and every fragment would time out.
    """
    try:
        served = CoordinatorRPC.serve(HostedRunCoordinator(rpc, fragment_names))
    except RuntimeError as error:
        logger.warning(f"hosted run: not serving Coordinator: {error}")
        return None
    return served
