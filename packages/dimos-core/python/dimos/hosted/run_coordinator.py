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
from dimos.hosted.protocol import run_coordinator_rpc_name, run_module_rpc_namespace
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.module_coordinator import ModuleDescriptor
    from dimos.core.introspection.module.info import StreamDescriptor
    from dimos.protocol.rpc.spec import RPCSpec

logger = setup_logger()

# a fragment that doesn't answer within its modules' wait plus half a second for the reply is left out of a listing
FRAGMENT_TIMEOUT_S = STREAM_QUERY_TIMEOUT_S + 0.5


class HostedRunCoordinator:
    """``Coordinator`` for run ``run_id`` over its Hosts' fragments; ``fragment_timeout`` bounds each one's answer."""

    def __init__(
        self,
        rpc: RPCSpec,
        run_id: str,
        host_ids: Iterable[str],
        fragment_timeout: float = FRAGMENT_TIMEOUT_S,
    ) -> None:
        # Only the fragments are kept: what each runs is asked when needed, since loads and unloads change it.
        self._fragments = [
            (
                CoordinatorRPC(rpc, run_coordinator_rpc_name(run_id, host_id)),
                run_module_rpc_namespace(run_id, host_id),
            )
            for host_id in sorted(set(host_ids))
        ]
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
        fragment, key = self._fragment_of_name(name)
        fragment.call("restart_module_by_name", key, reload_source=reload_source, config=config)

    def restart_module_by_class_name(self, class_name: str, *, reload_source: bool = True) -> None:
        self._fragment_of_class(class_name).call(
            "restart_module_by_class_name", class_name, reload_source=reload_source
        )

    def unload_module_by_name(self, name: str) -> None:
        fragment, key = self._fragment_of_name(name)
        fragment.call("unload_module_by_name", key)

    def unload_module_by_class_name(self, class_name: str) -> None:
        self._fragment_of_class(class_name).call("unload_module_by_class_name", class_name)

    def _fragment_of_name(self, name: str) -> tuple[CoordinatorRPC, str]:
        """The fragment running ``name``, and its key there; its key, its whole address or its reported name match."""
        answers = self._ask_each("list_modules")
        exact, reported = [], []
        for (fragment, modules), (_, namespace) in zip(answers, self._fragments, strict=True):
            for module in modules or []:
                key = module.rpc_name.removeprefix(namespace + "/")
                if name in (key, module.rpc_name):
                    exact.append((fragment, key))
                elif name == module.instance_name:
                    reported.append((fragment, key))
        silent = [fragment.name for fragment, modules in answers if modules is None]
        # Keys are unique in a run, so a key match stands while a board is silent; a reported name may be a class name.
        holders = exact or ([] if silent else reported)
        if len(holders) > 1:
            raise ValueError(f"Multiple modules named {name!r} are deployed")
        if holders:
            return holders[0]
        if silent:
            raise TimeoutError(f"Can't find {name!r}: {', '.join(silent)} did not answer")
        raise ValueError(f"{name!r} is not deployed")

    def _fragment_of_class(self, class_name: str) -> CoordinatorRPC:
        """The one fragment running ``class_name``; asked now, as a remembered map would go stale."""
        answers = self._ask_each("list_modules")
        silent = [fragment.name for fragment, modules in answers if modules is None]
        if silent:
            # A class can run on several boards, so a silent one may hold a second instance.
            raise TimeoutError(f"Can't find {class_name!r}: {', '.join(silent)} did not answer")
        holders = [
            fragment
            for fragment, modules in answers
            if any(module.class_name == class_name for module in modules or [])
        ]
        if not holders:
            raise ValueError(f"No deployed module with class name {class_name!r}")
        if len(holders) > 1:
            raise ValueError(f"Multiple instances of {class_name!r} are deployed")
        return holders[0]

    def _gather(self, method: str) -> list[Any]:
        return [item for _, answer in self._ask_each(method) for item in answer or []]

    def _ask_each(self, method: str) -> list[tuple[CoordinatorRPC, list[Any] | None]]:
        """Each fragment with its answer; None for one that did not answer."""
        fragments = [fragment for fragment, _ in self._fragments]
        if not fragments:
            return []

        def ask(fragment: CoordinatorRPC) -> tuple[CoordinatorRPC, list[Any] | None]:
            try:
                return fragment, list(fragment.call(method, rpc_timeout=self._fragment_timeout))
            except TimeoutError:
                logger.warning(f"hosted run: {fragment.name} did not answer {method}")
                return fragment, None

        with ThreadPoolExecutor(max_workers=len(fragments)) as pool:
            return list(pool.map(ask, fragments))


def serve_hosted_run_coordinator(
    rpc: RPCSpec, run_id: str, host_ids: Iterable[str]
) -> CoordinatorRPC | None:
    """Publish a ``Coordinator`` over the given fragment coordinators; None (with a warning) if one already answers.

    ``rpc`` reaches the fragments: the client of the Host router that deployed them (``root_rpc``). A default peer
    session would not link to that router, which has multicast off, and every fragment would time out.
    """
    try:
        served = CoordinatorRPC.serve(HostedRunCoordinator(rpc, run_id, host_ids))
    except RuntimeError as error:
        logger.warning(f"hosted run: not serving Coordinator: {error}")
        return None
    return served
