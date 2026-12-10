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

"""A hosted run's ``Coordinator``: lists every fragment's modules and sends restart/unload to the fragment running the module."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.hosted.deploy import DESCRIBE_TIMEOUT
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.module_coordinator import ModuleDescriptor
    from dimos.core.introspection.module.info import StreamDescriptor
    from dimos.protocol.rpc.spec import RPCSpec

logger = setup_logger()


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
        owners = [
            fragment
            for fragment in self._fragments
            if any(
                module.class_name == class_name
                for module in fragment.call("list_modules", rpc_timeout=DESCRIBE_TIMEOUT)
            )
        ]
        if not owners:
            raise ValueError(f"No deployed module with class name {class_name!r}")
        if len(owners) > 1:
            raise ValueError(f"Multiple instances of {class_name!r} are deployed")
        return owners[0]

    def _gather(self, method: str) -> list[Any]:
        found: list[Any] = []
        for fragment in self._fragments:
            try:
                found.extend(fragment.call(method, rpc_timeout=DESCRIBE_TIMEOUT))
            except TimeoutError:
                logger.warning(f"hosted run: {fragment.name} did not answer {method}")
        return found


def serve_hosted_run_coordinator(owners: Mapping[str, str]) -> Callable[[], None] | None:
    """Publish a ``Coordinator`` over the fragment coordinators in ``owners`` and return its stop; None (with a warning) if one already answers."""
    from dimos.core.transport_factory import rpc_backend

    client = rpc_backend()()
    client.start()
    try:
        served = CoordinatorRPC.serve(HostedRunCoordinator(client, owners))
    except RuntimeError as error:
        client.stop()
        logger.warning(f"hosted run: not serving Coordinator: {error}")
        return None

    def stop() -> None:
        served.stop()
        client.stop()

    return stop
