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

from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING, ClassVar

from dimos.core.coordination.module_coordinator import ModuleCoordinator, ModuleDescriptor
from dimos.core.rpc_client import RPCClient
from dimos.utils.logging_config import setup_logger
from dimos.utils.safe_thread_map import safe_thread_map

if TYPE_CHECKING:
    from dimos.core.introspection.module.info import StreamDescriptor

logger = setup_logger()


class HostedModuleCoordinator(ModuleCoordinator):
    """Lists the run's modules on other Hosts beside its own, so a module finds them by discovery."""

    remote_modules: ClassVar[tuple[ModuleDescriptor, ...]] = ()
    # Runs once before the first on_system_modules, e.g. to wait for the other Hosts' wiring
    before_system_modules: ClassVar[Callable[[], None] | None] = None

    @classmethod
    def for_fragment(
        cls,
        remote_modules: Sequence[ModuleDescriptor],
        before_system_modules: Callable[[], None] | None,
    ) -> type[HostedModuleCoordinator]:
        """The class one fragment builds: ``build`` constructs it, so its inputs ride on the class."""
        return type(
            cls.__name__,
            (cls,),
            {
                "remote_modules": tuple(remote_modules),
                "before_system_modules": staticmethod(before_system_modules)
                if before_system_modules is not None
                else None,
            },
        )

    def start(self) -> None:
        super().start()
        self._before_first_discovery = type(self).before_system_modules
        self._remote_modules: list[RPCClient] = []
        for module in self.remote_modules:
            client = RPCClient(
                None,
                None,
                module.rpc_name,
                frozenset(module.rpc_names),
                instance_name=module.instance_name,
            )
            # The base stops these with its own remote clients.
            self._remote_module_ref_clients.append(client)
            self._remote_modules.append(client)
        # Fetched once at discovery: a remote module's streams are fixed by its fragment.
        self._remote_streams: list[StreamDescriptor] = []

    def list_modules(self) -> list[ModuleDescriptor]:
        return [*super().list_modules(), *self.remote_modules]

    def list_streams(self) -> list[StreamDescriptor]:
        return [*super().list_streams(), *self._remote_streams]

    def _send_on_system_modules(self) -> None:
        if self._before_first_discovery is not None:
            self._before_first_discovery()
            self._before_first_discovery = None
        if self.remote_modules and not self._remote_streams:
            remote = safe_thread_map(self._remote_modules, _remote_stream_descriptors)
            self._remote_streams = [descriptor for found in remote for descriptor in found]
        local = list(self._deployed_modules.values())
        modules = [*local, *self._remote_modules]
        for hook in ("on_system_modules", "on_system_modules_ready"):
            for module in local:
                if hook in getattr(module, "rpcs", ()):
                    getattr(module, hook)(modules)


def _remote_stream_descriptors(module: RPCClient) -> list[StreamDescriptor]:
    """A module's streams on another Host; none if its Host does not answer."""
    try:
        return [
            descriptor._replace(module=module.instance_name)
            for descriptor in module.get_stream_descriptors()
        ]
    except TimeoutError:
        logger.warning("No stream list from a module on another Host", module=module.instance_name)
        return []
