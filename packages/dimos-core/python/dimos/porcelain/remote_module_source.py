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

from collections.abc import Mapping
import functools
import importlib
import threading
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleDescriptor
from dimos.core.coordination.module_names import ModuleNames, select, selecting_names
from dimos.core.global_config import global_config
from dimos.core.introspection.module.info import StreamDescriptor
from dimos.core.rpc_client import RPCClient
from dimos.core.run_registry import adopt_workspace_pinned_domain
from dimos.core.stream import RemoteOut
from dimos.core.transport import WebRTCAudioTransport, WebRTCTransport, WebRTCVideoTransport
from dimos.porcelain.module_handle import ModuleHandle, RemoteModuleProxy
from dimos.porcelain.module_source import ModuleSource
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint

logger = setup_logger()


class RemoteModuleSource(ModuleSource):
    """Module source connected to a separately running coordinator over RPC.

    The coordinator may be on the same host; "remote" distinguishes this from
    the in-process coordinator owned by ``Dimos.run()``.
    """

    is_remote = True

    def __init__(self, *, timeout: float = 5.0) -> None:
        self._timeout = timeout
        self._cache: dict[str, RPCClient | RemoteModuleProxy] = {}
        self._descriptors: dict[str, ModuleDescriptor] | None = None
        self._streams: dict[tuple[str, str], RemoteOut[Any]] = {}
        self._lock = threading.RLock()
        self._closed = False
        # False once the coordinator refused list_modules(with_keys=True): it predates keys in the listing.
        self._lists_keys = True

        adopt_workspace_pinned_domain(global_config)
        try:
            self._coord = CoordinatorRPC.connect(timeout=timeout)
        except TimeoutError:
            raise RuntimeError(
                "No running DimOS coordinator found on the configured transport bus. "
                "Start one with `dimos run <blueprint>` or enter a coordinator loop "
                "from Python."
            ) from None

    def _refresh_descriptors(self, timeout: float | None = None) -> dict[str, ModuleDescriptor]:
        if self._closed:
            raise RuntimeError("This module source has been stopped")
        rpc_timeout = self._timeout if timeout is None else min(timeout, self._timeout)
        self._index(self._coord.call("list_modules", rpc_timeout=rpc_timeout))
        assert self._descriptors is not None
        return self._descriptors

    def _index(self, descriptors: list[ModuleDescriptor]) -> None:
        self._descriptors = {descriptor.display_name: descriptor for descriptor in descriptors}

    def _running(self, timeout: float | None = None) -> list[tuple[ModuleDescriptor, ModuleNames]]:
        """The modules running now, each with what it can be named by; asked live, so a lookup never goes stale."""
        return [
            (
                descriptor,
                ModuleNames(
                    key,
                    descriptor.rpc_name or descriptor.class_name,
                    descriptor.display_name,
                    descriptor.class_name,
                ),
            )
            for descriptor, key in self.list_keyed_module_descriptors(timeout)
        ]

    def list_module_names(self, timeout: float | None = None) -> list[str]:
        with self._lock:
            return selecting_names([names for _, names in self._running(timeout)])

    def list_module_descriptors(self) -> list[ModuleDescriptor]:
        with self._lock:
            return list(self._refresh_descriptors().values())

    def list_stream_descriptors(self) -> list[StreamDescriptor]:
        with self._lock:
            if self._closed:
                raise RuntimeError("This module source has been stopped")
            return list(self._coord.call("list_streams", rpc_timeout=self._timeout))

    def list_keyed_module_descriptors(
        self, timeout: float | None = None
    ) -> list[tuple[ModuleDescriptor, str | None]]:
        with self._lock:
            if self._closed:
                raise RuntimeError("This module source has been stopped")
            rpc_timeout = self._timeout if timeout is None else min(timeout, self._timeout)
            if self._lists_keys:
                try:
                    keyed = self._coord.call(
                        "list_modules", rpc_timeout=rpc_timeout, with_keys=True
                    )
                except TypeError:
                    # Its reply says it takes no with_keys; a timeout is not that, and raises.
                    self._lists_keys = False
                else:
                    self._index([descriptor for descriptor, _ in keyed])
                    return [(descriptor, key) for descriptor, key in keyed]
            return [
                (descriptor, None) for descriptor in self._refresh_descriptors(timeout).values()
            ]

    def get_module(self, name: str) -> ModuleHandle:
        with self._lock:
            running = self._running()
            descriptor, names = running[select(name, [names for _, names in running])]
            remote_name = names.address
            instance_name = descriptor.display_name
            # By address: two modules may share a listed name, never an address.
            cached = self._cache.get(remote_name)
            if cached is not None:
                return cached

            proxy: RPCClient | RemoteModuleProxy
            try:
                module_path, class_name = descriptor.qualified_path.rsplit(".", 1)
                cls = getattr(importlib.import_module(module_path), class_name)
                proxy = RPCClient(
                    None,
                    cls,
                    remote_name,
                    rpc=self._coord.rpc,
                    instance_name=instance_name,
                    stream_lookup=functools.partial(self._get_stream, instance_name),
                )
            except (ImportError, AttributeError):
                proxy = RemoteModuleProxy(
                    self._coord.rpc,
                    remote_name,
                    set(descriptor.rpc_names),
                    functools.partial(self._get_stream, instance_name),
                    instance_name=instance_name,
                )
            self._cache[remote_name] = proxy
            return proxy

    def _get_stream(self, instance_name: str, name: str) -> RemoteOut[Any]:
        with self._lock:
            if self._closed:
                raise RuntimeError("This module source has been stopped")
            key = (instance_name, name)
            if key not in self._streams:
                descriptor = next(
                    (d for d in self.list_stream_descriptors() if (d.module, d.name) == key), None
                )
                if descriptor is None:
                    raise AttributeError(f"{instance_name!r} has no stream named {name!r}")
                spec = descriptor.transport
                if issubclass(
                    spec.cls, (WebRTCTransport, WebRTCVideoTransport, WebRTCAudioTransport)
                ):
                    raise NotImplementedError(
                        "WebRTC stream subscriptions require an operator client; "
                        "use the hosted teleop client."
                    )
                # Expose a subscription view for inputs, outputs and IO ports. Only the
                # requested stream's transport is built; descriptors are data.
                self._streams[key] = RemoteOut(descriptor.type, name, instance_name, spec.build())
            return self._streams[key]

    def invalidate(self, name: str) -> None:
        """Drop the proxies and streams of the module ``name`` was: its address, key or listed name."""
        with self._lock:
            entries = [
                self._cache.pop(address)
                for address, proxy in list(self._cache.items())
                if name in (address, proxy.instance_name) or address.endswith(f"/{name}")
            ]
            self._descriptors = None
            streams = [self._streams.pop(key) for key in list(self._streams) if key[0] == name]
        for stream in streams:
            stream.stop()
        for entry in entries:
            if isinstance(entry, RPCClient):
                try:
                    entry.stop_rpc_client()
                except Exception:
                    logger.warning("Failed to release proxy for %s", name, exc_info=True)

    def load_blueprint_by_name(self, name: str) -> None:
        self._coord.call("load_blueprint_by_name", name)

    def load_blueprint(self, blueprint: Blueprint) -> None:
        self._coord.call("load_blueprint", blueprint)

    def restart_module_by_class_name(self, class_name: str, *, reload_source: bool) -> None:
        self._coord.call("restart_module_by_class_name", class_name, reload_source=reload_source)
        self.invalidate(class_name)

    def restart_module_by_name(
        self, name: str, *, reload_source: bool, config: Mapping[str, Any] | None = None
    ) -> None:
        self._coord.call("restart_module_by_name", name, reload_source=reload_source, config=config)
        with self._lock:
            stale = self._gone()
        for remote_name in stale | {name}:
            self.invalidate(remote_name)

    def unload_module_by_name(self, name: str) -> None:
        self._coord.call("unload_module_by_name", name)
        with self._lock:
            undeployed = self._gone()
        for remote_name in undeployed | {name}:
            self.invalidate(remote_name)

    def _gone(self) -> set[str]:
        """Proxies (by address) and streams (by module name) of modules no longer running."""
        running = self._refresh_descriptors().values()
        addresses = {descriptor.rpc_name or descriptor.class_name for descriptor in running}
        listed = {descriptor.display_name for descriptor in running}
        return {address for address in self._cache if address not in addresses} | {
            module for module, _ in self._streams if module not in listed
        }

    def unload_module_by_class_name(self, class_name: str) -> None:
        self._coord.call("unload_module_by_class_name", class_name)
        with self._lock:
            undeployed = self._gone()
        for instance_name in undeployed:
            self.invalidate(instance_name)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            entries = list(self._cache.values())
            streams = list(self._streams.values())
            self._cache.clear()
            self._descriptors = None
            self._streams.clear()
        # Never hold the source lock while waiting for dispatch threads.
        for entry in entries:
            if isinstance(entry, RPCClient):
                try:
                    entry.stop_rpc_client()
                except Exception:
                    pass
        for stream in streams:
            stream.stop()
        try:
            self._coord.stop()
        except Exception:
            pass
