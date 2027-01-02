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

        adopt_workspace_pinned_domain(global_config)
        _adopt_hosted_run_session()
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
        descriptors = self._coord.call("list_modules", rpc_timeout=rpc_timeout)
        self._descriptors = {d.display_name: d for d in descriptors}
        return self._descriptors

    def _get_descriptor(self, name: str) -> ModuleDescriptor:
        with self._lock:
            if self._descriptors is None or name not in self._descriptors:
                self._refresh_descriptors()
            assert self._descriptors is not None
            if name in self._descriptors:
                return self._descriptors[name]

            matches = [d for d in self._descriptors.values() if d.class_name == name]
            if len(matches) == 1:
                return matches[0]
            if len(matches) > 1:
                instance_names = ", ".join(sorted(d.display_name for d in matches))
                raise ValueError(
                    f"Multiple instances of {name!r} are deployed "
                    f"({instance_names}); use the instance name."
                )
            raise KeyError(name)

    def list_module_names(self, timeout: float | None = None) -> list[str]:
        with self._lock:
            descriptors = self._refresh_descriptors(timeout)
            return list(descriptors.keys())

    def list_module_descriptors(self) -> list[ModuleDescriptor]:
        with self._lock:
            return list(self._refresh_descriptors().values())

    def list_stream_descriptors(self) -> list[StreamDescriptor]:
        with self._lock:
            if self._closed:
                raise RuntimeError("This module source has been stopped")
            return list(self._coord.call("list_streams", rpc_timeout=self._timeout))

    def get_module(self, name: str) -> ModuleHandle:
        with self._lock:
            descriptor = self._get_descriptor(name)
            remote_name = descriptor.rpc_name or descriptor.class_name
            instance_name = descriptor.display_name
            cached = self._cache.get(instance_name)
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
            self._cache[instance_name] = proxy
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
        with self._lock:
            entry = self._cache.pop(name, None)
            self._descriptors = None
            streams = [self._streams.pop(key) for key in list(self._streams) if key[0] == name]
        for stream in streams:
            stream.stop()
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
            deployed = set(self._refresh_descriptors())
            stale = {*self._cache, *(module for module, _ in self._streams)} - deployed
        for remote_name in stale | {name}:
            self.invalidate(remote_name)

    def unload_module_by_name(self, name: str) -> None:
        self._coord.call("unload_module_by_name", name)
        with self._lock:
            deployed = set(self._refresh_descriptors())
            undeployed = {*self._cache, *(module for module, _ in self._streams)} - deployed
        for remote_name in undeployed | {name}:
            self.invalidate(remote_name)

    def unload_module_by_class_name(self, class_name: str) -> None:
        self._coord.call("unload_module_by_class_name", class_name)
        with self._lock:
            deployed = set(self._refresh_descriptors())
            undeployed = {*self._cache, *(module for module, _ in self._streams)} - deployed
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


def _adopt_hosted_run_session() -> None:
    """Reach a hosted run in this domain through its Host's router, unless zenoh was set explicitly."""
    from dimos.core.run_registry import get_most_recent
    from dimos.experimental.memory.rust_cli_recorder import run_zenoh
    from dimos.protocol.service.zenohservice import split_csv

    adoptable = [
        field for field in _RUN_SESSION_FIELDS if field not in global_config.model_fields_set
    ]
    # Defaults first, so a run that moved or ended is looked up afresh on every connect.
    _set_unpinned(
        {
            field: type(global_config).model_fields[field].get_default(call_default_factory=True)
            for field in adoptable
        }
    )
    # Robot IPs name routers to dial too, so any usable one counts as choosing the routing explicitly.
    robot_ips = split_csv(f"{global_config.robot_ip or ''},{global_config.robot_ips or ''}")
    if (
        global_config.transport != "zenoh"
        or global_config.model_fields_set & {"zenoh_mode", "zenoh_connect"}
        or robot_ips
    ):
        return
    entry = get_most_recent(domain_id=global_config.domain_id)
    # A hosted run's domain is its run ID; its modules answer only through the Hosts' routers.
    if entry is None or entry.domain_id != entry.run_id:
        return
    saved = run_zenoh(entry)
    if saved is None or saved.session.get("mode") != "client":
        return
    connect = saved.session["connect"]
    assert isinstance(connect, list)
    session = {
        "zenoh_mode": "client",
        "zenoh_connect": ",".join(connect),
        "zenoh_multicast": False,
        "zenoh_scouting": False,
        # The run's session leaves shm out only when it is off.
        "zenoh_shm": saved.session.get("shm", True),
    }
    _set_unpinned({field: value for field, value in session.items() if field in adoptable})


_RUN_SESSION_FIELDS = (
    "zenoh_mode",
    "zenoh_connect",
    "zenoh_multicast",
    "zenoh_scouting",
    "zenoh_shm",
)


def _set_unpinned(values: Mapping[str, object]) -> None:
    """Set config fields without marking them explicit, so the next connect resolves them again."""
    for field, value in values.items():
        setattr(global_config, field, value)
        global_config.model_fields_set.discard(field)
