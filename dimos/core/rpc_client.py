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

import asyncio
from collections.abc import Callable, Iterable
import functools
import inspect
from typing import TYPE_CHECKING, Any, ParamSpec, Protocol, TypeVar

from dimos.core.coordination.python_worker import Actor, MethodCallProxy
from dimos.core.stream import RemoteOut, RemoteStream
from dimos.core.transport_factory import rpc_backend
from dimos.protocol.rpc.spec import RPCSpec
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.introspection.module.info import StreamDescriptor
    from dimos.core.module import ModuleBase, SkillInfo

logger = setup_logger()

P = ParamSpec("P")
R = TypeVar("R")


class RpcCall:
    _rpc: RPCSpec | None
    _name: str
    _remote_name: str
    _unsub_fns: list  # type: ignore[type-arg]
    _stop_rpc_client: Callable[[], None] | None = None

    def __init__(
        self,
        original_method: Callable[..., Any] | None,
        rpc: RPCSpec,
        name: str,
        remote_name: str,
        unsub_fns: list,  # type: ignore[type-arg]
        stop_client: Callable[[], None] | None = None,
        *,
        instance_name: str | None = None,
    ) -> None:
        self._rpc = rpc
        self._name = name
        self._remote_name = remote_name
        self.instance_name = instance_name or remote_name
        self._unsub_fns = unsub_fns
        self._stop_rpc_client = stop_client

        self.__name__ = name
        self.__qualname__ = f"{self.__class__.__name__}.{name}"
        if original_method is not None:
            functools.update_wrapper(self, original_method)
            signature = inspect.signature(original_method)
            parameters = list(signature.parameters.values())
            if parameters and parameters[0].name in {"self", "cls"}:
                parameters = parameters[1:]
            self.__signature__ = signature.replace(parameters=parameters)

    @property
    def rpc_name(self) -> str:
        """The method name advertised by the remote module."""
        return self._name

    @property
    def remote_name(self) -> str:
        """The deployed module's RPC address."""
        return self._remote_name

    def set_rpc(self, rpc: RPCSpec) -> None:
        self._rpc = rpc

    def __call__(self, *args, **kwargs):  # type: ignore[no-untyped-def]
        return self.call_with_timeout(None, *args, **kwargs)

    def call_with_timeout(self, rpc_timeout: float | None, *args, **kwargs):  # type: ignore[no-untyped-def]
        """Call it, waiting `rpc_timeout` seconds for the answer (None: the RPC's own timeout)."""
        if not self._rpc:
            logger.warning("RPC client not initialized")
            return None

        # For stop, use call_nowait to avoid deadlock
        # (the remote side stops its RPC service before responding)
        if self._name == "stop":
            self._rpc.call_nowait(f"{self._remote_name}/{self._name}", (args, kwargs))
            if self._stop_rpc_client:
                self._stop_rpc_client()
            return None

        result, unsub_fn = self._rpc.call_sync(
            f"{self._remote_name}/{self._name}", (args, kwargs), rpc_timeout=rpc_timeout
        )
        self._unsub_fns.append(unsub_fn)
        return result

    def with_timeout(self, rpc_timeout: float) -> Callable[..., Any]:
        """This method, waiting up to ``rpc_timeout`` seconds for its reply instead of the
        RPC client's timeout for it (``rpc_timeouts``, ``default_rpc_timeout``)."""

        def call(*args: Any, **kwargs: Any) -> Any:
            if not self._rpc:
                raise RuntimeError("RPC client not initialized")
            result, unsub_fn = self._rpc.call_sync(
                f"{self._remote_name}/{self._name}", (args, kwargs), rpc_timeout=rpc_timeout
            )
            self._unsub_fns.append(unsub_fn)
            return result

        return call


def with_rpc_timeout(method: Callable[P, R], rpc_timeout: float) -> Callable[P, R]:
    """``method`` waiting up to ``rpc_timeout`` seconds for its reply when it is a module
    proxy's RPC (a long motion, say); any other callable as it is."""
    if isinstance(method, RpcCall):
        return method.with_timeout(rpc_timeout)
    return method


class ModuleProxyProtocol(Protocol):
    """Protocol for host-side handles to remote modules (worker or Docker)."""

    remote_name: str
    instance_name: str

    def build(self) -> None: ...
    def start(self) -> None: ...
    def stop(self) -> None: ...
    def stop_rpc_client(self) -> None: ...
    def get_skills(self) -> list[SkillInfo]: ...
    def get_stream_descriptors(self) -> list[StreamDescriptor]: ...
    def get_stream(self, name: str) -> RemoteOut[Any]: ...
    def set_transport(self, stream_name: str, transport: Any) -> bool: ...


class RPCClient:
    def __init__(
        self,
        actor_instance: Actor | None,
        actor_class: type[ModuleBase] | None,
        remote_name: str | None = None,
        rpcs: Iterable[str] | None = None,
        *,
        rpc: RPCSpec | None = None,
        stream_lookup: Callable[[str], RemoteOut[Any]] | None = None,
        instance_name: str | None = None,
    ) -> None:
        if rpc is None:
            self.rpc = rpc_backend()()
            self._owns_rpc = True
            self.rpc.start()
        else:
            self.rpc = rpc
            self._owns_rpc = False
        if actor_class is None:
            # Decoded in another process; the class stays out of the payload (see cbor_encode).
            assert remote_name is not None and rpcs is not None
        else:
            remote_name = remote_name or actor_class.__name__
            rpcs = actor_class.rpcs if rpcs is None else rpcs
        self.actor_class = actor_class
        self.remote_name = remote_name
        self.instance_name = instance_name or remote_name
        self.actor_instance = actor_instance
        self.rpcs = frozenset(rpcs)
        self._unsub_fns: list = []  # type: ignore[type-arg]
        # Resolves streams in remote mode, where there is no Actor to ask.
        self._stream_lookup = stream_lookup

    @classmethod
    def remote(
        cls,
        actor_class: type[ModuleBase],
        remote_name: str | None = None,
        *,
        rpc: RPCSpec | None = None,
    ) -> RPCClient:
        """Build an RPCClient with no parent-side Actor (cross-process clients)."""
        return cls(None, actor_class, remote_name, rpc=rpc)

    def stop_rpc_client(self) -> None:
        for unsub in self._unsub_fns:
            try:
                unsub()
            except Exception:
                pass

        self._unsub_fns = []

        if self.rpc and self._owns_rpc:
            self.rpc.stop()
            self.rpc = None  # type: ignore[assignment]

    def cbor_encode(self) -> dict[str, Any]:
        # The module class stays out of the payload: resolving it in another
        # worker would import the module and everything under it (a
        # SpatialMemory proxy alone pulls in transformers and torch). A proxy
        # only needs the rpc names; the class merely gives RpcCall a local
        # signature. remote_name must be included or proxies sent into workers
        # would fall back to class-name RPC topics. The parent-side Actor stays
        # behind too: receivers only call @rpc methods.
        return {
            "remote_name": self.remote_name,
            "instance_name": self.instance_name,
            "rpcs": sorted(self.rpcs),
        }

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> RPCClient:
        return cls(
            None, None, data["remote_name"], data["rpcs"], instance_name=data.get("instance_name")
        )

    def __dir__(self) -> list[str]:
        """Expose the module's RPCs for interactive discovery."""
        return sorted(self.rpcs)

    def get_stream(self, name: str) -> RemoteOut[Any]:
        """Get a subscription handle for a stream in a connected remote system."""
        if self._stream_lookup is None:
            raise AttributeError("Stream lookup is unavailable")
        return self._stream_lookup(name)

    # passthrough
    def __getattr__(self, name: str):  # type: ignore[no-untyped-def]
        # Check if accessing a known safe attribute to avoid recursion
        if name in {
            "__class__",
            "__init__",
            "__dict__",
            "__getattr__",
            "rpcs",
            "remote_name",
            "instance_name",
            "remote_instance",
            "actor_instance",
        }:
            raise AttributeError(f"{name} is not found.")

        if name in self.rpcs:
            original_method = getattr(self.actor_class, name, None)
            return RpcCall(
                original_method,
                self.rpc,
                name,
                self.remote_name,
                self._unsub_fns,
                self.stop_rpc_client,
                instance_name=self.instance_name,
            )

        if self.actor_instance is None:
            raise AttributeError(
                f"{self.instance_name!r} has no @rpc method named {name!r}; "
                f"this client was constructed without a parent-side Actor "
                f"(remote-mode), so non-@rpc attribute access is unavailable."
            )

        if inspect.isfunction(getattr(self.actor_class, name, None)):
            raise AttributeError(
                f"{self.instance_name}.{name} is a method without @rpc, so the worker cannot "
                "send it back; decorate it with @rpc to call it from the host"
            )

        # return super().__getattr__(name)
        # Try to avoid recursion by directly accessing attributes that are known
        result = self.actor_instance.__getattr__(name)

        # When streams are returned from the worker, their owner is an Actor
        # that crossed the pipe without its connection. Replace it with a
        # MethodCallProxy that can talk to the worker through the parent-side
        # Actor's pipe.
        if isinstance(result, RemoteStream):
            result.owner = MethodCallProxy(self.actor_instance)

        return result


class AsyncSpecProxy:
    """Wraps an RPCClient (or compatible proxy) so methods declared `async def`
    on the consumer's Spec are exposed as awaitables on the proxy.

    A consumer that types `ref: SomeSpec` where `SomeSpec` declares `async def
    foo` will see `self.ref.foo(x)` return an awaitable. The underlying RPC call
    is still synchronous over the wire.  The caller's event loop stays unblocked
    while the response round-trips.

    It is CBOR-encodable so `set_module_ref` can ship it across to the worker process.
    """

    def __init__(self, inner: Any, async_methods: frozenset[str]) -> None:
        # Use object.__setattr__ for clarity; we don't override __setattr__
        # but this mirrors how DisabledModuleProxy guards its internals.
        object.__setattr__(self, "_inner", inner)
        object.__setattr__(self, "_async_methods", async_methods)

    def __getattr__(self, name: str) -> Any:
        inner = object.__getattribute__(self, "_inner")
        attr = getattr(inner, name)
        async_methods = object.__getattribute__(self, "_async_methods")
        if name not in async_methods or not callable(attr):
            return attr

        def async_call(*args: Any, **kwargs: Any) -> Any:
            async def _run() -> Any:
                running = asyncio.get_running_loop()
                return await running.run_in_executor(None, lambda: attr(*args, **kwargs))

            return _run()

        return async_call

    def cbor_encode(self) -> dict[str, Any]:
        return {
            "inner": object.__getattribute__(self, "_inner"),
            "async_methods": sorted(object.__getattribute__(self, "_async_methods")),
        }

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> AsyncSpecProxy:
        return cls(data["inner"], frozenset(data["async_methods"]))


if TYPE_CHECKING:
    from dimos.core.module import Module

    # the class below is only ever used for type hinting
    # why? because the RPCClient instance is going to have all the methods of a Module
    # but those methods/attributes are super dynamic, so the type hints can't figure that out
    class ModuleProxy(RPCClient, Module):  # type: ignore[misc]
        def build(self) -> None: ...
        def start(self) -> None: ...
        def stop(self) -> None: ...
