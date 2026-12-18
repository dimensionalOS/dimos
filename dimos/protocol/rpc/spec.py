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

import asyncio
from collections.abc import Callable, Collection, Sequence
from dataclasses import dataclass
import threading
from types import MappingProxyType
from typing import Any, Protocol, overload


class Empty: ...


Args = tuple[Sequence[Any], dict[str, Any]]


# Where a module takes the calls of web pages, as (method name, WebRpcCall). Python serves
# it for every method, also those a native process serves: that process cannot read a WebRpcCall.
WEB_CALL = "_web_call"


@dataclass(frozen=True)
class WebRpcCall:
    """Unbound page arguments for one method of the module that gets them."""

    payload: bytes
    deadline: float  # monotonic clock of the bridge and workers on this host


# module that we can inspect for RPCs
class RPCInspectable(Protocol):
    @property
    def rpcs(self) -> dict[str, Callable]: ...  # type: ignore[type-arg]


# module.py and other places imports these constants and choose what to give RPCClient
# the RPCClient below does not use these constants directly (by design)
DEFAULT_RPC_TIMEOUT: float = 120.0
DEFAULT_RPC_TIMEOUTS: MappingProxyType[str, float] = MappingProxyType(
    {
        "build": 86400.0,  # 24h — docker builds, LFS downloads, etc.
        "start": 1200.0,
        "infer": 86400.0,  # an agent turn blocks until it ends
    }
)


class NoAnswerError(TimeoutError):
    """The one request of a `call_sync_once` got no answer. The method may have run."""


class RPCClient(Protocol):
    # call_sync resolves per-method overrides from rpc_timeouts,
    # falling back to default_rpc_timeout. These are set by
    # PubSubRPCMixin.__init__ at runtime.
    rpc_timeouts: dict[str, float]
    default_rpc_timeout: float

    # if we don't provide callback, we don't get a return unsub f
    @overload
    def call(self, name: str, arguments: Args, cb: None) -> None: ...

    # if we provide callback, we do get return unsub f
    @overload
    def call(self, name: str, arguments: Args, cb: Callable[[Any], None]) -> Callable[[], Any]: ...

    def call(self, name: str, arguments: Args, cb: Callable | None) -> Callable[[], Any] | None: ...  # type: ignore[type-arg]

    def call_nowait(self, name: str, arguments: Args) -> None: ...

    def call_sync(
        self, name: str, arguments: Args, rpc_timeout: float | None = None
    ) -> tuple[Any, Callable[[], None]]:
        if rpc_timeout is None:
            method = name.rsplit("/", 1)[-1]
            rpc_timeout = self.rpc_timeouts.get(name) or self.rpc_timeouts.get(
                method, self.default_rpc_timeout
            )
        event = threading.Event()

        def receive_value(val) -> None:  # type: ignore[no-untyped-def]
            event.result = val  # type: ignore[attr-defined]  # attach to event
            event.set()

        unsub_fn = self.call(name, arguments, receive_value)
        if not event.wait(rpc_timeout):
            # Retries register new callbacks. Remove this expired callback so
            # repeated timeouts do not accumulate entries in the shared response map.
            unsub_fn()
            raise TimeoutError(f"RPC call to '{name}' timed out after {rpc_timeout} seconds")

        # Check if the result is an exception and raise it
        result = event.result  # type: ignore[attr-defined]
        if isinstance(result, BaseException):
            raise result

        return result, unsub_fn

    def call_sync_once(self, name: str, arguments: Args) -> Any:
        """Like `call_sync`, but the request is never sent again, so the method runs at most once."""
        # A bus that publishes a request once, such as LCM.
        return self.call_sync(name, arguments)[0]

    async def call_async(self, name: str, arguments: Args) -> Any:
        loop = asyncio.get_running_loop()
        future = loop.create_future()

        def receive_value(val) -> None:  # type: ignore[no-untyped-def]
            if isinstance(val, BaseException):
                loop.call_soon_threadsafe(future.set_exception, val)
            else:
                loop.call_soon_threadsafe(future.set_result, val)

        self.call(name, arguments, receive_value)

        return await future


class RPCServer(Protocol):
    def serve_rpc(self, f: Callable, name: str) -> Callable[[], None]: ...  # type: ignore[type-arg]

    def call_address(self, name: str) -> dict[str, str]:
        """Where rpc ``name`` is served on the wire, for a process that serves it without this class."""
        raise NotImplementedError

    def serve_module_rpc(
        self, module: RPCInspectable, name: str | None = None, *, skip: Collection[str] = ()
    ) -> None:
        rpcs = module.rpcs
        for fname in rpcs:
            # Served at the same address by someone else, e.g. a native module's own process.
            if fname in skip:
                continue
            if not name:
                name = module.__class__.__name__

            def override_f(*args, fname=fname, **kwargs):  # type: ignore[no-untyped-def]
                return getattr(module, fname)(*args, **kwargs)

            topic = name + "/" + fname
            self.serve_rpc(override_f, topic)

        def call_from_page(fname: str, call: WebRpcCall) -> Any:
            # Only a page call needs the web codec in the module's worker.
            from dimos.web.relay_bridge.rpc_codec import RefusedCall, invoke_web_rpc

            # Any peer on the bus can call this address, so the bridge's checks do not cover it.
            if fname not in rpcs:
                return RefusedCall("unknown_method", f"the module has no RPC named {fname!r}")
            return invoke_web_rpc(getattr(module, fname), call)

        self.serve_rpc(call_from_page, f"{name or module.__class__.__name__}/{WEB_CALL}")


class RPCSpec(RPCServer, RPCClient):
    def start(self) -> None:
        if hasattr(super(), "start"):
            super().start()  # type: ignore[misc]

    def stop(self) -> None:
        if hasattr(super(), "stop"):
            super().stop()  # type: ignore[misc]
