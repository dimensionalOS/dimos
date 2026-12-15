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

"""Module RPC calls from web pages (docs/web/rpc.md).

The relay forwards a page's call as an @rpc frame. The bridge checks that the
method may be called, finds the module through the Coordinator and sends it
the arguments to bind against its live signature. Every call gets one result:

- rejected: the method did not run (not allowed, unknown, bad argument, busy).
- failed: it ran and raised, or its result cannot be sent.
- unknown: no answer within the timeout, or the module went away before it
  answered. It may have run.

One name is not a module's: `Coordinator.list_modules`. The bridge answers it
itself with the running modules and their RPC names, so a page can find a
module without knowing any name.

A call reaches its module at most once. The module RPC client on the Zenoh bus
asks again when a query ends without a reply, which would run a call a second
time in a module that died and came back, so the bridge sends that one query
itself (`_ask_once`).

Threading: frames arrive on the module loop, which only admits a call and
starts its timeout. Lookup and dispatch run on an executor thread. The module
decodes the arguments, the bridge encodes the result on its RPC thread, and a call is
settled on the loop again, so a large body never holds the loop.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass, field
import functools
import threading
import time
from typing import Any, Literal

import zenoh
import zenoh.handlers

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.rpc.rpc_utils import RemoteError, deserialize_exception
from dimos.protocol.rpc.spec import WEB_CALL, Args, RPCClient, WebRpcCall
from dimos.protocol.rpc.zenohrpc import EXCEPTION_ENCODING, ZenohRPC
from dimos.utils.logging_config import setup_logger
from dimos.web.relay_bridge import rpc_codec
from dimos.web.relay_bridge.protocol import (
    LIFECYCLE_METHODS,
    MAX_RPC_BODY_BYTES,
    MAX_RPC_TOKEN_LEN,
    DataFrame,
)

logger = setup_logger()

RPC_TIMEOUT_S = 120.0
# Calls in flight at once. One more is rejected as busy. A call in flight
# holds a timer here, and its result (16 MiB at most) until the relay took it.
MAX_CALLS = 256
# How long a module listing answers lookups. A name it does not hold asks for
# a new one at once: a module may have started after the blueprint.
_LISTING_TTL_S = 2.0
_LISTING_TIMEOUT_S = 2.0
# The one name that is not a module's: the bridge answers it itself. A page
# needs no module name to ask it, and the bridge's own name is not fixed
# (cockpit() can generate its class).
_LIST_MODULES = f"{CoordinatorRPC.NAME}.list_modules"
_MAX_MESSAGE_LEN = 1000

Outcome = Literal["rejected", "failed", "unknown"]
# Sends one result frame: its meta and its payload.
Send = Callable[[dict[str, Any], bytes], None]


class RpcRefusedError(Exception):
    """A call that ends without the method running."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


def _ask_once(
    rpc: ZenohRPC,
    name: str,
    arguments: Args,
    answered: Callable[[Any], None],
    unanswered: Callable[[], None],
) -> None:
    """Send the one Zenoh query of a module RPC call and never send it again.

    `answered` gets the result, or the exception the method raised.
    `unanswered` runs when the query ends without either: no module took it,
    or the one that did is gone.
    """
    replied = threading.Event()

    def on_reply(reply: zenoh.Reply) -> None:
        error = reply.err
        if error is not None and error.encoding != EXCEPTION_ENCODING:
            return
        replied.set()
        try:
            if error is None:
                result = decode(reply.ok.payload.to_bytes())  # type: ignore[union-attr]
            else:
                result = deserialize_exception(decode(error.payload.to_bytes()))
        except Exception as e:
            # A reply this process cannot decode: the method ran, so the page
            # gets the failure instead of waiting for the timeout.
            result = e
        answered(result)

    def on_end() -> None:
        if not replied.is_set():
            unanswered()

    rpc.session.get(
        rpc.call_address(name)["key"],
        zenoh.handlers.Callback(on_reply, drop=on_end),
        target=zenoh.QueryTarget.ALL,
        consolidation=zenoh.ConsolidationMode.NONE,
        congestion_control=zenoh.CongestionControl.BLOCK,
        # Past the bridge's own timer, so a slow call ends as a timeout.
        timeout=RPC_TIMEOUT_S + 5.0,
        payload=encode(arguments),
    )


@dataclass(slots=True)
class _Call:
    id: str
    send: Send
    deadline: float
    timer: asyncio.TimerHandle
    done: threading.Event = field(default_factory=threading.Event)
    # Removes the response callback of a call nobody waits for any more.
    cancel: Callable[[], Any] | None = None

    def pending(self) -> bool:
        return not self.done.is_set() and time.monotonic() < self.deadline

    def close(self) -> None:
        self.done.set()
        self.timer.cancel()
        if self.cancel is not None:
            self.cancel()


class RpcHandler:
    """Serves page calls for one bridge.

    Args:
        rpc: The bridge module's own RPC client.
        loop: The bridge module's loop. `on_frame` and `close` run on it.
        namespace: The run namespace where the owning coordinator serves its module listing.
        methods: The declared "Instance.method" names.
        allow_all: Local access: every RPC of every module is callable, except the
            lifecycle methods, which no page may call.
    """

    def __init__(
        self,
        rpc: RPCClient,
        loop: asyncio.AbstractEventLoop,
        *,
        namespace: str,
        methods: frozenset[str],
        allow_all: bool,
    ) -> None:
        self._rpc = rpc
        self._loop = loop
        self._listing_address = f"{namespace or CoordinatorRPC.NAME}/list_modules"
        self._namespace = f"{namespace}/" if namespace else ""
        self._methods = methods
        self._allow_all = allow_all
        self._calls: dict[str, _Call] = {}
        self._lock = threading.Lock()
        self._modules: dict[str, tuple[str, frozenset[str]]] = {}
        self._listed_at = float("-inf")

    def on_frame(self, frame: DataFrame, send: Send) -> None:
        """Admit one call frame. `send` carries its result back, at most once."""
        meta = frame.header.meta or {}
        call_id, method = meta.get("id"), meta.get("method")
        if not isinstance(call_id, str) or not 1 <= len(call_id) <= MAX_RPC_TOKEN_LEN:
            logger.warning("dropping an RPC frame without a usable id")
            return
        if call_id in self._calls:
            send(_error(call_id, "rejected", "duplicate_request", "this id is in flight"), b"")
            return
        if len(self._calls) >= MAX_CALLS:
            message = f"{MAX_CALLS} calls are already in flight"
            send(_error(call_id, "rejected", "busy", message), b"")
            return
        deadline = time.monotonic() + RPC_TIMEOUT_S
        timer = self._loop.call_later(RPC_TIMEOUT_S, self._timeout, call_id)
        call = self._calls[call_id] = _Call(call_id, send, deadline, timer)
        work = self._loop.run_in_executor(None, self._run, call, method, frame.payload)
        call.cancel = work.cancel

    def _timeout(self, call_id: str) -> None:
        meta = _error(call_id, "unknown", "timeout", f"no result within {RPC_TIMEOUT_S:.0f} s")
        self._settle(self._calls[call_id], meta, b"")

    def close(self) -> None:
        """Drop the calls in flight. Their pages see the connection end."""
        for call in self._calls.values():
            call.close()
        self._calls.clear()

    def _run(self, call: _Call, method: Any, payload: bytes) -> None:
        """Executor thread: everything up to handing the call to the module."""
        if not call.pending():
            return
        try:
            if not isinstance(method, str) or not (self._allow_all or method in self._methods):
                raise RpcRefusedError(
                    "not_allowed", "this robot does not let pages call the method"
                )
            if method.rpartition(".")[2] in LIFECYCLE_METHODS:
                raise RpcRefusedError("not_allowed", "a page cannot call a lifecycle method")
            if method == _LIST_MODULES:
                self._on_result(call, self._listing())
                return
            module, name = self._resolve(method)
            address = f"{module}/{WEB_CALL}"
            arguments: Args = ([name, WebRpcCall(payload, call.deadline)], {})
            answered = functools.partial(self._on_result, call)
            gone = _error(
                call.id, "unknown", "no_answer", "the module went away before it answered"
            )
            cancel = None
            if not call.pending():
                return
            if isinstance(self._rpc, ZenohRPC):
                unanswered = functools.partial(self._settle_soon, call, gone, b"")
                _ask_once(self._rpc, address, arguments, answered, unanswered)
            else:
                # A bus that publishes a request once, such as LCM.
                cancel = self._rpc.call(address, arguments, answered)
        except RpcRefusedError as e:
            self._settle_soon(call, _error(call.id, "rejected", e.code, str(e)), b"")
            return
        except Exception as e:
            # Nothing was sent to the module, and the page must still get its answer.
            logger.exception("relay bridge: preparing an RPC call failed", method=method)
            message = f"{type(e).__name__}: {e}"
            self._settle_soon(call, _error(call.id, "rejected", "internal", message), b"")
            return
        if cancel is not None:
            self._loop.call_soon_threadsafe(self._sent, call, cancel)

    def _sent(self, call: _Call, cancel: Callable[[], Any]) -> None:
        if call.done.is_set():
            cancel()  # already settled: the result came first, or the timeout
        else:
            call.cancel = cancel

    def _resolve(self, method: str) -> tuple[str, str]:
        """The RPC address of the module of a declared method on this run, and the method's name."""
        instance, _, name = method.rpartition(".")
        with self._lock:
            stale = time.monotonic() - self._listed_at > _LISTING_TTL_S
            if stale or instance not in self._modules:
                self._list_modules()
            module = self._modules.get(instance)
            if module is None:
                raise RpcRefusedError("unknown_module", f"no running module is named {instance!r}")
            address, rpc_names = module
            if name not in rpc_names:
                raise RpcRefusedError("unknown_method", f"{instance} has no RPC named {name!r}")
        return address, name

    def _listing(self) -> dict[str, list[str]]:
        """What a page gets for the listing: instance name -> RPC names, asked anew."""
        with self._lock:
            self._list_modules()
            return {name: sorted(rpcs) for name, (_, rpcs) in self._modules.items()}

    def _list_modules(self) -> None:
        try:
            descriptors, _ = self._rpc.call_sync(
                self._listing_address, ([], {}), rpc_timeout=_LISTING_TIMEOUT_S
            )
        except TimeoutError as e:
            raise RpcRefusedError("unavailable", "no Coordinator answers on this robot") from e
        self._modules = {
            d.display_name: (d.rpc_name, frozenset(d.rpc_names) - LIFECYCLE_METHODS)
            for d in descriptors
            if d.rpc_name.startswith(self._namespace)
        }
        self._listed_at = time.monotonic()

    def _on_result(self, call: _Call, result: Any) -> None:
        """Off the loop: the call was answered with a value or an exception."""
        if not call.pending():
            return
        if isinstance(result, rpc_codec.RefusedCall):
            self._settle_soon(call, _error(call.id, "rejected", result.code, result.message), b"")
            return
        if isinstance(result, BaseException):
            name = result.remote_type if isinstance(result, RemoteError) else type(result).__name__
            text = ", ".join(str(arg) for arg in result.args)
            self._settle_soon(call, _error(call.id, "failed", "exception", f"{name}: {text}"), b"")
            return
        try:
            payload = rpc_codec.dumps(result)
        except rpc_codec.WireError as e:
            self._settle_soon(call, _error(call.id, "failed", "result_unsupported", str(e)), b"")
            return
        if len(payload) > MAX_RPC_BODY_BYTES:
            message = f"the result is {len(payload)} bytes, over the {MAX_RPC_BODY_BYTES} limit"
            self._settle_soon(call, _error(call.id, "failed", "result_too_large", message), b"")
            return
        self._settle_soon(call, {"id": call.id}, payload)

    def _settle_soon(self, call: _Call, meta: dict[str, Any], payload: bytes) -> None:
        if not call.done.is_set():
            self._loop.call_soon_threadsafe(self._settle, call, meta, payload)

    def _settle(self, call: _Call, meta: dict[str, Any], payload: bytes) -> None:
        """Loop: answer a call unless it was answered already."""
        if call.done.is_set():
            return
        del self._calls[call.id]
        call.close()
        call.send(meta, payload)


def _error(call_id: str, outcome: Outcome, code: str, message: str) -> dict[str, Any]:
    return {"id": call_id, "outcome": outcome, "code": code, "message": message[:_MAX_MESSAGE_LEN]}
