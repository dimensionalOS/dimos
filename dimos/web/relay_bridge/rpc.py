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
method may be called, finds the module through the Coordinator, builds the
arguments from the method's own signature, calls it over the module RPC system
and answers with one result frame. Every call gets exactly one answer:

- rejected: the method did not run (not allowed, unknown, bad argument, busy).
- failed: it ran and raised, or its result cannot be sent.
- unknown: no answer within the timeout, or the module went away before it
  answered. It may have run.

A call reaches its module at most once. The module RPC client on the Zenoh bus
asks again when a query ends without a reply, which would run a call a second
time in a module that died and came back, so the bridge sends that one query
itself (`_ask_once`).

Threading: frames arrive on the module loop, which only admits a call and
starts its timeout. Lookup, decoding and the call itself run on an executor
thread, the result is encoded on the RPC transport's thread, and a call is
settled on the loop again, so a large body never holds the loop.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
import functools
import importlib
import threading
import time
from typing import Any, Literal

import zenoh
import zenoh.handlers

from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.rpc.rpc_utils import RemoteError, deserialize_exception
from dimos.protocol.rpc.spec import Args, RPCClient
from dimos.protocol.rpc.zenohrpc import EXCEPTION_ENCODING, ZenohRPC
from dimos.utils.logging_config import setup_logger
from dimos.web.relay_bridge import rpc_codec
from dimos.web.relay_bridge.protocol import MAX_RPC_BODY_BYTES, MAX_RPC_TOKEN_LEN, DataFrame

logger = setup_logger()

RPC_TIMEOUT_S = 120.0
# Calls in flight at once. One more is rejected as busy. A call in flight
# holds a timer here, and its result (16 MiB at most) until the relay took it.
MAX_CALLS = 256
COORDINATOR = "Coordinator"
# How long a module listing answers lookups. A name it does not hold asks for
# a new one at once: a module may have started after the blueprint.
_LISTING_TTL_S = 2.0
_LISTING_TIMEOUT_S = 2.0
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
    send: Send
    timer: asyncio.TimerHandle
    # Removes the response callback of a call nobody waits for any more.
    cancel: Callable[[], Any] | None = None


class RpcHandler:
    """Serves page calls for one bridge.

    Args:
        rpc: The bridge module's own RPC client.
        loop: The bridge module's loop. `on_frame` and `close` run on it.
        namespace: The RPC address prefix of this run's modules. A module
            outside it is never called.
        methods: The declared "Instance.method" names.
        allow_all: Local access: every RPC of every module is callable.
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
        self._namespace = namespace
        self._methods = methods
        self._allow_all = allow_all
        self._calls: dict[str, _Call] = {}
        self._lock = threading.Lock()
        # Instance name to (RPC address, class path, RPC names), and when it was listed.
        self._modules: dict[str, tuple[str, str, frozenset[str]]] = {}
        self._listed_at = float("-inf")
        self._binders: dict[tuple[str, str], Callable[..., tuple[list[Any], dict[str, Any]]]] = {}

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
        timer = self._loop.call_later(
            RPC_TIMEOUT_S,
            self._settle,
            call_id,
            _error(call_id, "unknown", "timeout", f"no result within {RPC_TIMEOUT_S:.0f} s"),
            b"",
        )
        self._calls[call_id] = _Call(send, timer)
        self._loop.run_in_executor(None, self._run, call_id, method, frame.payload)

    def close(self) -> None:
        """Drop the calls in flight. Their pages see the connection end."""
        for call in self._calls.values():
            call.timer.cancel()
            if call.cancel is not None:
                call.cancel()
        self._calls.clear()

    def _run(self, call_id: str, method: Any, payload: bytes) -> None:
        """Executor thread: everything up to handing the call to the module."""
        try:
            if not isinstance(method, str) or not (self._allow_all or method in self._methods):
                raise RpcRefusedError(
                    "not_allowed", "this robot does not let pages call the method"
                )
            address, bind = self._resolve(method)
            try:
                arguments = bind(rpc_codec.loads(payload))
            except rpc_codec.WireError as e:
                raise RpcRefusedError("bad_argument", str(e)) from e
            answered = functools.partial(self._on_result, call_id)
            gone = _error(
                call_id, "unknown", "no_answer", "the module went away before it answered"
            )
            cancel = None
            try:
                if isinstance(self._rpc, ZenohRPC):
                    unanswered = functools.partial(self._settle_soon, call_id, gone, b"")
                    _ask_once(self._rpc, address, arguments, answered, unanswered)
                else:
                    # A bus that publishes a request once, such as LCM.
                    cancel = self._rpc.call(address, arguments, answered)
            except TypeError as e:  # an argument the module RPC system cannot carry
                raise RpcRefusedError("bad_argument", str(e)) from e
        except RpcRefusedError as e:
            self._settle_soon(call_id, _error(call_id, "rejected", e.code, str(e)), b"")
            return
        except Exception as e:
            # Nothing was sent to the module, and the page must still get its answer.
            logger.exception("relay bridge: preparing an RPC call failed", method=method)
            message = f"{type(e).__name__}: {e}"
            self._settle_soon(call_id, _error(call_id, "rejected", "internal", message), b"")
            return
        if cancel is not None:
            self._loop.call_soon_threadsafe(self._sent, call_id, cancel)

    def _sent(self, call_id: str, cancel: Callable[[], Any]) -> None:
        call = self._calls.get(call_id)
        if call is None:
            cancel()  # already settled: the result came first, or the timeout
        else:
            call.cancel = cancel

    def _resolve(self, method: str) -> tuple[str, Callable[..., tuple[list[Any], dict[str, Any]]]]:
        """The RPC address of "Instance.method" and the function that builds its arguments."""
        instance, _, name = method.rpartition(".")
        with self._lock:
            stale = time.monotonic() - self._listed_at > _LISTING_TTL_S
            if stale or instance not in self._modules:
                self._list_modules()
            module = self._modules.get(instance)
            if module is None:
                raise RpcRefusedError("unknown_module", f"no running module is named {instance!r}")
            address, class_path, rpc_names = module
            if name not in rpc_names:
                raise RpcRefusedError("unknown_method", f"{instance} has no RPC named {name!r}")
            bind = self._binders.get((class_path, name))
            if bind is None:
                module_path, _, class_name = class_path.rpartition(".")
                try:
                    cls = getattr(importlib.import_module(module_path), class_name)
                except (ImportError, AttributeError) as e:
                    raise RpcRefusedError(
                        "unsupported", f"the class of {instance} cannot be imported: {e}"
                    ) from e
                bind = self._binders[class_path, name] = rpc_codec.binder(getattr(cls, name))
        return f"{address}/{name}", bind

    def _list_modules(self) -> None:
        try:
            descriptors, _ = self._rpc.call_sync(
                f"{COORDINATOR}/list_modules", ([], {}), rpc_timeout=_LISTING_TIMEOUT_S
            )
        except TimeoutError as e:
            raise RpcRefusedError("unavailable", "no Coordinator answers on this robot") from e
        self._modules = {
            d.display_name: (d.rpc_name, d.qualified_path, frozenset(d.rpc_names))
            for d in descriptors
            if d.rpc_name.startswith(self._namespace)
        }
        self._listed_at = time.monotonic()

    def _on_result(self, call_id: str, result: Any) -> None:
        """RPC transport thread: the module answered with a value or an exception."""
        if isinstance(result, BaseException):
            name = result.remote_type if isinstance(result, RemoteError) else type(result).__name__
            text = ", ".join(str(arg) for arg in result.args)
            self._settle_soon(
                call_id, _error(call_id, "failed", "exception", f"{name}: {text}"), b""
            )
            return
        try:
            payload = rpc_codec.dumps(result)
        except rpc_codec.WireError as e:
            self._settle_soon(call_id, _error(call_id, "failed", "result_unsupported", str(e)), b"")
            return
        if len(payload) > MAX_RPC_BODY_BYTES:
            message = f"the result is {len(payload)} bytes, over the {MAX_RPC_BODY_BYTES} limit"
            self._settle_soon(call_id, _error(call_id, "failed", "result_too_large", message), b"")
            return
        self._settle_soon(call_id, {"id": call_id}, payload)

    def _settle_soon(self, call_id: str, meta: dict[str, Any], payload: bytes) -> None:
        self._loop.call_soon_threadsafe(self._settle, call_id, meta, payload)

    def _settle(self, call_id: str, meta: dict[str, Any], payload: bytes) -> None:
        """Loop: answer a call unless it was answered already."""
        call = self._calls.pop(call_id, None)
        if call is None:
            return
        call.timer.cancel()
        if call.cancel is not None:
            call.cancel()
        call.send(meta, payload)


def _error(call_id: str, outcome: Outcome, code: str, message: str) -> dict[str, Any]:
    return {"id": call_id, "outcome": outcome, "code": code, "message": message[:_MAX_MESSAGE_LEN]}
