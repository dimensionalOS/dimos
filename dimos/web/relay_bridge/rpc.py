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

"""Dispatch viewer calls using only the current coordinator snapshot."""

from __future__ import annotations

import asyncio
import base64
from collections import Counter
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import inspect
from io import BytesIO
import json
import math
import threading
import time
from typing import Any

from dimos.core.introspection.module.info import RpcInfo
from dimos.core.rpc_client import RPCClient
from dimos.orchestration.plain import from_plain
from dimos.protocol.rpc.rpc_utils import RemoteError, RpcResultEncodingError
from dimos.protocol.rpc.spec import ORCHESTRATION_METHODS
from dimos.utils.logging_config import setup_logger
from dimos.web.lcm_codec import rpc_binary_schema, rpc_message_input, schema_class_for
from dimos.web.relay_bridge.protocol import (
    MAX_RPC_DATA_BYTES,
    RPC_TIMEOUT,
    RpcCall,
    RpcError,
    RpcMode,
    RpcResult,
)

logger = setup_logger()
_MAX_EXECUTING = 16
# How long a refresh waits for the calls on a target that left the stack. Its module
# has stopped by then, so a reply that is still missing is not coming.
_RETIRE_GRACE = 5.0


def _json_bytes(value: Any, *, result: bool = False) -> int:
    def check(v: Any, depth: int) -> None:
        if depth > 100:
            raise ValueError("JSON nesting exceeds the RPC limit")
        if v is None or type(v) in (str, bool):
            return
        if type(v) is int and (not result or abs(v) <= 2**53 - 1):
            return
        if (
            type(v) is float
            and math.isfinite(v)
            and (not result or not v.is_integer() or abs(v) < 2**53)
        ):
            return
        if isinstance(v, list):
            for item in v:
                check(item, depth + 1)
            return
        if isinstance(v, dict) and all(isinstance(k, str) for k in v):
            for item in v.values():
                check(item, depth + 1)
            return
        raise ValueError("value cannot be represented in JSON with JavaScript precision")

    check(value, 0)
    return len(json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode())


def _validate_fields(fields: Any, schema: type[Any]) -> None:
    if not isinstance(fields, dict) or fields.keys() - set(schema.__slots__):
        raise ValueError(f"invalid fields for {schema.__name__}")

    def validate(value: Any, dims: list[Any], primitive: str, nested: type[Any] | None) -> None:
        if dims:
            length = dims[0] if isinstance(dims[0], int) else fields.get(dims[0])
            if not isinstance(value, list) or (length is not None and len(value) != length):
                raise ValueError(f"invalid array dimensions for {name}")
            for item in value:
                validate(item, dims[1:], primitive, nested)
        elif nested is not None:
            _validate_fields(value, nested)
        elif primitive == "string":
            if not isinstance(value, str):
                raise TypeError(f"{name} requires a string")
        elif primitive == "boolean":
            if type(value) is not bool:
                raise TypeError(f"{name} requires a boolean")
        elif type(value) not in ((int, float) if primitive in ("float", "double") else (int,)):
            raise TypeError(f"invalid numeric field {name}")

    for name, primitive, dims in zip(
        schema.__slots__, schema.__typenames__, schema.__dimensions__, strict=True
    ):
        if name in fields:
            validate(fields[name], dims or [], primitive, schema._get_field_type(name))


def _decode_message(
    name: str, value: Any, binary: bool, annotation: type[Any], message: dict[str, Any]
) -> Any:
    generated = schema_class_for(annotation) if "fields" in message["inputs"] else None
    wire_type = message["wireType"]
    decoded: Any
    if binary:
        payload = base64.b64decode(value, validate=True)
        if base64.b64encode(payload).decode("ascii") != value:
            raise ValueError(f"{name} is not canonical base64")
        schema = generated or rpc_binary_schema(wire_type)
        if wire_type == "visualization_msgs.EntityMarkers" and (
            len(payload) < 4 or int.from_bytes(payload[:4], "big") != len(payload) - 4
        ):
            raise ValueError(f"{name} has an invalid JSON payload length")
        # Generated decoders accept a short final byte array or string. Check
        # the complete wire structure before handing it to a Python wrapper.
        if schema is not None:
            stream = BytesIO(payload)
            wire = schema.lcm_decode(stream)
            if stream.tell() != len(payload) or wire.lcm_encode() != payload:
                raise ValueError(f"{name} contains malformed LCM data")
        decoded = annotation.lcm_decode(payload)
    elif isinstance(value, dict) and generated is not None:
        _validate_fields(value, generated)
        decoded = from_plain(value, annotation)
        if annotation is generated:
            decoded.lcm_encode()  # Validate scalar ranges in generated messages.
    else:
        raise ValueError(f"{name} requires a message")
    if not isinstance(decoded, annotation):
        raise TypeError(f"{name} decoder returned the wrong message type")
    if binary and schema is None and wire_type != "visualization_msgs.EntityMarkers":
        encoded = decoded.lcm_encode()
        # ImuInfo reconstructs its header timestamp from floating point seconds.
        if len(encoded) != len(payload) or (
            wire_type != "sensor_msgs.ImuInfo" and encoded != payload
        ):
            raise ValueError(f"{name} contains malformed LCM data")
    return decoded


def _arguments(call: RpcCall, info: RpcInfo) -> dict[str, Any]:
    parts: dict[str, Any] = {"args": call.args}
    binary = call.lcmArgs or {}
    if call.lcmArgs is not None:
        parts["lcmArgs"] = binary
    if _json_bytes(parts) > MAX_RPC_DATA_BYTES or call.args.keys() & binary.keys():
        raise ValueError("oversized arguments or duplicate argument names")
    kwargs = {**call.args, **binary}
    params = {}
    signature = []
    for p in info.params:
        kind = getattr(inspect.Parameter, p.kind or "POSITIONAL_OR_KEYWORD")
        # Optional positional-only arguments can only take their defaults.
        # If **kwargs exists Python accepts a keyword of the same name there.
        if kind == inspect.Parameter.POSITIONAL_ONLY:
            if p.default is None:
                raise TypeError(f"{p.name} is positional-only and must accept named arguments")
            continue
        default = inspect.Parameter.empty if p.default is None else None
        signature.append(inspect.Parameter(p.name, kind, default=default))
        if kind in (inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY):
            params[p.name] = p.annotation
    inspect.Signature(signature).bind(**kwargs)
    for name, value in kwargs.items():
        annotation = params.get(name)
        message = rpc_message_input(annotation)
        if message is None or annotation is None:
            if name in binary or (annotation is not None and hasattr(annotation, "lcm_encode")):
                raise ValueError(f"{name} has no supported message decoder")
            continue
        kwargs[name] = _decode_message(name, value, name in binary, annotation, message)
    return kwargs


@dataclass
class _Target:
    client: RPCClient
    lock: threading.Lock = field(default_factory=threading.Lock)
    signatures: dict[str, RpcInfo] | None = None
    active: int = 0

    def signature(self, name: str, deadline: float) -> RpcInfo | None:
        with self.lock:
            if self.signatures is None:
                infos, cleanup = self.client.rpc.call_sync(
                    f"{self.client.remote_name}/get_rpc_signatures",
                    ((), {}),
                    rpc_timeout=max(0.0, deadline - time.monotonic()),
                )
                try:
                    self.signatures = {i.name: i for i in infos}
                finally:
                    cleanup()
            return self.signatures.get(name)


class RpcDispatcher:
    def __init__(self, bindings: dict[str, str]) -> None:
        self._bindings = bindings
        self._condition = threading.Condition()
        self._refresh_lock = threading.Lock()
        self._targets: dict[str, _Target] | None = None
        self._active = 0
        # Not the loop's default executor: the bridge encodes its streams there.
        self._executor = ThreadPoolExecutor(_MAX_EXECUTING, thread_name_prefix="web-rpc")

    def close(self) -> None:
        self.replace([])
        self._executor.shutdown(wait=False)

    def replace(self, clients: list[RPCClient]) -> None:
        with self._refresh_lock:
            self._replace(clients)

    def _replace(self, clients: list[RPCClient]) -> None:
        names = Counter(c.instance_name for c in clients)
        addresses = Counter(c.remote_name for c in clients)
        unique = {
            c.instance_name: c
            for c in clients
            if names[c.instance_name] == 1 and addresses[c.remote_name] == 1
        }
        with self._condition:
            old, self._targets = self._targets or {}, None
            # A target that keeps its address keeps its client, so its calls carry on.
            targets = {
                name: target
                for name, target in old.items()
                if name in unique and unique[name].remote_name == target.client.remote_name
            }
            gone = [target for name, target in old.items() if name not in targets]
            # The coordinator waits for this hook before it reuses an address.
            self._condition.wait_for(lambda: not any(t.active for t in gone), _RETIRE_GRACE)
        for name, client in unique.items():
            targets.setdefault(name, _Target(client))
        used = {id(target.client) for target in targets.values()}
        for client in [*clients, *(target.client for target in gone)]:
            if id(client) not in used:
                client.stop_rpc_client()

        for public_id in self._bindings:
            instance, _, name = public_id.rpartition(".")
            target = targets.get(instance)
            if target and name in target.client.rpcs:
                try:
                    target.signature(name, time.monotonic() + RPC_TIMEOUT)
                except Exception:
                    logger.exception("Could not refresh RPC binding", method=public_id)
        with self._condition:
            self._targets = targets

    def submit(
        self, mode: RpcMode | None, msg: RpcCall, reply: Callable[[RpcResult | RpcError], None]
    ) -> None:
        def reject(code: str, message: str) -> None:
            reply(RpcError(id=msg.id, code=code, message=message, outcome="rejected"))

        instance, _, name = msg.method.rpartition(".")
        if mode is None:
            return reject("rpc_unsupported", "RPC unavailable on this connection")
        if (
            not instance
            or not name.isidentifier()
            or name.startswith("_")
            or name in ORCHESTRATION_METHODS
            or (mode == "declared" and msg.method not in self._bindings)
        ):
            return reject("rpc_forbidden", "method is not permitted")
        with self._condition:
            if self._targets is None:
                return reject("rpc_not_ready", "module discovery is in progress")
            target = self._targets.get(instance)
            if target is None or name not in target.client.rpcs:
                return reject("rpc_unavailable", "target unavailable")
            if self._active >= _MAX_EXECUTING:
                return reject("rpc_busy", "execution pool is full")
            self._active += 1
            target.active += 1

        deadline = time.monotonic() + RPC_TIMEOUT

        def execute() -> RpcResult | RpcError:
            try:
                return self._execute(target, name, mode, msg, deadline)
            finally:
                with self._condition:
                    self._active -= 1
                    target.active -= 1
                    self._condition.notify_all()

        future = asyncio.get_running_loop().run_in_executor(self._executor, execute)
        future.add_done_callback(
            lambda task: reply(task.result()) if not task.cancelled() else None
        )

    def _execute(
        self, target: _Target, name: str, mode: RpcMode, msg: RpcCall, deadline: float
    ) -> RpcResult | RpcError:
        try:
            info = target.signature(name, deadline)
        except Exception:
            logger.exception("RPC signature lookup failed", method=msg.method)
            info = None
        if info is None or (
            mode == "declared" and self._bindings[msg.method] != info.defining_method
        ):
            return RpcError(
                id=msg.id,
                code="rpc_unavailable",
                message="target binding unavailable",
                outcome="rejected",
            )
        try:
            kwargs = _arguments(msg, info)
        except Exception as exc:
            return RpcError(
                id=msg.id, code="rpc_invalid_args", message=str(exc)[:512], outcome="rejected"
            )
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return RpcError(
                id=msg.id,
                code="rpc_timeout",
                message="deadline expired before dispatch",
                outcome="rejected",
            )
        try:
            value, cleanup = target.client.rpc.call_sync(
                f"{target.client.remote_name}/{name}", ((), kwargs), rpc_timeout=remaining
            )
            cleanup()
        except Exception as exc:
            if isinstance(exc, TimeoutError) and not isinstance(exc.__cause__, RemoteError):
                return RpcError(
                    id=msg.id,
                    code="rpc_timeout",
                    message="backend call timed out",
                    outcome="unknown",
                )
            if isinstance(exc, RpcResultEncodingError):
                return RpcError(
                    id=msg.id,
                    code="rpc_invalid_result",
                    message="cannot encode the module result",
                    outcome="failed",
                )
            if not isinstance(exc, RemoteError) and not isinstance(exc.__cause__, RemoteError):
                return RpcError(
                    id=msg.id,
                    code="rpc_backend_error",
                    message="backend did not confirm the outcome",
                    outcome="unknown",
                )
            logger.exception("Module RPC failed", method=msg.method)
            return RpcError(
                id=msg.id,
                code="rpc_exception",
                message=f"{type(exc).__name__}: {str(exc).splitlines()[0] if str(exc) else ''}"[
                    :512
                ],
                outcome="failed",
            )
        try:
            if _json_bytes(value, result=True) > MAX_RPC_DATA_BYTES:
                raise ValueError("result exceeds the RPC size limit")
            return RpcResult(id=msg.id, value=value)
        except (ValueError, TypeError, RecursionError) as exc:
            return RpcError(
                id=msg.id, code="rpc_invalid_result", message=str(exc)[:512], outcome="failed"
            )
