#!/usr/bin/env python3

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

"""Grid tests for RPC implementations to ensure spec compliance."""

import asyncio
from collections.abc import Callable
from contextlib import contextmanager
from dataclasses import dataclass
import enum
import threading
import time
from typing import Any

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.rpc.pubsubrpc import LCMRPC, RPC_WIRE_VERSION
from dimos.protocol.rpc.rpc_utils import RemoteError, deserialize_exception
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUT, WEB_CALL, RPCSpec, WebRpcCall
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.web.relay_bridge import rpc_codec


class CustomTestError(Exception):
    """Custom exception for testing."""

    pass


# Build testdata list with available implementations
testdata: list[tuple[Callable[[], Any], str]] = []


# Context managers for different RPC implementations
@contextmanager
def lcm_rpc_context():
    """Context manager for LCMRPC implementation."""
    from dimos.protocol.service.lcmservice import autoconf

    autoconf()
    server = LCMRPC(rpc_timeouts={}, default_rpc_timeout=DEFAULT_RPC_TIMEOUT)
    client = LCMRPC(rpc_timeouts={}, default_rpc_timeout=DEFAULT_RPC_TIMEOUT)
    server.start()
    client.start()

    try:
        yield server, client
    finally:
        server.stop()
        client.stop()


testdata.append((lcm_rpc_context, "lcm"))


@contextmanager
def zenoh_rpc_context():
    """Context manager for ZenohRPC implementation.

    Server and client share one session pool (one Zenoh session) -- the same
    single-session self-delivery the Zenoh transport tests rely on -- so the grid
    runs without cross-session discovery latency.
    """
    pool = ZenohSessionPool()
    server = ZenohRPC(rpc_timeouts={}, default_rpc_timeout=DEFAULT_RPC_TIMEOUT, session_pool=pool)
    client = ZenohRPC(rpc_timeouts={}, default_rpc_timeout=DEFAULT_RPC_TIMEOUT, session_pool=pool)
    server.start()
    client.start()

    try:
        yield server, client
    finally:
        server.stop()
        client.stop()
        pool.close_all()


testdata.append((zenoh_rpc_context, "zenoh"))


def test_call_sync_unsubscribes_timed_out_callback(mocker) -> None:
    client = mocker.Mock()
    client.rpc_timeouts = {}
    client.default_rpc_timeout = 0.0
    unsubscribe = mocker.Mock()
    client.call.return_value = unsubscribe

    with pytest.raises(TimeoutError):
        RPCSpec.call_sync(client, "missing", ([], {}), rpc_timeout=0.0)

    unsubscribe.assert_called_once_with()


# Test functions that will be served
def add_function(a: int, b: int) -> int:
    """Simple addition function for testing."""
    return a + b


def failing_function(msg: str) -> str:
    """Function that raises exceptions for testing."""
    if msg == "fail":
        raise ValueError("Test error message")
    elif msg == "custom":
        raise CustomTestError("Custom error")
    return f"Success: {msg}"


def slow_function(delay: float) -> str:
    """Function that takes time to execute."""
    time.sleep(delay)
    return f"Completed after {delay} seconds"


# Grid tests


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_basic_sync_call(rpc_context, impl_name: str) -> None:
    """Test basic synchronous RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function
        unsub = server.serve_rpc(add_function, "add")

        try:
            # Make sync call
            result, _ = client.call_sync("add", ([5, 3], {}), rpc_timeout=5.0)
            assert result == 8

            # Test with different arguments
            result, _ = client.call_sync("add", ([10, -2], {}), rpc_timeout=5.0)
            assert result == 8

        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
async def test_async_call(rpc_context, impl_name: str) -> None:
    """Test asynchronous RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function
        unsub = server.serve_rpc(add_function, "add_async")

        try:
            # Make async call
            result = await client.call_async("add_async", ([7, 4], {}))
            assert result == 11

            # Test multiple async calls
            results = await asyncio.gather(
                client.call_async("add_async", ([1, 2], {})),
                client.call_async("add_async", ([3, 4], {})),
                client.call_async("add_async", ([5, 6], {})),
            )
            assert results == [3, 7, 11]

        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_callback_call(rpc_context, impl_name: str) -> None:
    """Test callback-based RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function
        unsub_server = server.serve_rpc(add_function, "add_callback")

        try:
            # Test with callback
            event = threading.Event()
            received_value = None

            def callback(val) -> None:
                nonlocal received_value
                received_value = val
                event.set()

            client.call("add_callback", ([20, 22], {}), callback)
            assert event.wait(2.0)
            assert received_value == 42

        finally:
            unsub_server()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_exception_handling_sync(rpc_context, impl_name: str) -> None:
    """Test that exceptions are properly passed through sync RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function that can raise exceptions
        unsub = server.serve_rpc(failing_function, "test_exc")

        try:
            # Test successful call
            result, _ = client.call_sync("test_exc", (["ok"], {}), rpc_timeout=5.0)
            assert result == "Success: ok"

            # Test builtin exception - should raise actual ValueError
            with pytest.raises(ValueError) as exc_info:
                client.call_sync("test_exc", (["fail"], {}), rpc_timeout=5.0)
            assert "Test error message" in str(exc_info.value)
            # Check that the cause contains the remote traceback
            assert isinstance(exc_info.value.__cause__, RemoteError)
            assert "failing_function" in exc_info.value.__cause__.remote_traceback

            # Test custom exception - should raise RemoteError
            with pytest.raises(RemoteError) as exc_info:
                client.call_sync("test_exc", (["custom"], {}), rpc_timeout=5.0)
            assert "Custom error" in str(exc_info.value)
            assert "CustomTestError" in exc_info.value.remote_type
            assert "failing_function" in exc_info.value.remote_traceback

        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
@pytest.mark.asyncio
async def test_exception_handling_async(rpc_context, impl_name: str) -> None:
    """Test that exceptions are properly passed through async RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function that can raise exceptions
        unsub = server.serve_rpc(failing_function, "test_exc_async")

        try:
            # Test successful call
            result = await client.call_async("test_exc_async", (["ok"], {}))
            assert result == "Success: ok"

            # Test builtin exception
            with pytest.raises(ValueError) as exc_info:
                await client.call_async("test_exc_async", (["fail"], {}))
            assert "Test error message" in str(exc_info.value)
            assert isinstance(exc_info.value.__cause__, RemoteError)

            # Test custom exception
            with pytest.raises(RemoteError) as exc_info:
                await client.call_async("test_exc_async", (["custom"], {}))
            assert "Custom error" in str(exc_info.value)
            assert "CustomTestError" in exc_info.value.remote_type

        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_exception_handling_callback(rpc_context, impl_name: str) -> None:
    """Test that exceptions are properly passed through callback-based RPC calls."""
    with rpc_context() as (server, client):
        # Serve the function that can raise exceptions
        unsub_server = server.serve_rpc(failing_function, "test_exc_cb")

        try:
            # Test with callback - exception should be passed to callback
            event = threading.Event()
            received_value = None

            def callback(val) -> None:
                nonlocal received_value
                received_value = val
                event.set()

            # Test successful call
            client.call("test_exc_cb", (["ok"], {}), callback)
            assert event.wait(2.0)
            assert received_value == "Success: ok"
            event.clear()

            # Test failed call - exception should be passed to callback
            client.call("test_exc_cb", (["fail"], {}), callback)
            assert event.wait(2.0)
            assert isinstance(received_value, ValueError)
            assert "Test error message" in str(received_value)
            assert isinstance(received_value.__cause__, RemoteError)

        finally:
            unsub_server()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_timeout(rpc_context, impl_name: str) -> None:
    """Test that RPC calls properly timeout."""
    with rpc_context() as (server, client):
        # Serve a slow function
        unsub = server.serve_rpc(slow_function, "slow")

        try:
            # Call with short timeout should fail
            # Using 10 seconds sleep to ensure it would definitely timeout
            with pytest.raises(TimeoutError) as exc_info:
                client.call_sync("slow", ([2.0], {}), rpc_timeout=0.1)
            assert "timed out" in str(exc_info.value)

            # Call with sufficient timeout should succeed
            result, _ = client.call_sync("slow", ([0.01], {}), rpc_timeout=1.0)
            assert "Completed after 0.01 seconds" in result

        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_nonexistent_service(rpc_context, impl_name: str) -> None:
    """Test calling a service that doesn't exist."""
    with rpc_context() as (_server, client):
        # Don't serve any function, just try to call
        with pytest.raises(TimeoutError) as exc_info:
            client.call_sync("nonexistent", ([1, 2], {}), rpc_timeout=0.1)
        assert "nonexistent" in str(exc_info.value)
        assert "timed out" in str(exc_info.value)


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_multiple_services(rpc_context, impl_name: str) -> None:
    """Test serving multiple RPC functions simultaneously."""
    with rpc_context() as (server, client):
        # Serve multiple functions
        unsub1 = server.serve_rpc(add_function, "service1")
        unsub2 = server.serve_rpc(lambda x: x * 2, "service2")
        unsub3 = server.serve_rpc(lambda s: s.upper(), "service3")

        try:
            # Call all services
            result1, _ = client.call_sync("service1", ([3, 4], {}), rpc_timeout=1.0)
            assert result1 == 7

            result2, _ = client.call_sync("service2", ([21], {}), rpc_timeout=1.0)
            assert result2 == 42

            result3, _ = client.call_sync("service3", (["hello"], {}), rpc_timeout=1.0)
            assert result3 == "HELLO"

        finally:
            unsub1()
            unsub2()
            unsub3()


@pytest.mark.skipif_flaky_in_ci
@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_concurrent_calls(rpc_context, impl_name: str) -> None:
    """Test making multiple concurrent RPC calls."""
    with rpc_context() as (server, client):
        # Serve a function that we'll call concurrently
        unsub = server.serve_rpc(add_function, "concurrent_add")

        try:
            # Make multiple concurrent calls using threads
            results = []
            threads = []

            def make_call(a, b) -> None:
                result, _ = client.call_sync("concurrent_add", ([a, b], {}), rpc_timeout=10.0)
                results.append(result)

            n_calls = 100
            for i in range(n_calls):
                t = threading.Thread(target=make_call, args=(i, i + 1))
                threads.append(t)
                t.start()

            # Wait for all threads to complete
            for t in threads:
                t.join(timeout=20.0)

            # Verify all calls succeeded
            assert len(results) == n_calls
            # Results are the odd numbers 1, 3, 5, ... but may be in any order
            expected = [i + (i + 1) for i in range(n_calls)]
            assert sorted(results) == sorted(expected)

        finally:
            unsub()


@dataclass
class Payload:
    name: str
    values: tuple[int, ...]


class Level(enum.IntEnum):
    LOW = 1
    HIGH = 2


def typed_echo(payload, level, array, vector):  # type: ignore[no-untyped-def]
    return payload, level, array, vector


def returns_lock():  # type: ignore[no-untyped-def]
    return threading.Lock()


def raises_with_lock():  # type: ignore[no-untyped-def]
    raise ValueError("bad", threading.Lock())


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_typed_arguments_and_results_keep_their_types(rpc_context, impl_name: str) -> None:
    with rpc_context() as (server, client):
        unsub = server.serve_rpc(typed_echo, "typed_echo")
        try:
            args = (
                Payload("p", (1, 2)),
                Level.HIGH,
                np.arange(3, dtype=np.float32),
                Vector3(1, 2, 3),
            )
            result, _ = client.call_sync("typed_echo", (args, {}), rpc_timeout=5.0)
            payload, level, array, vector = result
            assert type(result) is tuple
            assert payload == args[0] and type(payload) is Payload
            assert level is Level.HIGH
            assert array.dtype == np.float32 and np.array_equal(array, args[2])
            assert vector == args[3] and type(vector) is Vector3
        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_unencodable_result_reaches_the_caller_as_type_error(rpc_context, impl_name: str) -> None:
    with rpc_context() as (server, client):
        unsubs = [
            server.serve_rpc(returns_lock, "returns_lock"),
            server.serve_rpc(add_function, "add"),
        ]
        try:
            with pytest.raises(TypeError, match="Cannot CBOR-encode"):
                client.call_sync("returns_lock", ([], {}), rpc_timeout=5.0)
            # The server keeps serving.
            result, _ = client.call_sync("add", ([1, 2], {}), rpc_timeout=5.0)
            assert result == 3
        finally:
            for unsub in unsubs:
                unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_unencodable_argument_fails_at_the_caller(rpc_context, impl_name: str) -> None:
    with rpc_context() as (server, client):
        unsub = server.serve_rpc(add_function, "add")
        try:
            with pytest.raises(TypeError, match="Cannot CBOR-encode"):
                client.call_sync("add", ([lambda: None, 2], {}), rpc_timeout=5.0)
            if impl_name == "zenoh":
                assert client._pending == {}
        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_unencodable_exception_argument_arrives_as_text(rpc_context, impl_name: str) -> None:
    with rpc_context() as (server, client):
        unsub = server.serve_rpc(raises_with_lock, "raises_with_lock")
        try:
            with pytest.raises(ValueError) as info:
                client.call_sync("raises_with_lock", ([], {}), rpc_timeout=5.0)
            assert info.value.args[0] == "bad"
            assert "lock" in info.value.args[1]
        finally:
            unsub()


@pytest.mark.parametrize(
    "rpc_context, codec_module",
    [
        (lcm_rpc_context, "dimos.protocol.rpc.pubsubrpc"),
        (zenoh_rpc_context, "dimos.protocol.rpc.zenohrpc"),
    ],
    ids=["lcm", "zenoh"],
)
def test_reply_decode_failure_raises_instead_of_timing_out(
    rpc_context, codec_module: str, monkeypatch
) -> None:
    def corrupt(_payload: bytes) -> Any:
        raise ValueError("corrupt reply")

    with rpc_context() as (server, client):
        unsub = server.serve_rpc(add_function, "add")
        try:
            monkeypatch.setattr(f"{codec_module}.decode", corrupt)
            started = time.monotonic()
            with pytest.raises(ValueError, match="corrupt reply"):
                client.call_sync("add", ([1, 2], {}), rpc_timeout=10.0)
            assert time.monotonic() - started < 5.0
        finally:
            unsub()


def test_lcm_undecodable_request_is_answered_with_the_error() -> None:
    """The request id lives in the envelope, so a bad body gets an error reply, not silence."""
    with lcm_rpc_context() as (server, client):
        unsub = server.serve_rpc(add_function, "add")
        replies: list[Any] = []
        event = threading.Event()

        def on_reply(res: Any, _topic: Any) -> None:
            replies.append(res)
            event.set()

        unsub_reply = client.subscribe(client.topicgen("add", True), on_reply)
        try:
            request = {"v": RPC_WIRE_VERSION, "id": 1.5, "name": "add", "args": b"\xff\xff"}
            client.publish(client.topicgen("add", False), request)
            assert event.wait(5.0)
        finally:
            unsub_reply()
            unsub()
    (reply,) = replies
    assert reply["id"] == 1.5
    error = deserialize_exception(decode(reply["exception"]))
    assert isinstance(error, RemoteError)
    assert "CborDecodeError" in error.remote_type


def test_lcm_request_from_another_wire_version_is_ignored() -> None:
    calls: list[int] = []

    def record() -> str:
        calls.append(1)
        return "ok"

    with lcm_rpc_context() as (server, client):
        unsub = server.serve_rpc(record, "versioned")
        try:
            foreign = {
                "v": RPC_WIRE_VERSION + 1,
                "id": 1.0,
                "name": "versioned",
                "args": encode(([], {})),
            }
            client.publish(client.topicgen("versioned", False), foreign)
            # Same topic, so this request is handled after the foreign one was dropped.
            result, _ = client.call_sync("versioned", ([], {}), rpc_timeout=5.0)
            assert result == "ok"
            assert calls == [1]
        finally:
            unsub()


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_call_sync_once_returns_and_raises_like_call_sync(rpc_context, impl_name: str) -> None:
    with rpc_context() as (server, client):
        server.serve_rpc(add_function, "add")
        server.serve_rpc(failing_function, "failing")
        assert client.call_sync_once("add", ([1], {"b": 2})) == 3
        with pytest.raises(ValueError, match="Test error message"):
            client.call_sync_once("failing", (["fail"], {}))


class Arm:
    """Serves one RPC. Its other methods are not on the bus."""

    def __init__(self) -> None:
        self.calls: list[str] = []

    @property
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        return {"move": self.move}

    def move(self) -> str:
        self.calls.append("move")
        return "moved"

    def _reset(self) -> None:
        self.calls.append("_reset")

    def calibrate(self) -> None:
        self.calls.append("calibrate")


@pytest.mark.parametrize("rpc_context, impl_name", testdata)
def test_the_web_call_address_serves_only_the_rpcs(rpc_context, impl_name: str) -> None:
    """Any bus peer can send to it, so it cannot count on the checks of the bridge."""
    arm = Arm()
    with rpc_context() as (server, client):
        server.serve_module_rpc(arm)

        def call(method: str) -> Any:
            request = WebRpcCall(rpc_codec.dumps(None), time.monotonic() + 30)
            return client.call_sync(f"Arm/{WEB_CALL}", ([method, request], {}), rpc_timeout=5.0)[0]

        for method in ("_reset", "calibrate", "__init__", "missing"):
            refused = call(method)
            assert isinstance(refused, rpc_codec.RefusedCall)
            assert refused.code == "unknown_method"
        assert arm.calls == []
        assert call("move") == "moved"
