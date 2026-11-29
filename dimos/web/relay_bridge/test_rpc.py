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

import asyncio
import base64
from collections.abc import Callable
import threading
from typing import Any

import pytest

from dimos.agents.annotation import skill
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.introspection.module.info import extract_rpc_info
from dimos.core.module import Module
from dimos.core.rpc_client import RPCClient
from dimos.msgs.files.File import File
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.protocol.rpc.spec import RPCSpec
from dimos.web.cockpit import Rpc, cockpit
from dimos.web.lcm_codec import rpc_message_input
from dimos.web.relay_bridge.protocol import PROTOCOL_VERSION, RpcCall, RpcError, RpcMode, RpcResult
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
from dimos.web.relay_bridge.rpc import RpcDispatcher, _arguments
from dimos.web.relay_bridge.wt_client import RelayInfo, effective_rpc_mode


class Reader(Module):
    @rpc
    async def read(self, sample: Odometry, factor=2, *, active: bool = True) -> None:
        pass

    @classmethod
    @rpc
    def describe(cls, value: str) -> str:
        return value

    @skill
    def label(self, value: str) -> str:
        """Return the supplied label."""
        return value

    @rpc
    def mixed(self, optional=2, /, *values, **extras):
        pass

    @rpc
    def positional(self, required, /):
        pass


class Inherited(Reader):
    pass


class Replaced(Reader):
    @rpc
    async def read(self, sample: Odometry, factor=2, *, active: bool = True) -> None:
        pass


@rpc
def free_function() -> int:
    return 1


def check_declarations(*modules: Any) -> None:
    RelayBridgeModule.blueprint_checks(list(autoconnect(*modules).solidify().blueprints))


def test_named_inherited_declaration_and_rpc_only_cockpit():
    bridge = cockpit(rpcs=[Rpc(Reader.read, instance="fleet/front/nav")])
    check_declarations(Inherited.blueprint(instance_name="fleet/front/nav"), bridge)
    manifest = bridge.blueprints[0].kwargs["manifest"]
    assert manifest["layout"] is None
    assert manifest["panels"] == []
    assert manifest["rpcs"] == [
        {
            "id": "fleet/front/nav.read",
            "returnType": "None",
            "params": [
                {
                    "name": "sample",
                    "type": "Odometry",
                    "required": True,
                    "kind": "POSITIONAL_OR_KEYWORD",
                    "message": {"wireType": "nav_msgs.Odometry", "inputs": ["lcm", "fields"]},
                },
                {
                    "name": "factor",
                    "type": None,
                    "required": False,
                    "kind": "POSITIONAL_OR_KEYWORD",
                },
                {"name": "active", "type": "bool", "required": False, "kind": "KEYWORD_ONLY"},
            ],
        }
    ]


@pytest.mark.parametrize("method", [Reader.describe, Reader.label])
def test_inherited_classmethod_and_skill_keep_their_named_parameter(method):
    entry = Rpc(method, instance="child")
    check_declarations(Inherited.blueprint(instance_name="child"), cockpit(rpcs=[entry]))
    assert entry.descriptor["params"] == [
        {"name": "value", "type": "str", "kind": "POSITIONAL_OR_KEYWORD", "required": True},
    ]


@pytest.mark.parametrize("target", [free_function, Reader.start, Reader.spawn, Reader.positional])
def test_invalid_callable_rejected(target):
    with pytest.raises(ValueError):
        Rpc(target)


def test_declarations_require_unique_instance_and_actual_implementation():
    declaration = Rpc(Reader.read)
    with pytest.raises(ValueError, match="duplicate"):
        cockpit(rpcs=[declaration, declaration])
    bridge = cockpit(rpcs=[declaration])
    check_declarations(Reader.blueprint(), bridge)
    for targets in [
        [Inherited.blueprint()],
        [Reader.blueprint(instance_name="renamed")],
        [Replaced.blueprint(instance_name="Reader")],
        [Reader.blueprint(), Inherited.blueprint(instance_name="Reader")],
    ]:
        with pytest.raises(ValueError, match="Reader.read.*available instances"):
            check_declarations(*targets, bridge)


def test_kwargs_keep_python_defaults_and_arbitrary_keys():
    method = "Reader.mixed"
    values = {"optional": "keyword in extras", "values": None, "record": {"nested": [False, 1]}}
    kwargs = _arguments(RpcCall(id="t", method=method, args=values), extract_rpc_info(Reader.mixed))
    assert kwargs == values
    with pytest.raises(TypeError, match="must accept named arguments"):
        _arguments(
            RpcCall(id="t", method="Reader.positional", args={"required": 1}),
            extract_rpc_info(Reader.positional),
        )


@pytest.mark.parametrize(
    ("args", "binary"),
    [
        ({}, {"sample": "!bad"}),
        ({"sample": {}}, {"sample": "AA=="}),
        ({}, {"sample": "AA=="}),
        ({"sample": {"pose": {"covariance": [0.0]}}}, {}),
        ({"sample": {"header": {"frame_id": False}}}, {}),
        ({"sample": {"header": None}}, {}),
        ({"sample": {"typo": 0}}, {}),
        ({"sample": "a" * 32768}, {}),
    ],
)
def test_message_validation_rejects_bad_inputs(args, binary):
    with pytest.raises((ValueError, TypeError)):
        _arguments(
            RpcCall(id="1", method="Reader.read", args=args, lcmArgs=binary),
            extract_rpc_info(Reader.read),
        )


def test_data_only_custom_wire_without_a_fingerprint():
    def read(file: File) -> str:
        return file.uri

    data = File("test.txt", b"hello", ts=1).lcm_encode()
    call = RpcCall(
        id="a", method="Reader.read", args={}, lcmArgs={"file": base64.b64encode(data).decode()}
    )
    decoded = _arguments(call, extract_rpc_info(read))["file"]
    assert isinstance(decoded, File)
    assert (decoded.uri, decoded.data) == ("test.txt", b"hello")
    assert rpc_message_input(File) == {"wireType": "files.File", "inputs": ["lcm"]}
    assert rpc_message_input(GraspCandidate) is None


def test_trailing_and_truncated_message_bytes_are_invalid():
    payload = Odometry().lcm_encode()
    for data in (payload[:-1], payload + b"x"):
        call = RpcCall(
            id="1",
            method="Reader.read",
            args={},
            lcmArgs={"sample": base64.b64encode(data).decode()},
        )
        with pytest.raises(Exception):
            _arguments(call, extract_rpc_info(Reader.read))


@pytest.mark.parametrize(
    ("http", "wt", "key", "advertised", "opted_in", "expected"),
    [
        ("localhost", "127.0.0.1", None, "local", True, "local"),
        ("localhost", "127.0.0.1", None, "local", False, "declared"),
        ("127.0.0.1", "localhost", "robot-key", "local", True, "declared"),
        ("127.0.0.1", "relay.example", None, "local", True, "declared"),
        ("relay.example", "localhost", None, "local", True, "declared"),
        ("localhost", "localhost", None, "declared", True, "declared"),
        ("localhost", "localhost", None, None, True, None),
    ],
)
def test_local_rpc_mode_needs_opt_in_loopback_endpoints_and_no_key(
    http, wt, key, advertised, opted_in, expected
):
    info = RelayInfo(f"https://{wt}", None, PROTOCOL_VERSION, rpc_mode=advertised)
    assert effective_rpc_mode(info, f"http://{http}", key, opted_in) == expected


async def dispatch(
    d: RpcDispatcher, method: str, mode: RpcMode = "declared"
) -> RpcResult | RpcError:
    reply: asyncio.Future[RpcResult | RpcError] = asyncio.get_running_loop().create_future()
    d.submit(mode, RpcCall(id="r", method=method, args={}), reply.set_result)
    return await asyncio.wait_for(reply, 5)


async def test_dispatch_requires_current_public_endpoint_and_identity(mocker):
    info = extract_rpc_info(Reader.mixed)
    backend = mocker.Mock(spec=RPCSpec)
    cleanup = mocker.Mock()
    backend.call_sync.side_effect = [
        ([info], cleanup),
        (False, cleanup),
        ([extract_rpc_info(Replaced.read, name="mixed")], cleanup),
    ]
    proxy = RPCClient(None, Reader, remote_name="run/ns", instance_name="Reader", rpc=backend)
    d = RpcDispatcher({"Reader.mixed": info.defining_method})
    assert (await dispatch(d, "Reader.mixed")).code == "rpc_not_ready"
    d.replace([proxy])
    assert (await dispatch(d, "Reader.hidden")).code == "rpc_forbidden"
    assert (await dispatch(d, "Reader.stop", "local")).code == "rpc_forbidden"
    assert (await dispatch(d, "Reader.mixed")).value is False
    d.replace([])
    assert (await dispatch(d, "Reader.mixed")).code == "rpc_unavailable"
    d.replace([proxy])
    assert (await dispatch(d, "Reader.mixed")).code == "rpc_unavailable"
    assert [c.args[0] for c in backend.call_sync.call_args_list] == [
        "run/ns/get_rpc_signatures",
        "run/ns/mixed",
        "run/ns/get_rpc_signatures",
    ]
    assert cleanup.call_count == 3
    d.close()


@pytest.fixture
def held_call(mocker):
    """A backend whose module call blocks until released."""
    entered, release = threading.Event(), threading.Event()
    backend = mocker.Mock(spec=RPCSpec)

    def call(name: str, *args: Any, **kwargs: Any) -> tuple[Any, Callable[[], None]]:
        if name.endswith("/get_rpc_signatures"):
            return [extract_rpc_info(Reader.mixed)], lambda: None
        entered.set()
        assert release.wait(5)
        return 0, lambda: None

    backend.call_sync.side_effect = call
    return backend, entered, release


async def test_refresh_waits_for_executing_call_before_releasing_proxy(mocker, held_call):
    backend, entered, release = held_call
    client = RPCClient(None, Reader, rpc=backend)
    close = mocker.spy(client, "stop_rpc_client")
    d = RpcDispatcher({})
    d.replace([client])
    mocker.patch("dimos.web.relay_bridge.rpc._MAX_EXECUTING", 1)
    first = asyncio.create_task(dispatch(d, "Reader.mixed", "local"))
    try:
        assert await asyncio.to_thread(entered.wait, 5)
        assert (await dispatch(d, "Reader.mixed", "local")).code == "rpc_busy"
        refresh = asyncio.create_task(asyncio.to_thread(d.replace, []))
        close.assert_not_called()
    finally:
        release.set()
    assert (await first).value == 0
    await refresh
    close.assert_called_once_with()
    d.close()


async def test_refresh_keeps_the_client_of_a_module_that_stays(mocker, held_call):
    backend, entered, release = held_call
    client, again = (RPCClient(None, Reader, rpc=backend) for _ in range(2))
    kept, spare = (mocker.spy(c, "stop_rpc_client") for c in (client, again))
    d = RpcDispatcher({})
    d.replace([client])
    first = asyncio.create_task(dispatch(d, "Reader.mixed", "local"))
    try:
        assert await asyncio.to_thread(entered.wait, 5)
        # The same module at the same address: nothing to wait for.
        await asyncio.wait_for(asyncio.to_thread(d.replace, [again]), 2)
        kept.assert_not_called()
        spare.assert_called_once_with()
    finally:
        release.set()
    assert (await first).value == 0
    d.close()
