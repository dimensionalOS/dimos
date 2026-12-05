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

"""The bridge's side of module RPC access: what it tells the relay and what it refuses."""

from collections.abc import Iterator
from typing import Any

import pytest

from dimos.core.global_config import GlobalConfig
from dimos.web.relay_bridge import wt_client
from dimos.web.relay_bridge.e2e_support import stop_module
from dimos.web.relay_bridge.module_test_support import FakeClient, patch_relay, wait_until
from dimos.web.relay_bridge.protocol import (
    PROTOCOL_VERSION,
    RPC_STREAM_MAGIC,
    DataFrame,
    DataFrameStreamReader,
    FrameHeader,
    RpcAccess,
)
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
from dimos.web.relay_bridge.wt_client import RelayClient, RelayInfo

HOSTED = RelayInfo(wt_url="https://relay.example.com", cert_hash=None, v=PROTOCOL_VERSION)


@pytest.fixture
def start(monkeypatch: pytest.MonkeyPatch) -> Iterator[Any]:
    """Start a bridge against a fake relay session and return that session."""
    modules: list[RelayBridgeModule] = []

    def start_bridge(info: RelayInfo | None = None, **config: Any) -> FakeClient:
        client = FakeClient()

        async def fake_connect(url: str, role: str, **kwargs: Any) -> FakeClient:
            return client

        if info is None:
            patch_relay(monkeypatch, fake_connect)
        else:
            patch_relay(monkeypatch, fake_connect, info)
        module = RelayBridgeModule(
            relay_url="http://127.0.0.1:1", open_browser=False, robot_id="unit-bot", **config
        )
        modules.append(module)
        module.start()
        return client

    yield start_bridge
    for module in modules:
        stop_module(module)


def test_hello_names_the_declared_methods(start: Any) -> None:
    client = start(rpcs=("Navigator.plan_to", "Arm.stop"))
    assert client.hello_rpc == RpcAccess(methods=["Arm.stop", "Navigator.plan_to"], local=False)


def test_hello_says_nothing_without_rpc_access(start: Any) -> None:
    assert start().hello_rpc is None


def test_local_access_reaches_a_relay_on_this_machine(start: Any) -> None:
    client = start(g=GlobalConfig(rpc_local=True))
    assert client.hello_rpc == RpcAccess(methods=[], local=True)


def test_local_access_is_refused_for_a_relay_elsewhere(start: Any) -> None:
    with pytest.raises(ValueError, match="--rpc-local needs a relay on this machine"):
        start(HOSTED, g=GlobalConfig(rpc_local=True))


def test_declared_methods_reach_a_hosted_relay(start: Any) -> None:
    assert start(HOSTED, rpcs=("Arm.stop",)).hello_rpc == RpcAccess(methods=["Arm.stop"])


def test_a_call_is_answered_on_the_session_it_came_in_on(start: Any) -> None:
    client = start(rpcs=("Arm.stop",))
    assert client.rpc_handler is not None
    header = FrameHeader(
        ch="@rpc", seq=1, ts=0.0, delivery="reliable", meta={"id": "3/c-1", "method": "Arm.move"}
    )
    client.rpc_handler(DataFrame(header, b"\xa0"))
    assert wait_until(lambda: len(client.rpc_results) == 1)
    meta, payload = client.rpc_results[0]
    assert (meta["id"], meta["outcome"], meta["code"], payload) == (
        "3/c-1",
        "rejected",
        "not_allowed",
        b"",
    )


class StreamCounter:
    """The part of a relay session `send_rpc` uses: it counts the streams opened."""

    def __init__(self) -> None:
        self.opened = 0
        self.written = bytearray()
        self.acked = 0
        self.closed = False

    def open_ordered_stream(self) -> int:
        self.opened += 1
        return 4 * self.opened

    def write_ordered_stream(self, stream_id: int, frame: bytes) -> int:
        assert stream_id == 4
        self.written += frame
        return len(self.written)

    def ordered_stream_offsets(self, stream_id: int) -> tuple[int, int]:
        if self.closed:
            raise ConnectionError("session closed")
        return self.acked, len(self.written)

    def fail_session(self, reason: str) -> None:
        self.closed = True

    def transmit(self) -> None: ...


@pytest.mark.parametrize("role", ["robot", "viewer"])
def test_any_number_of_rpc_frames_share_one_stream(role: Any) -> None:
    session = StreamCounter()
    client = RelayClient("https://relay.example.com", role, session, None)  # type: ignore[arg-type]
    for i in range(1000):
        client.send_rpc({"id": f"3/c-{i}"}, bytes([i % 256]))
    assert session.opened == 1
    # A viewer's stream starts with the magic. The frames follow back to back.
    body = bytes(session.written)
    if role == "viewer":
        assert int.from_bytes(body[:4], "little") == RPC_STREAM_MAGIC
        body = body[4:]
    frames = DataFrameStreamReader().push(body)
    assert [f.header.meta for f in frames] == [{"id": f"3/c-{i}"} for i in range(1000)]
    assert [f.payload for f in frames] == [bytes([i % 256]) for i in range(1000)]


def test_rpc_results_share_a_bounded_buffer_until_acknowledged(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(wt_client, "_RPC_RESULT_BUFFER_BYTES", 1024)
    session = StreamCounter()
    client = RelayClient("https://relay.example.com", "robot", session, None)  # type: ignore[arg-type]
    client.send_rpc({"id": "1"}, bytes(600))
    session.acked = len(session.written)
    client.send_rpc({"id": "2"}, bytes(600))
    written = len(session.written)
    with pytest.raises(ConnectionError, match="stream full"):
        client.send_rpc({"id": "3"}, bytes(600))
    with pytest.raises(ConnectionError):
        client.send_rpc({"id": "4"}, b"")
    assert len(session.written) == written
    assert session.closed
