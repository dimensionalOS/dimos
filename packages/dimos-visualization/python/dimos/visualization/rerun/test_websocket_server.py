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

"""Tests for RerunWebSocketServer."""

from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
from http import HTTPStatus
import json
import threading
import time
from typing import Any
from uuid import uuid4

import pytest
from pytest_mock import MockerFixture
import websockets.asyncio.client as ws_client
from websockets.exceptions import InvalidStatus

from dimos.core.global_config import GlobalConfig
from dimos.visualization.rerun.websocket_server import RerunWebSocketServer


class MockViewerPublisher:
    """Simulates dimos-viewer sending JSON events over WebSocket."""

    def __init__(self, url: str) -> None:
        self._url = url
        self._ws: Any = None
        self._loop: asyncio.AbstractEventLoop | None = None

    def __enter__(self) -> MockViewerPublisher:
        self._loop = asyncio.new_event_loop()
        self._ws = self._loop.run_until_complete(self._connect())
        return self

    def __exit__(self, *_: Any) -> None:
        if self._ws is not None and self._loop is not None:
            self._loop.run_until_complete(self._ws.close())
        if self._loop is not None:
            self._loop.close()

    async def _connect(self) -> Any:
        return await ws_client.connect(self._url)

    def send_click(
        self, x: float, y: float, z: float, entity_path: str = "", timestamp_ms: int = 0
    ) -> None:
        self._send(
            {
                "type": "click",
                "x": x,
                "y": y,
                "z": z,
                "entity_path": entity_path,
                "timestamp_ms": timestamp_ms,
            }
        )

    def send_twist(
        self,
        linear_x: float,
        linear_y: float,
        linear_z: float,
        angular_x: float,
        angular_y: float,
        angular_z: float,
    ) -> None:
        self._send(
            {
                "type": "twist",
                "linear_x": linear_x,
                "linear_y": linear_y,
                "linear_z": linear_z,
                "angular_x": angular_x,
                "angular_y": angular_y,
                "angular_z": angular_z,
            }
        )

    def send_stop(self) -> None:
        self._send({"type": "stop"})

    def flush(self, delay: float = 0.1) -> None:
        time.sleep(delay)

    def _send(self, msg: dict[str, Any]) -> None:
        assert self._loop is not None and self._ws is not None
        self._loop.run_until_complete(self._ws.send(json.dumps(msg)))


@pytest.fixture()
def server(wait_for_server: Any) -> RerunWebSocketServer:
    # Port 0 avoids collisions between parallel test workers.
    module = RerunWebSocketServer(port=0, g=GlobalConfig(allowed_pages=""))
    try:
        module.start()
        wait_for_server(module.bound_port)
        yield module
    finally:
        module.stop()


@pytest.fixture()
def publisher(server: RerunWebSocketServer) -> MockViewerPublisher:
    with MockViewerPublisher(f"ws://127.0.0.1:{server.bound_port}/ws") as publisher:
        yield publisher  # type: ignore[misc]


def test_click_publishes_point_stamped(
    server: RerunWebSocketServer, publisher: MockViewerPublisher
) -> None:
    """Click event arrives as PointStamped with correct coords, frame_id, and timestamp."""
    received: list[Any] = []
    done = threading.Event()

    unsub = server.clicked_point.subscribe(lambda point: (received.append(point), done.set()))

    publisher.send_click(1.5, 2.5, 0.0, "/robot/base", timestamp_ms=5000)
    publisher.flush()
    done.wait(timeout=2.0)
    unsub()

    assert len(received) == 1
    point = received[0]
    assert point.x == pytest.approx(1.5)
    assert point.y == pytest.approx(2.5)
    assert point.z == pytest.approx(0.0)
    assert point.frame_id == "/robot/base"
    assert point.ts == pytest.approx(5.0)


def test_twist_publishes_on_tele_cmd_vel(
    server: RerunWebSocketServer, publisher: MockViewerPublisher
) -> None:
    """Twist event arrives as Twist on tele_cmd_vel."""
    received: list[Any] = []
    done = threading.Event()

    unsub = server.tele_cmd_vel.subscribe(lambda twist: (received.append(twist), done.set()))

    publisher.send_twist(0.5, 0.0, 0.0, 0.0, 0.0, 0.8)
    publisher.flush()
    done.wait(timeout=2.0)
    unsub()

    assert len(received) == 1
    assert received[0].linear.x == pytest.approx(0.5)
    assert received[0].angular.z == pytest.approx(0.8)


def test_stop_publishes_zero_twist(
    server: RerunWebSocketServer, publisher: MockViewerPublisher
) -> None:
    """Stop event publishes a zero Twist on tele_cmd_vel."""
    received: list[Any] = []
    done = threading.Event()

    unsub = server.tele_cmd_vel.subscribe(lambda twist: (received.append(twist), done.set()))

    publisher.send_stop()
    publisher.flush()
    done.wait(timeout=2.0)
    unsub()

    assert len(received) == 1
    assert received[0].is_zero()


def test_invalid_json_does_not_crash(server: RerunWebSocketServer) -> None:
    """Malformed JSON is silently dropped; server stays alive for the next message."""

    async def _send_bad() -> None:
        async with ws_client.connect(f"ws://127.0.0.1:{server.bound_port}/ws") as ws:
            await ws.send("this is not json {{")
            await asyncio.sleep(0.1)
            await ws.send(json.dumps({"type": "heartbeat", "timestamp_ms": 0}))
            await asyncio.sleep(0.1)

    asyncio.run(_send_bad())


def _gets_in(server: RerunWebSocketServer, origin: str | None, host: str = "localhost") -> bool:
    """Whether a client that dials `host` may connect. Without an origin it is a program."""

    async def _connect() -> bool:
        port = server.bound_port
        try:
            async with ws_client.connect(
                f"ws://{host}:{port}/ws", host="127.0.0.1", port=port, origin=origin, proxy=None
            ):
                return True
        except InvalidStatus as refused:
            assert refused.response.status_code == HTTPStatus.FORBIDDEN
            return False

    return asyncio.run(_connect())


@pytest.mark.parametrize(
    ("origin", "host"),
    [
        # The native viewer, on this computer or another one
        (None, "localhost"),
        (None, "192.168.1.7"),
        (None, "robot.example.com"),
        # Pages from this computer, such as Rerun's web viewer and Desktop
        ("http://localhost:9878", "localhost"),
        ("https://localhost", "127.0.0.1"),
        ("http://127.0.0.1:5555", "localhost"),
        ("http://127.8.8.8", "localhost"),
        ("http://[::1]:5555", "localhost"),
        ("http://desk.localhost:5555", "localhost"),
        # The same pages of a robot, opened on another computer
        ("http://192.168.1.7:9878", "192.168.1.7"),
        ("http://[fd00::7]:9878", "[fd00::7]"),
        ("http://[fd00::7]:9878", "[FD00:0:0:0:0:0:0:7]"),
        ("http://[::ffff:c000:207]:9878", "[::ffff:192.0.2.7]"),
        ("http://robot:9878", "robot"),
        ("http://robot.local:9878", "ROBOT.local"),
        ("http://desk.localhost:9878", "desk.localhost"),
        ("http://robot.lan:9878", "robot.lan"),
        ("http://robot.corp.internal", "robot.corp.internal"),
        ("http://robot.home.arpa", "robot.home.arpa"),
        ("https://robot.tail1234.ts.net", "robot.tail1234.ts.net"),
    ],
)
def test_programs_and_own_pages_get_in(
    server: RerunWebSocketServer, origin: str | None, host: str
) -> None:
    assert _gets_in(server, origin, host)


@pytest.mark.parametrize(
    ("origin", "host"),
    [
        ("https://site.example", "localhost"),
        ("https://site.example", "192.168.1.7"),
        # A name that its owner has pointed at this computer
        ("http://site.example:3030", "site.example"),
        ("http://127.0.0.1.site.example", "127.0.0.1.site.example"),
        # Names that only look like ours
        ("http://localhost.site.example", "localhost"),
        ("http://notlocal", "localhost"),
        ("http://site-ts.net", "site-ts.net"),
        # Another computer of the same network
        ("http://192.168.1.9", "192.168.1.7"),
        ("http://[fd00::9]", "[fd00::7]"),
        ("http://other.local", "robot.local"),
        # No address at all: a local file, or a frame of any website
        ("null", "localhost"),
        ("", "localhost"),
        ("http://[broken", "localhost"),
    ],
)
def test_other_pages_are_refused(server: RerunWebSocketServer, origin: str, host: str) -> None:
    assert not _gets_in(server, origin, host)


def test_allowed_pages_lets_the_listed_pages_in() -> None:
    allowed = GlobalConfig(allowed_pages="https://a.example, https://b.example,null")
    server = RerunWebSocketServer(port=0, g=allowed)
    try:
        server.start()
        assert _gets_in(server, "https://a.example")
        assert _gets_in(server, "https://b.example")
        assert not _gets_in(server, "https://b.example:8443")
        assert not _gets_in(server, "null")
    finally:
        server.stop()


def test_a_refused_page_is_logged_once(server: RerunWebSocketServer, mocker: MockerFixture) -> None:
    warning = mocker.patch("dimos.utils.web_origin.logger.warning")
    page = f"https://{uuid4().hex}.example"

    for _ in range(3):
        assert not _gets_in(server, page)

    warning.assert_called_once()
    assert "--allowed-pages" in warning.call_args.args[0]
    assert warning.call_args.kwargs["page"] == page


def test_websocket_url_is_dialable_for_the_bind_address() -> None:
    module = RerunWebSocketServer(host="0.0.0.0", port=3031)
    try:
        assert module.websocket_url() == "ws://localhost:3031/ws"
    finally:
        module.stop()


def test_websocket_url_waits_for_an_ephemeral_port() -> None:
    module = RerunWebSocketServer(host="127.0.0.1", port=0)
    try:
        with ThreadPoolExecutor(1) as pool:
            # Modules start in parallel, so the bridge may ask before start().
            url = pool.submit(module.websocket_url)
            module.start()
            assert url.result(timeout=5) == f"ws://127.0.0.1:{module.bound_port}/ws"
    finally:
        module.stop()


def test_restart_is_rejected_and_state_is_cleared() -> None:
    """A stopped server rejects restart and drops its listener state."""
    module = RerunWebSocketServer(port=0)
    try:
        module.start()
        assert module.bound_port > 0
        module.stop()
        with pytest.raises(AssertionError, match="server not started"):
            module.bound_port  # noqa: B018
        with pytest.raises(RuntimeError, match="cannot be restarted"):
            module.start()
    finally:
        module.stop()


def test_mixed_message_sequence(
    server: RerunWebSocketServer, publisher: MockViewerPublisher
) -> None:
    """Realistic session: heartbeat, click, twist, stop — only the click produces a point."""
    received: list[Any] = []
    done = threading.Event()
    unsub = server.clicked_point.subscribe(lambda point: (received.append(point), done.set()))

    publisher.send_click(7.0, 8.0, 9.0, "/map", timestamp_ms=1100)
    publisher.send_twist(0.3, 0.0, 0.0, 0.0, 0.0, 0.2)
    publisher.send_stop()
    publisher.flush()
    done.wait(timeout=2.0)
    unsub()

    assert len(received) == 1
    assert received[0].x == pytest.approx(7.0)
    assert received[0].y == pytest.approx(8.0)
    assert received[0].z == pytest.approx(9.0)
