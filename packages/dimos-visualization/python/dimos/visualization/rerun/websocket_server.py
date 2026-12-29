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
import concurrent.futures
from functools import lru_cache
from http import HTTPStatus
from ipaddress import IPv4Address, IPv6Address, ip_address
import json
import logging
import threading
import time
from typing import Any, Literal, TypedDict, Union
from urllib.parse import urlsplit

from pydantic import Field
import websockets
import websockets.asyncio.server as ws_server
from websockets.http11 import Request, Response

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.utils.generic import connect_host
from dimos.utils.logging_config import setup_logger
from dimos.visualization.rerun.constants import RERUN_WEBSOCKET_PORT

logger = setup_logger()


class ClickMsg(TypedDict):
    type: Literal["click"]
    x: float
    y: float
    z: float
    entity_path: str
    timestamp_ms: int


class TwistMsg(TypedDict):
    type: Literal["twist"]
    linear_x: float
    linear_y: float
    linear_z: float
    angular_x: float
    angular_y: float
    angular_z: float


class StopMsg(TypedDict):
    type: Literal["stop"]


class HeartbeatMsg(TypedDict):
    type: Literal["heartbeat"]
    timestamp_ms: int


ViewerMsg = Union[ClickMsg, TwistMsg, StopMsg, HeartbeatMsg]


def _handshake_noise_filter(record: logging.LogRecord) -> bool:
    """Drop noisy "opening handshake failed" records from port scanners etc."""
    msg = record.getMessage()
    return not ("opening handshake failed" in msg or "did not receive a valid HTTP request" in msg)


# Only a local network hands out these names. The owner of any other name can point it at
# this computer, and then their page has the same host as this server.
_LOCAL_SUFFIXES = (".local", ".lan", ".internal", ".home.arpa", ".ts.net")


def _page_allowed(origin: str | None, host: str | None, trusted_origins: list[str]) -> bool:
    """Whether a client with these `Origin` and `Host` headers may connect, and so move the robot.

    A browser names the page in `Origin`, and the page cannot change that. Programs such as the
    native viewer send none. A page gets in when it comes from this computer, when it is trusted,
    or when it comes from the host it connects to, under an IP address or a local name. The port
    does not matter, because the page of a viewer is served on another one.
    """
    if origin is None:
        return True
    page = _host(origin)
    if isinstance(page, str):
        this_computer = page == "localhost" or page.endswith(".localhost")
        local_name = "." not in page or page.endswith(_LOCAL_SUFFIXES)
    else:
        this_computer = page.is_loopback
        local_name = True
    same_host = local_name and page == _host(f"//{host or ''}")
    trusted = origin.lower() in (item.rstrip("/").lower() for item in trusted_origins)
    # `null` has no host. Any website can send it, so it cannot be trusted either.
    if page and (this_computer or same_host or trusted):
        return True
    _log_refused(origin, host)
    return False


def _host(url: str) -> str | IPv4Address | IPv6Address:
    """The host of a URL. An address is parsed, because IPv6 can spell the same one in many ways."""
    try:
        name = urlsplit(url).hostname or ""
    except ValueError:  # an IPv6 address that is none
        return ""
    try:
        return ip_address(name)
    except ValueError:
        return name


@lru_cache(maxsize=128)  # So that a page that keeps trying is logged once.
def _log_refused(origin: str, host: str | None) -> None:
    logger.warning(
        "Refused a web page that is not from this computer. If you trust it, open it from "
        "localhost, not as a file, or add "
        "`--rerunwebsocketserver.trusted-origins '[\"<page>\"]'` to `dimos run`",
        page=origin,
        server=host,
    )


class RerunWebSocketConfig(ModuleConfig):
    host: str = Field(default_factory=lambda m: m["g"].listen_host)
    port: int = RERUN_WEBSOCKET_PORT
    trusted_origins: list[str] = Field(default_factory=list)


class RerunWebSocketServer(Module):
    """This handles outputs from dimos-viewer (like keyboard controls)"""

    config: RerunWebSocketConfig

    clicked_point: Out[PointStamped]
    tele_cmd_vel: Out[Twist]

    _STARTUP_TIMEOUT = 10.0

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event: asyncio.Event | None = None
        self._server_ready = threading.Event()
        self._serve_future: concurrent.futures.Future[None] | None = None
        self._bound_port: int | None = None

    @property
    def host(self) -> str:
        return self.config.host

    @property
    def port(self) -> int:
        return self.config.port

    @property
    def bound_port(self) -> int:
        """Actual listening port (differs from `port` when configured as 0)."""
        assert self._bound_port is not None, "server not started"
        return self._bound_port

    @rpc
    def websocket_url(self) -> str:
        """The endpoint a viewer on this host dials.

        With port 0 this waits for the listener, since only then is the port known.
        """
        port = self.config.port
        if port == 0:
            if not self._server_ready.wait(timeout=self._STARTUP_TIMEOUT):
                raise TimeoutError("RerunWebSocketServer has not bound an ephemeral port yet")
            port = self.bound_port
        return f"ws://{connect_host(self.config.host)}:{port}/ws"

    @rpc
    def start(self) -> None:
        if self._loop is None:
            # A Module's loop dies with stop(); a stopped server cannot come back.
            raise RuntimeError("RerunWebSocketServer cannot be restarted; construct a new one")
        super().start()
        self._serve_future = asyncio.run_coroutine_threadsafe(self._serve(), self._loop)
        deadline = time.monotonic() + self._STARTUP_TIMEOUT
        while not self._server_ready.wait(timeout=0.05):
            if self._serve_future.done():
                self._serve_future.result()  # surfaces bind failures loudly
                raise RuntimeError("RerunWebSocketServer exited before becoming ready")
            if time.monotonic() > deadline:
                raise TimeoutError(
                    f"RerunWebSocketServer did not become ready on "
                    f"{self.host}:{self.port} within {self._STARTUP_TIMEOUT}s"
                )

    @rpc
    def stop(self) -> None:
        future = self._serve_future
        self._serve_future = None
        if (
            future is not None
            and not future.done()
            and self._loop is not None
            and not self._loop.is_closed()
            and self._stop_event is not None
        ):
            self._loop.call_soon_threadsafe(self._stop_event.set)
            try:
                # Wait for the serve coroutine to finish so the listening
                # socket is actually closed (and the port free) before the
                # module loop is torn down.
                future.result(timeout=5.0)
            except Exception:
                logger.warning("RerunWebSocketServer: serve task did not shut down cleanly")
        super().stop()
        self._server_ready.clear()
        self._bound_port = None

    async def _serve(self) -> None:
        self._stop_event = asyncio.Event()

        ws_logger = logging.getLogger("websockets.server")
        ws_logger.addFilter(_handshake_noise_filter)

        async with ws_server.serve(
            self._handle_client,
            host=self.host,
            port=self.port,
            process_request=self._refuse_other_pages,
            ping_interval=30,
            ping_timeout=30,
            logger=ws_logger,
        ) as server:
            self._bound_port = next(iter(server.sockets)).getsockname()[1]
            self._server_ready.set()
            await self._stop_event.wait()

    def _refuse_other_pages(
        self, connection: ws_server.ServerConnection, request: Request
    ) -> Response | None:
        origin, host = request.headers.get("Origin"), request.headers.get("Host")
        if _page_allowed(origin, host, self.config.trusted_origins):
            return None
        return connection.respond(HTTPStatus.FORBIDDEN, "This web page may not connect.\n")

    async def _handle_client(self, websocket: Any) -> None:
        if hasattr(websocket, "request") and websocket.request.path != "/ws":
            await websocket.close(1008, "Not Found")
            return
        addr = websocket.remote_address
        logger.info(f"RerunWebSocketServer: viewer connected from {addr}")
        try:
            async for raw in websocket:
                self._dispatch(raw)
        except websockets.ConnectionClosed:
            pass

    def _dispatch(self, raw: str | bytes) -> None:
        try:
            msg: dict[str, Any] = json.loads(raw)
        except json.JSONDecodeError:
            logger.warning(f"RerunWebSocketServer: ignoring non-JSON message: {raw!r}")
            return

        if not isinstance(msg, dict):
            return

        msg_type = msg.get("type")

        # dict.get's default is only used when the key is missing — if Rerun
        # sends a 2D-panel click the "z" key is present with value None, and
        # `float(None)` raises.  Coerce explicitly.
        def _num(v: Any) -> float:
            return float(v) if v is not None else 0.0

        if msg_type == "click":
            self.clicked_point.publish(
                PointStamped(
                    x=_num(msg.get("x")),
                    y=_num(msg.get("y")),
                    z=_num(msg.get("z")),
                    ts=_num(msg.get("timestamp_ms")) / 1000.0,
                    frame_id=str(msg.get("entity_path", "")),
                )
            )

        elif msg_type == "twist":
            self.tele_cmd_vel.publish(
                Twist(
                    linear=Vector3(
                        _num(msg.get("linear_x")),
                        _num(msg.get("linear_y")),
                        _num(msg.get("linear_z")),
                    ),
                    angular=Vector3(
                        _num(msg.get("angular_x")),
                        _num(msg.get("angular_y")),
                        _num(msg.get("angular_z")),
                    ),
                )
            )

        elif msg_type == "stop":
            self.tele_cmd_vel.publish(Twist.zero())
