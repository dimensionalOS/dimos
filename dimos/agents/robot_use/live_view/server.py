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

"""The live view's web server: one page, and one WebSocket that carries everything.

Text frames are JSON messages, each with a ``type``. Binary frames are camera pictures:
``0x01``, the camera name's length (one byte), the name, the picture's stamp (float64,
little-endian), then the JPEG.

A browser that connects gets the setup (``hello``), the latest of each state (joints,
cameras, the agent's in-flight turn, ...), then the histories (the episode's robot events
and each followed conversation's transcript), then everything live.
"""

from __future__ import annotations

import asyncio
from collections import deque
from collections.abc import AsyncIterator, Sequence
from contextlib import asynccontextmanager
from dataclasses import dataclass, field
import html
import json
from pathlib import Path
import struct
import threading
import time
from typing import Any

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, Response
from fastapi.staticfiles import StaticFiles
import numpy as np
from numpy.typing import NDArray
import uvicorn

from dimos.agents.robot_use.live_view.scene import ArmScene, describe, joint_positions
from dimos.agents.robot_use.live_view.sources import AgentWatch, EpisodeTail
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

STATIC = Path(__file__).parent / "static"
#: three.js, as the web cockpit's build cached it; else the same version from a CDN.
THREE_VERSION = "0.186.0"
THREE_CACHE = (
    Path.home() / ".cache" / "deno" / "npm" / "registry.npmjs.org" / "three" / THREE_VERSION
)
THREE_CDN = f"https://cdn.jsdelivr.net/npm/three@{THREE_VERSION}"
#: Most robot events and transcript items kept for a browser that connects later.
MAX_HISTORY = 5000
#: The episode files the page may fetch, by suffix, with their media types.
EPISODE_FILES = {".jpg": "image/jpeg", ".png": "image/png"}
#: Most messages queued for one slow browser before it is dropped.
MAX_QUEUE = 20000


@dataclass
class LiveViewSettings:
    """What the live view serves.

    Attributes:
        cameras: The cameras' names (``cam_head``...), in the order shown.
        episodes_dir: The robot API's episode logs (one folder per episode).
        gateway_sockets: The agent gateways' sockets, first found first; empty follows none.
        title: The page's title.
        host, port: Where the page is served.
        max_fps: Most pictures per second per camera sent to browsers.
        max_width: Pictures wider than this are scaled down before sending.
        jpeg_quality: The pictures' JPEG quality.
        joint_hz: Most joint updates (and arm poses) per second sent to browsers.
        world_frame: The tf frame cameras are posed in.
    """

    cameras: Sequence[str]
    episodes_dir: Path
    gateway_sockets: Sequence[Path]
    title: str = "Robot live view"
    host: str = "127.0.0.1"
    port: int = 7790
    max_fps: float = 12.0
    max_width: int = 1280
    jpeg_quality: int = 72
    joint_hz: float = 30.0
    world_frame: str = "world"


@dataclass(eq=False)  # by identity: clients are kept in a set
class _Client:
    socket: WebSocket
    queue: deque[str | bytes] = field(default_factory=deque)
    latest: dict[str, str | bytes] = field(default_factory=dict)
    wake: asyncio.Event = field(default_factory=asyncio.Event)


class Hub:
    """Keeps the latest state and the histories, and fans messages out to browsers.

    ``state`` and ``frame`` keep only the newest value per key and a slow browser skips to
    it; ``event`` messages are kept in order and every browser gets all of them.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._clients: set[_Client] = set()
        self._loop: asyncio.AbstractEventLoop | None = None
        self.state: dict[str, str] = {}
        self.frames: dict[str, bytes] = {}
        self.robot: deque[str] = deque(maxlen=MAX_HISTORY)
        self.agent: dict[str, deque[str]] = {}

    def bind(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    # From any thread.

    def set_state(self, key: str, message: dict[str, Any]) -> None:
        text = json.dumps(message, default=_jsonable)
        with self._lock:
            self.state[key] = text
        self._send(lambda c: _latest(c, key, text))

    def drop_state(self, key: str) -> None:
        with self._lock:
            self.state.pop(key, None)

    def set_frame(self, camera: str, data: bytes) -> None:
        with self._lock:
            self.frames[camera] = data
        self._send(lambda c: _latest(c, f"frame:{camera}", data))

    def robot_event(self, message: dict[str, Any], reset: bool = False) -> None:
        text = json.dumps(message, default=_jsonable)
        with self._lock:
            if reset:
                self.robot.clear()
            self.robot.append(text)
        self._send(lambda c: _queue(c, text))

    def agent_event(self, conversation: str, message: dict[str, Any], reset: bool = False) -> None:
        text = json.dumps(message, default=_jsonable)
        with self._lock:
            items = self.agent.setdefault(conversation, deque(maxlen=MAX_HISTORY))
            if reset:
                items.clear()
            items.append(text)
        self._send(lambda c: _queue(c, text))

    def agent_closed(self, conversation: str) -> None:
        with self._lock:
            self.agent.pop(conversation, None)

    def _send(self, action: Any) -> None:
        loop = self._loop
        if loop is None or loop.is_closed():
            return

        def fan_out() -> None:
            for client in list(self._clients):
                action(client)

        try:
            loop.call_soon_threadsafe(fan_out)
        except RuntimeError:
            pass  # the server is shutting down

    # On the server's loop.

    async def serve(self, socket: WebSocket, hello: dict[str, Any]) -> None:
        client = _Client(socket)
        with self._lock:
            backlog: list[str | bytes] = [json.dumps(hello, default=_jsonable)]
            backlog += list(self.state.values())
            backlog += list(self.robot)
            for items in self.agent.values():
                backlog += list(items)
            frames = [frame for frame in self.frames.values()]
            self._clients.add(client)
        client.queue.extend(backlog)
        for frame in frames:
            client.queue.append(frame)
        client.wake.set()
        try:
            await asyncio.gather(self._pump(client), self._drain(socket))
        except (WebSocketDisconnect, RuntimeError, ConnectionError):
            pass
        finally:
            with self._lock:
                self._clients.discard(client)

    async def _pump(self, client: _Client) -> None:
        while True:
            await client.wake.wait()
            client.wake.clear()
            while client.queue:
                await _write(client.socket, client.queue.popleft())
            latest, client.latest = client.latest, {}
            for message in latest.values():
                await _write(client.socket, message)

    async def _drain(self, socket: WebSocket) -> None:
        # Browsers send nothing yet; reading notices the disconnect.
        while True:
            await socket.receive_text()


def _latest(client: _Client, key: str, message: str | bytes) -> None:
    client.latest[key] = message
    client.wake.set()


def _queue(client: _Client, message: str | bytes) -> None:
    if len(client.queue) >= MAX_QUEUE:
        client.queue.clear()  # far behind: it reloads the histories on reconnect
        return
    client.queue.append(message)
    client.wake.set()


async def _write(socket: WebSocket, message: str | bytes) -> None:
    if isinstance(message, bytes):
        await socket.send_bytes(message)
    else:
        await socket.send_text(message)


def _jsonable(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    return repr(value)


def frame_message(camera: str, stamp: float, jpeg: bytes) -> bytes:
    name = camera.encode()
    return bytes([1, len(name)]) + name + struct.pack("<d", stamp) + jpeg


class LiveViewServer:
    """The live view: feed it stream messages (``on_*``); it serves the page.

    Args:
        settings: What to serve.
        scene: The arm for the 3-D panel; None shows no arm.
        lookup: ``(parent, child) -> 4 x 4 | None``, a tf lookup for the cameras' poses.
    """

    def __init__(
        self,
        settings: LiveViewSettings,
        scene: ArmScene | None = None,
        lookup: Any = None,
    ) -> None:
        self.settings = settings
        self.scene = scene
        self._lookup = lookup
        self.hub = Hub()
        self._camera_frames: dict[str, str] = {}
        self._camera_info: dict[str, dict[str, Any]] = {}
        self._last_frame: dict[str, float] = {}
        self._last_joints = 0.0
        self._last_command = 0.0
        self._started = time.time()
        self._episodes = EpisodeTail(settings.episodes_dir, self._on_episode)
        self._agent = (
            AgentWatch(settings.gateway_sockets, self._on_agent)
            if settings.gateway_sockets
            else None
        )
        self._server: uvicorn.Server | None = None
        self._thread: threading.Thread | None = None

    @property
    def url(self) -> str:
        return f"http://{self.settings.host}:{self.settings.port}/"

    # Lifecycle.

    def start(self) -> None:
        app = self._app()
        config = uvicorn.Config(
            app,
            host=self.settings.host,
            port=self.settings.port,
            log_level="warning",
            ws="websockets-sansio",
        )
        self._server = uvicorn.Server(config)
        self._thread = threading.Thread(target=self._server.run, name="live-view", daemon=True)
        self._thread.start()
        self._episodes.start()
        if self._agent is not None:
            self._agent.start()
        logger.info(f"Live view at {self.url}")

    def stop(self) -> None:
        if self._agent is not None:
            self._agent.stop()
        self._episodes.stop()
        if self._server is not None:
            self._server.should_exit = True
        if self._thread is not None:
            self._thread.join(timeout=5)

    def _hello(self) -> dict[str, Any]:
        return {
            "type": "hello",
            "title": self.settings.title,
            "cameras": list(self.settings.cameras),
            "arm": describe(self.scene) if self.scene is not None else None,
            "agent": self._agent is not None,
            "gateways": [str(s) for s in self.settings.gateway_sockets],
            "episodes": str(self.settings.episodes_dir),
            "started": self._started,
        }

    def _app(self) -> FastAPI:
        @asynccontextmanager
        async def lifespan(app: FastAPI) -> AsyncIterator[None]:
            self.hub.bind(asyncio.get_running_loop())
            yield

        app = FastAPI(title=self.settings.title, lifespan=lifespan)
        three = (
            "/vendor/three" if (THREE_CACHE / "build" / "three.module.js").exists() else THREE_CDN
        )

        @app.get("/", response_class=HTMLResponse)
        async def root() -> str:
            page = (STATIC / "index.html").read_text()
            return page.replace("{{THREE}}", three).replace(
                "{{TITLE}}", html.escape(self.settings.title)
            )

        @app.get("/model/{link}.glb")
        async def model(link: str) -> Response:
            if self.scene is None or link not in self.scene.links:
                return Response(status_code=404)
            return Response(self.scene.glb(link), media_type="model/gltf-binary")

        @app.get("/episodes/{path:path}")
        async def episode_file(path: str) -> Response:
            # The robot API's saved pictures; nothing outside the episodes folder.
            root = self.settings.episodes_dir.resolve()
            target = (root / path).resolve()
            if not target.is_relative_to(root) or target.suffix not in EPISODE_FILES:
                return Response(status_code=404)
            if not target.is_file():
                return Response(status_code=404)
            return Response(target.read_bytes(), media_type=EPISODE_FILES[target.suffix])

        @app.websocket("/ws")
        async def stream(socket: WebSocket) -> None:
            await socket.accept()
            await self.hub.serve(socket, self._hello())

        app.mount("/static", StaticFiles(directory=STATIC), name="static")
        if three.startswith("/"):
            app.mount("/vendor/three", StaticFiles(directory=THREE_CACHE), name="three")
        return app

    # Stream input, from any thread.

    def on_image(self, camera: str, pixels_bgr: NDArray[np.uint8], stamp: float) -> None:
        now = time.monotonic()
        if now - self._last_frame.get(camera, 0.0) < 1.0 / self.settings.max_fps:
            return
        self._last_frame[camera] = now
        import cv2  # heavy native extension: imported where it is used

        image: NDArray[Any] = pixels_bgr
        height, width = image.shape[:2]
        if width > self.settings.max_width:
            scale = self.settings.max_width / width
            image = cv2.resize(image, (self.settings.max_width, round(height * scale)))
        ok, jpeg = cv2.imencode(
            ".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.settings.jpeg_quality]
        )
        if ok:
            self.hub.set_frame(camera, frame_message(camera, stamp, jpeg.tobytes()))

    def on_camera_info(self, camera: str, info: Any) -> None:
        message = {
            "type": "camera_info",
            "camera": camera,
            "frame": info.frame_id,
            "width": info.width,
            "height": info.height,
            "K": list(info.K),
            "D": list(info.D or []),
            "model": info.distortion_model,
        }
        if self._camera_info.get(camera) == message:
            return  # it comes with every picture
        self._camera_info[camera] = message
        self._camera_frames[camera] = info.frame_id
        self.hub.set_state(f"camera_info:{camera}", message)

    def on_joint_state(
        self,
        names: Sequence[str],
        position: Sequence[float],
        velocity: Sequence[float],
        effort: Sequence[float],
        stamp: float,
    ) -> None:
        now = time.monotonic()
        if now - self._last_joints < 1.0 / self.settings.joint_hz:
            return
        self._last_joints = now
        message: dict[str, Any] = {
            "type": "joints",
            "t": stamp,
            "names": list(names),
            "position": [float(v) for v in position],
            "velocity": [float(v) for v in velocity],
            "effort": [float(v) for v in effort],
        }
        if self.scene is not None:
            message["links"] = self.scene.poses(joint_positions(names, position))
        if self._lookup is not None:
            cameras = {}
            for camera, frame in self._camera_frames.items():
                pose = self._lookup(self.settings.world_frame, frame)
                if pose is not None:
                    cameras[camera] = np.asarray(pose).reshape(-1).tolist()
            message["cameras"] = cameras
        self.hub.set_state("joints", message)

    def on_joint_command(
        self, names: Sequence[str], position: Sequence[float], stamp: float
    ) -> None:
        now = time.monotonic()
        if now - self._last_command < 1.0 / self.settings.joint_hz:
            return
        self._last_command = now
        message: dict[str, Any] = {
            "type": "command",
            "t": stamp,
            "names": list(names),
            "position": [float(v) for v in position],
        }
        if self.scene is not None:
            message["links"] = self.scene.poses(joint_positions(names, position))
        self.hub.set_state("command", message)

    # Followed sources.

    def _on_episode(self, record: dict[str, Any]) -> None:
        if record["type"] == "episode":
            # In the event queue, not as a state: it must reach a browser before the
            # episode's events, never after.
            self.hub.robot_event(record, reset=True)
        else:
            self.hub.robot_event(record)

    def _on_agent(self, line: dict[str, Any]) -> None:
        kind = line.get("type")
        conversation = str(line.get("conversation", ""))
        if kind == "status":
            self.hub.set_state("agent_status", {**line, "type": "agent_status"})
        elif kind == "conversations":
            self.hub.set_state("agent_rows", {**line, "type": "agent_rows"})
        elif kind == "items":
            self.hub.agent_event(
                conversation, {**line, "type": "agent_items"}, reset=bool(line.get("history"))
            )
        elif kind == "live":
            self.hub.set_state(f"live:{conversation}", {**line, "type": "agent_live"})
        elif kind == "closed":
            self.hub.agent_closed(conversation)
            self.hub.drop_state(f"live:{conversation}")
            self.hub.set_state(f"closed:{conversation}", {**line, "type": "agent_closed"})
        else:
            self.hub.robot_event({**line, "type": "agent_error"})
