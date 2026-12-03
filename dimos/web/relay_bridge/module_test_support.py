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

"""Shared fakes and helpers for the RelayBridgeModule unit-test files
(test_relay_bridge_module.py, test_relay_bridge_authoring.py): no network,
no Deno, no LCM. Relay discovery and `RelayClient.connect` are replaced by
fakes (patch_relay) and fake transports sit under the module's `In` streams, so lazy
subscribe/unsubscribe, the encode path, publishing, and reconnect are all
observable directly.
"""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator, Callable, Sequence
import threading
import time
from types import SimpleNamespace
from typing import Any

import pytest

from dimos.web.relay_bridge import relay_bridge_module, teleop
from dimos.web.relay_bridge.protocol import PROTOCOL_VERSION, DataFrame, IceServer, Msg, RtcTrack
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
from dimos.web.relay_bridge.wt_client import RelayClient, RelayInfo

# What the fake /api/info answers; the URL is never dialed.
FAKE_INFO = RelayInfo(wt_url="https://127.0.0.1:1", cert_hash="fake", v=PROTOCOL_VERSION)
# A relay with Cloudflare configured: track channels (v7).
FAKE_INFO_RTC = RelayInfo(
    wt_url="https://127.0.0.1:1", cert_hash="fake", v=PROTOCOL_VERSION, rtc=True
)


# Every fake below notifies this after it changes, so a test can wait on the change itself.
CHANGED = threading.Condition()


def notify_changed() -> None:
    with CHANGED:
        CHANGED.notify_all()


def wait_for(cond: Callable[[], Any]) -> None:
    """Block until a fake's change makes `cond` true; no time limit (pytest-timeout bounds a hang)."""
    with CHANGED:
        CHANGED.wait_for(cond)


class NotifyingList(list[Any]):
    """A list a callback appends to from another thread, notifying CHANGED so wait_for sees it."""

    def append(self, item: Any) -> None:
        super().append(item)
        notify_changed()


class TeleopClock:
    """The teleop clock, stepped by the test; the deadman's poll returns only when the test ticks it."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.now = (
            time.monotonic()
        )  # any nonzero start; the teleop code reads 0.0 as "nothing received"
        self.requested = 0  # poll returns the test allowed
        self.served = 0  # poll returns that happened
        self._loop: asyncio.AbstractEventLoop | None = None
        self._wake: asyncio.Event | None = None

        async def ticked_poll(seconds: float) -> None:
            while self.served >= self.requested:
                self._loop = asyncio.get_running_loop()
                self._wake = asyncio.Event()
                await self._wake.wait()
            self.served += 1
            notify_changed()

        monkeypatch.setattr(teleop, "time", SimpleNamespace(monotonic=lambda: self.now))
        monkeypatch.setattr(teleop, "asyncio", SimpleNamespace(sleep=ticked_poll))

    def tick(self) -> None:
        """Let the deadman's poll return once, so it checks the clock."""
        self.requested += 1
        loop = self._loop
        if loop is not None:
            loop.call_soon_threadsafe(self._set_wake)

    def _set_wake(self) -> None:
        if self._wake is not None:
            self._wake.set()

    def step(self, seconds: float) -> None:
        """Advance the clock, and let the deadman check it."""
        self.now += seconds
        self.tick()

    def watchdog_checked(self) -> None:
        """Wait until the deadman has run one full check at the current time."""
        start = self.served
        self.tick()
        self.tick()
        # The second poll returning means the check after the first one finished.
        wait_for(lambda: self.served >= start + 2)


def wait_task_done(module: RelayBridgeModule, task: asyncio.Future[Any]) -> None:
    """Block until a task on the module loop finishes (done, failed or cancelled); no time limit."""
    assert module._loop is not None
    asyncio.run_coroutine_threadsafe(asyncio.wait({task}), module._loop).result()


class FakePublisher:
    """RtcPublisher stand-in: records the handshake and the frames fed. The
    connection "fails" through `accept_error`, and is "lost" once connected
    through `lost` (set on the module loop: fail_peer)."""

    def __init__(self, channels: Sequence[str]) -> None:
        self.channels = tuple(channels)
        self.ice: list[IceServer] | None = None
        self.accepted: str | None = None
        self.accept_error: Exception | None = None
        self.fed: list[tuple[str, Any]] = []
        self.closed = 0
        self.lost = asyncio.Event()
        # Channels whose next feed reports a media gap past the track lifetime.
        self.stalled: set[str] = set()

    async def start(self, ice_servers: Sequence[IceServer]) -> tuple[str, list[RtcTrack]]:
        self.ice = list(ice_servers)
        tracks = [RtcTrack(ch=ch, mid=str(i)) for i, ch in enumerate(self.channels)]
        return "v=0\r\nfake-offer\r\n", tracks

    async def accept(self, answer_sdp: str) -> None:
        self.accepted = answer_sdp
        if self.accept_error is not None:
            raise self.accept_error

    async def wait_lost(self) -> str:
        await self.lost.wait()
        return "failed"

    def feed(self, ch: str, image: Any) -> bool:
        self.fed.append((ch, image))
        if ch not in self.stalled:
            return False
        self.stalled.discard(ch)
        return True

    async def close(self) -> None:
        self.closed += 1


def install_fake_publisher(monkeypatch: pytest.MonkeyPatch) -> list[FakePublisher]:
    """Route the bridge's SFU peer construction to FakePublisher (no aiortc);
    returns the list every constructed publisher is appended to."""
    made: list[FakePublisher] = []

    def factory(channels: Sequence[str]) -> FakePublisher:
        made.append(FakePublisher(channels))
        return made[-1]

    monkeypatch.setattr(relay_bridge_module, "_make_rtc_publisher", factory)
    return made


class FakeWriter:
    def __init__(self) -> None:
        self.offers: list[tuple[bytes, dict[str, Any] | None]] = []
        # ts kept apart so offer-list equality asserts ignore it (a replay
        # carries its source arrival time, a live frame None).
        self.tss: list[float | None] = []

    def offer(
        self, payload: bytes, meta: dict[str, Any] | None = None, ts: float | None = None
    ) -> None:
        self.offers.append((payload, meta))
        self.tss.append(ts)
        notify_changed()


class FakeClient:
    """Duck-typed RelayClient: everything the module touches, nothing else."""

    def __init__(self, hello_error: Exception | None = None) -> None:
        self.hello_args: tuple[Any, Any] | None = None
        self.hello_token: str | None = None
        self.hello_error = hello_error
        self.control_msgs: asyncio.Queue[Msg | DataFrame] = asyncio.Queue()
        self.closed = asyncio.Event()
        self.writers: dict[str, FakeWriter] = {}
        self.frames: list[tuple[str, bytes, str, dict[str, Any] | None]] = []
        # Robot-opened one-shot @control frames (publish acks/nacks).
        self.control_frames: list[Msg] = []
        self.close_count = 0
        self.keepalive_started = False
        # Relay pushes sent by the test, and how many the bridge has finished handling.
        self.pushed = 0
        self.handled = 0

    async def hello(
        self,
        timeout: float = 5.0,
        *,
        robot: Any = None,
        manifest: Any = None,
        token: str | None = None,
    ) -> None:
        self.hello_args = (robot, manifest)
        self.hello_token = token
        if self.hello_error is not None:
            raise self.hello_error

    def start_keepalive(self) -> None:
        self.keepalive_started = True
        notify_changed()

    def latest_writer(self, ch: str, *, stale_after: float = 0.5) -> FakeWriter:
        writer = FakeWriter()
        self.writers[ch] = writer
        return writer

    def send_frame(
        self,
        ch: str,
        payload: bytes,
        *,
        delivery: str = "reliable",
        meta: dict[str, Any] | None = None,
        ts: float | None = None,
    ) -> int:
        self.frames.append((ch, bytes(payload), delivery, meta))
        notify_changed()
        return 1

    def send_control_frame(self, msg: Msg) -> int:
        self.control_frames.append(msg)
        notify_changed()
        return 1

    async def control_messages(self) -> AsyncIterator[Msg | DataFrame]:
        while True:
            get = asyncio.ensure_future(self.control_msgs.get())
            closed = asyncio.ensure_future(self.closed.wait())
            try:
                done, _ = await asyncio.wait({get, closed}, return_when=asyncio.FIRST_COMPLETED)
            finally:
                closed.cancel()
                if not get.done():
                    get.cancel()
            if get in done:
                yield get.result()
                # The consumer asked for the next one, so it finished handling this one.
                self.handled += 1
                notify_changed()
                continue
            return

    async def close(self) -> None:
        self.close_count += 1
        self.closed.set()
        notify_changed()


class FakeTransport:
    """In-stream transport stub: counts subscribers, publishes synchronously
    (the test thread plays the LCM callback thread)."""

    def __init__(self) -> None:
        self.subscribers: list[Callable[[Any], Any]] = []
        self.unsubscribed = 0
        self.unsubscribe_attempts = 0
        self.unsubscribe_error: Exception | None = None

    def subscribe(self, cb: Callable[[Any], Any], stream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        notify_changed()

        def unsubscribe() -> None:
            self.unsubscribe_attempts += 1
            notify_changed()
            if self.unsubscribe_error is not None:
                raise self.unsubscribe_error
            self.subscribers.remove(cb)
            self.unsubscribed += 1
            notify_changed()

        return unsubscribe

    def publish(self, msg: Any) -> None:
        for cb in list(self.subscribers):
            cb(msg)

    def stop(self) -> None:  # called by In.stop() during module close
        self.subscribers.clear()
        notify_changed()


class FakeRelay:
    """RelayProcess stand-in for the respawn/teardown paths."""

    def __init__(self, running: bool) -> None:
        self.running = running
        self.stops = 0

    def is_running(self) -> bool:
        return self.running

    def poll(self) -> int | None:
        return None  # what a FAILED start reads: no process at all

    def stop(self) -> None:
        self.stops += 1
        self.running = False


def wait_until(cond: Callable[[], bool], timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def flush_loop(module: RelayBridgeModule) -> None:
    """Wait until all callbacks already queued on the module loop have run."""
    loop = module._loop
    assert loop is not None
    flushed = threading.Event()
    loop.call_soon_threadsafe(flushed.set)
    flushed.wait()


def patch_relay(
    monkeypatch: pytest.MonkeyPatch, fake_connect: Callable[..., Any], info: RelayInfo = FAKE_INFO
) -> None:
    """Route the module's relay discovery and connect to fakes: /api/info
    answers `info` and RelayClient.connect is `fake_connect(url, role, **kw)`."""

    async def fake_fetch(base_url: str, **kwargs: Any) -> RelayInfo:
        return info

    monkeypatch.setattr(relay_bridge_module, "fetch_relay_info", fake_fetch)
    monkeypatch.setattr(RelayClient, "connect", fake_connect)


def make_bridge(
    monkeypatch: pytest.MonkeyPatch,
    *,
    wire: tuple[str, ...] = ("color_image", "odometry"),
    available_channels: tuple[str, ...] | None = None,
    manifest: dict[str, Any] | None = None,
    hello_errors: tuple[Exception | None, ...] = (),
    relay: FakeRelay | None = None,
    info: RelayInfo = FAKE_INFO,
    rtc: bool = True,
) -> tuple[RelayBridgeModule, list[FakeClient]]:
    clients: list[FakeClient] = []

    async def fake_connect(url: str, role: str, **kwargs: Any) -> FakeClient:
        error = hello_errors[len(clients)] if len(clients) < len(hello_errors) else None
        clients.append(FakeClient(hello_error=error))
        notify_changed()
        return clients[-1]

    patch_relay(monkeypatch, fake_connect, info)
    module = RelayBridgeModule(
        relay_url="http://127.0.0.1:1",
        open_browser=False,
        robot_id="unit-bot",
        available_channels=available_channels,
        manifest=manifest,
        rtc=rtc,
    )
    module._relay = relay  # type: ignore[assignment]  # duck-typed RelayProcess stand-in
    for ch in wire:
        getattr(module, ch).transport = FakeTransport()
    module.start()
    return module, clients


def push(module: RelayBridgeModule, client: FakeClient, msg: Msg | DataFrame) -> None:
    """Deliver a relay push onto the module's own event loop (queue affinity)."""
    assert module._loop is not None
    client.pushed += 1
    module._loop.call_soon_threadsafe(client.control_msgs.put_nowait, msg)


def kill_session(module: RelayBridgeModule, client: FakeClient) -> None:
    assert module._loop is not None
    module._loop.call_soon_threadsafe(client.closed.set)


def fail_peer(module: RelayBridgeModule, publisher: FakePublisher) -> None:
    """The connected SFU peer fails (ICE/DTLS), as the bridge's task sees it."""
    assert module._loop is not None
    module._loop.call_soon_threadsafe(publisher.lost.set)


def image_transport(module: RelayBridgeModule) -> FakeTransport:
    transport = module.color_image.transport
    assert isinstance(transport, FakeTransport)
    return transport


def odometry_transport(module: RelayBridgeModule) -> FakeTransport:
    transport = module.odometry.transport
    assert isinstance(transport, FakeTransport)
    return transport


def costmap_transport(module: RelayBridgeModule) -> FakeTransport:
    transport = module.global_costmap.transport
    assert isinstance(transport, FakeTransport)
    return transport


def start_authored(
    monkeypatch: pytest.MonkeyPatch, blueprint: Any, wire: tuple[str, ...]
) -> tuple[RelayBridgeModule, list[FakeClient]]:
    """Start a cockpit()-compiled bridge atom (possibly a generated class)
    against the fake relay client, mirroring make_bridge."""
    (atom,) = blueprint.blueprints
    clients: list[FakeClient] = []

    async def fake_connect(url: str, role: str, **kwargs: Any) -> FakeClient:
        clients.append(FakeClient())
        notify_changed()
        return clients[-1]

    patch_relay(monkeypatch, fake_connect)
    module = atom.module(
        relay_url="http://127.0.0.1:1", open_browser=False, robot_id="unit-bot", **atom.kwargs
    )
    for ch in wire:
        getattr(module, ch).transport = FakeTransport()
    module.start()
    return module, clients


def transport_of(module: RelayBridgeModule, ch: str) -> FakeTransport:
    transport = getattr(module, ch).transport
    assert isinstance(transport, FakeTransport)
    return transport
