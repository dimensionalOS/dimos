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

"""What each sensor's loop reads from its view, with a world that moves on while it works."""

import asyncio
from collections.abc import AsyncIterator, Sequence
import math
import threading
import time
from typing import Any

import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

TICKS = 3


# Off by any amount from wall time and still sent: these worlds keep a clock of their own.
ANY_STAMP = {"stamp_tolerance": math.inf, "imu_stamp_tolerance": math.inf}


class _World:
    """A world that is a second further on every time something casts into it."""

    def __init__(self) -> None:
        self.time = 1.0
        self.ticked: list[float] = []

    async def ready(self) -> None:
        """It has a frame from the start."""

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        for _ in range(TICKS):
            self.ticked.append(self.time)
            yield self.time


class _Raycaster:
    def __init__(self, world: _World) -> None:
        self.world = world

    def cast(self, origin: Any, directions: Any, max_range: float) -> tuple[Any, Any]:
        self.world.time += 1.0
        count = len(directions)
        return np.ones(count), np.tile([0.0, 0.0, 1.0], (count, 1))


class _View:
    def __init__(self, world: _World) -> None:
        self.world, self.time = world, 0.0
        self.mounted_at: list[str | None] = []
        self.rendered_from: list[str] = []
        self.imu_frames: list[str] = []

    def update(self, world: _World) -> None:
        self.time = world.time

    def pose(self, frame: str) -> tuple[Any, Any]:
        return np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])

    def owner(self, frame: str) -> str | None:
        return None

    def raycaster(
        self,
        groups: Sequence[int],
        mounted_at: str | None = None,
        blind_to_robots: Sequence[str] = (),
    ) -> _Raycaster:
        self.mounted_at.append(mounted_at)
        return _Raycaster(self.world)

    def twin(self) -> "_View":
        return self

    def render(self, camera: str, width: int, height: int) -> Any:
        self.rendered_from.append(camera)
        return np.zeros((height, width, 3), np.uint8)

    def close(self) -> None:
        pass

    def imu(self, sensor: str) -> tuple[Any, Any, Any]:
        self.imu_frames.append(sensor)
        return np.zeros(3), np.array([0.0, 0.0, 9.81]), np.array([1.0, 0.0, 0.0, 0.0])


def _run(
    sensor: Any,
    loop: str,
    stream: str,
    monkeypatch: pytest.MonkeyPatch,
    opening: float = 0.0,
    world: _World | None = None,
) -> dict[str, Any]:
    """Run ``sensor``'s ``loop`` in ``world`` (a new _World unless given), its view taking ``opening`` sim seconds to open."""
    world = world or _World()
    view = _View(world)
    published: list[Any] = []
    sensor._world = world

    def open_view(*_mount: Any) -> _View:
        world.time += opening
        return view

    monkeypatch.setattr(sensor, "open_view", open_view)
    monkeypatch.setattr(getattr(sensor, stream), "publish", published.append)
    asyncio.run(getattr(sensor, loop)())
    return {"view": view, "published": published, "ticked": world.ticked}


class _Paced(_World):
    """A world a second further on each tick, whose next tick waits for the frame drawn in a thread to be sent."""

    def __init__(self) -> None:
        super().__init__()
        self.sent = asyncio.Event()

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        for _ in range(TICKS):
            self.time += 1.0
            self.ticked.append(self.time)
            yield self.time
            await self.sent.wait()
            self.sent.clear()


def test_a_camera_sends_each_frame_with_its_camera_info_in_its_optical_frame(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.packages.sim2.modules.camera.module import SimCamera

    camera = SimCamera(instance_name="left/camera", stamp_tolerance=math.inf, width=8, height=6)
    world, mounts, sent = _Paced(), [], {"color_image": [], "camera_info": []}
    view = _View(world)
    camera._world = world

    def open_view(mount: Any, *_quality: Any) -> _View:
        mounts.append(mount)
        return view

    monkeypatch.setattr(camera, "open_view", open_view)
    monkeypatch.setattr(camera.camera_info, "publish", sent["camera_info"].append)

    def send(frame: Any) -> None:
        sent["color_image"].append(frame)
        world.sent.set()

    monkeypatch.setattr(camera.color_image, "publish", send)
    try:
        asyncio.run(camera._capture())
    finally:
        camera.stop()
    optical = camera.optical_frame_id
    assert [mount.frame_id for mount in mounts] == [optical]
    assert set(view.rendered_from) == {optical}
    # Its first tick waits for the world, and each after it is a frame.
    frames = sent["color_image"]
    assert [frame.ts for frame in frames] == [info.ts for info in sent["camera_info"]]
    assert len(frames) == TICKS
    assert frames[0].shape[:2] == (6, 8)
    assert {m.frame_id for m in frames + sent["camera_info"]} == {optical}


class _Endless(_World):
    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        while True:
            yield self.time
            await asyncio.sleep(0)


def test_a_stopped_camera_closes_its_views_only_once_their_frames_are_drawn(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.packages.sim2.modules.camera.module import SimCamera

    camera = SimCamera(instance_name="left/camera", stamp_tolerance=math.inf, width=8, height=6)
    world, events = _Endless(), []
    drawing, release = threading.Event(), threading.Event()

    class _Slow(_View):
        def render(self, camera: str, width: int, height: int) -> Any:
            drawing.set()
            release.wait()
            events.append("drawn")
            return np.zeros((height, width, 3), np.uint8)

        def close(self) -> None:
            events.append("closed")

    camera._world = world
    monkeypatch.setattr(camera, "open_view", lambda *_: _Slow(world))
    monkeypatch.setattr(camera.color_image, "publish", lambda _frame: events.append("sent"))

    async def stop_while_drawing() -> None:
        capturing = asyncio.ensure_future(camera._capture())
        await asyncio.to_thread(drawing.wait)
        capturing.cancel()
        # Let the drawing end only after the stop has reached the camera.
        asyncio.get_running_loop().call_soon(release.set)
        with pytest.raises(asyncio.CancelledError):
            await capturing

    try:
        asyncio.run(stop_while_drawing())
    finally:
        camera.stop()
    assert "drawn" in events and "sent" not in events
    assert events.index("closed") > events.index("drawn"), events


def test_a_reading_off_wall_time_by_more_than_its_tolerance_is_dropped_and_warned_once(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.packages.sim2.modules.imu.module import SimImu
    from dimos.packages.sim2.protocols import sim as sim_protocol

    imu = SimImu(instance_name="dog/imu/simimu", attached_to="imu")
    warned: list[str] = []
    monkeypatch.setattr(sim_protocol.logger, "warning", warned.append)
    now = time.time()

    class _HeldClock:
        """The time module, with wall time held still so how long the calls take never moves a reading off it."""

        def __getattr__(self, name: str) -> Any:
            return getattr(time, name)

        def time(self) -> float:
            return now

    monkeypatch.setattr(sim_protocol, "time", _HeldClock())
    period = 1 / imu.config.rate_hz
    try:
        sent = [imu.on_time("imu", stamp, period, None) for stamp in (now, now - 1, now - 1)]
        sent.append(imu.on_time("imu", now, period, None))
        sent.append(imu.on_time("imu", now - 1, period, None))
        tolerated = imu.on_time("imu", now - 1, period, 2.0)
    finally:
        imu.stop()

    assert sent == [True, False, False, True, False]
    # Once when it fell behind, and again only after it had caught up.
    assert len(warned) == 2
    assert tolerated
