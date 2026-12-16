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
from collections.abc import AsyncIterator, Iterator, Sequence
import math
import threading
import time
from types import SimpleNamespace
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


@pytest.fixture
def livox() -> Iterator[Any]:
    from dimos.packages.sim2.modules.livox.module import LivoxSim

    sensor = LivoxSim(instance_name="left/livox", **ANY_STAMP)
    yield sensor
    sensor.stop()


@pytest.mark.self_hosted  # the Mid-360 scan pattern is Git LFS data
@pytest.mark.parametrize(("stamp_tolerance", "sent"), [(0.5, 0), (2.0, TICKS - 1)])
def test_a_livox_cloud_cast_slower_than_its_stamp_tolerance_is_dropped_and_warned_once(
    stamp_tolerance: float, sent: int, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.packages.sim2.modules.livox.module import LivoxSim
    from dimos.packages.sim2.protocols import sim as sim_protocol

    livox = LivoxSim(instance_name="left/livox", stamp_tolerance=stamp_tolerance)
    warned: list[str] = []
    monkeypatch.setattr(sim_protocol.logger, "warning", warned.append)
    world_clock = _World()
    # Wall time is the world's own time, which a cast takes a second of.
    monkeypatch.setattr(
        sim_protocol,
        "time",
        SimpleNamespace(time=lambda: world_clock.time, monotonic=lambda: world_clock.time),
    )
    try:
        run = _run(livox, "_scan", "lidar", monkeypatch, world=world_clock)
    finally:
        livox.stop()
    assert len(run["published"]) == sent
    assert len(warned) == (1 if sent == 0 else 0)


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


@pytest.fixture
def l1(monkeypatch: pytest.MonkeyPatch) -> Iterator[Any]:
    from dimos.packages.sim2.modules.l1.module import SimL1

    sensor = SimL1(instance_name="left/l1", stamp_tolerance=math.inf)
    monkeypatch.setattr(sensor, "_rider_odometry", lambda rider: ("left/odom", np.eye(4)))
    yield sensor
    sensor.stop()


@pytest.mark.self_hosted  # the Mid-360 scan pattern is Git LFS data
def test_a_livox_cloud_is_stamped_with_the_world_it_was_cast_in(
    livox: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = _run(livox, "_scan", "lidar", monkeypatch)
    # The first tick opens the view, and each after it casts.
    cast_at = [1.0 + tick for tick in range(TICKS - 1)]
    assert [cloud.ts for cloud in run["published"]] == cast_at


def test_a_livox_imu_is_read_at_the_frame_it_is_labelled_with(
    livox: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = _run(livox, "_read_imu", "imu", monkeypatch)
    assert set(run["view"].imu_frames) == {livox.imu_frame_id}
    assert {reading.frame_id for reading in run["published"]} == {livox.imu_frame_id}


def test_an_l1_does_not_map_the_body_it_is_mounted_on(
    l1: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.packages.sim2.modules.l1.module import SimL1

    run = _run(l1, "_map", "lidar", monkeypatch)
    assert run["view"].mounted_at == [l1.frame_id]
    # The first tick opens the view, and each after it casts, stamped with the world it was cast in.
    assert [cloud.ts for cloud in run["published"]] == [1.0 + tick for tick in range(TICKS - 1)]

    # In a world far off wall time, with the default stamp tolerance, it sends nothing.
    strict = SimL1(instance_name="left/l1")
    monkeypatch.setattr(strict, "_rider_odometry", lambda rider: ("left/odom", np.eye(4)))
    try:
        assert _run(strict, "_map", "lidar", monkeypatch)["published"] == []
    finally:
        strict.stop()


@pytest.mark.parametrize(
    ("sensor", "loop", "stream"),
    [
        ("l1", "_map", "lidar"),
        # the Mid-360 scan pattern is Git LFS data
        pytest.param("livox", "_scan", "lidar", marks=pytest.mark.self_hosted),
        ("livox", "_read_imu", "imu"),
    ],
)
def test_a_sensor_slow_to_open_still_stamps_each_reading_with_its_own_tick(
    sensor: str,
    loop: str,
    stream: str,
    request: pytest.FixtureRequest,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    run = _run(request.getfixturevalue(sensor), loop, stream, monkeypatch, opening=10.0)
    stamps = [reading.ts for reading in run["published"]]
    # One reading per tick after the one spent opening, each stamped with its tick's time.
    assert stamps == run["ticked"][1:]


class _Clock(_World):
    """A world whose ticks come at their rate on its own clock, each loop's interleaved with the others'."""

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        for tick in range(int(SECONDS * rate_hz)):
            # Another loop runs between any two of this one's ticks.
            await asyncio.sleep(0)
            self.time = 1.0 + tick / rate_hz
            yield self.time


SECONDS = 1.0


@pytest.mark.self_hosted  # the Mid-360 scan pattern is Git LFS data
def test_a_livox_opens_one_view_for_its_lidar_and_imu_and_reads_both_at_their_rates(
    livox: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    world = _Clock()
    opened: list[_View] = []
    published: dict[str, list[float]] = {"lidar": [], "imu": []}
    livox._world = world

    def open_view(*_mount: Any) -> _View:
        opened.append(_View(world))
        return opened[-1]

    monkeypatch.setattr(livox, "open_view", open_view)
    for stream, stamps in published.items():
        monkeypatch.setattr(getattr(livox, stream), "publish", lambda m, s=stamps: s.append(m.ts))

    async def both() -> None:
        await asyncio.gather(livox._scan(), livox._read_imu())

    asyncio.run(both())
    assert len(opened) == 1
    # Both loops' first tick is spent opening it, and each reads every tick after.
    for stamps, rate in (
        (published["lidar"], livox.config.rate_hz),
        (published["imu"], livox.config.imu_rate_hz),
    ):
        assert stamps == pytest.approx(
            [1.0 + tick / rate for tick in range(1, int(SECONDS * rate))]
        )


@pytest.mark.self_hosted  # the Mid-360 scan pattern is Git LFS data
def test_a_livox_in_its_housing_sees_past_it_and_its_lidar_and_imu_share_one_real_view(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.packages.sim2.modules.livox.module import LivoxSim

    livox = LivoxSim(instance_name=f"{LIDAR_MOUNT}/livox", attached_to="lidar", **ANY_STAMP)
    opened: list[Any] = []
    clouds: list[Any] = []
    readings: list[Any] = []
    try:
        _toy_world(livox, LIDAR_MOUNT, monkeypatch)
        open_view = livox.open_view

        def counted_open(*mount: Any) -> Any:
            opened.append(open_view(*mount))
            return opened[-1]

        monkeypatch.setattr(livox, "open_view", counted_open)
        monkeypatch.setattr(livox.lidar, "publish", clouds.append)
        monkeypatch.setattr(livox.imu, "publish", readings.append)

        async def both() -> None:
            await asyncio.gather(livox._scan(), livox._read_imu())

        asyncio.run(both())
    finally:
        livox.stop()
    assert len(opened) == 1
    assert clouds and all(len(cloud.as_numpy()[0]) > 0 for cloud in clouds)
    # The dog stands still, so its IMU reads gravity alone.
    assert readings and all(
        np.linalg.norm(r.linear_acceleration.to_numpy()) == pytest.approx(9.81, abs=0.01)
        for r in readings
    )


SPOT_XY, SPOT_YAW = (2.0, 1.0), np.pi / 2
# The scene's frame the dog mounts on, and so the dog's namespace.
DOG = "scene/dog"
# The dog's frames a sensor mounts on (its raw USD names them by prim path), each the namespace of what mounts there.
LIDAR_MOUNT = f"{DOG}/toy/Geometry/base/head/lidar"
L1_MOUNT = f"{DOG}/toy/Geometry/base/l1"
L1_UP_MOUNT = f"{DOG}/toy/Geometry/base/l1_up"


def _providing_hardware_files(sensor: Any) -> str:
    """Wire ``sensor``'s hardware_file streams to the topics a blueprint gives them and answer on them; its namespace."""
    from dimos.core.transport_factory import make_transport
    from dimos.msgs.files.File import File
    from dimos.msgs.std_msgs.String import String
    from dimos.packages.sim2.protocols.hardware_file_client import hardware_file_topics

    namespace: str = sensor.namespace
    request_topic, response_topic = hardware_file_topics(namespace)
    sensor.hardware_file_request.transport = make_transport(request_topic, String)
    sensor.hardware_file_response.transport = make_transport(response_topic, File)
    sensor.provide_hardware_files()
    return namespace


def _toy_world(sensor: Any, mount: str, monkeypatch: pytest.MonkeyPatch) -> Any:
    """A real MuJoCo view of the toy dog standing in a scene, with ``sensor`` grafted on at ``mount``."""
    from pathlib import Path

    from dimos.packages.sim2.protocols.scene import layer_file
    from dimos.packages.sim2.protocols.sim import (
        ODOM_FRAME,
        ROBOT,
        WorldMirror,
        WorldWriter,
        compose_usds,
        fetched_usd,
    )
    from dimos.packages.sim2.tests.toy import TOY
    from dimos.robot.assets.model import UsdModel
    from dimos.utils.usd_utils.layers import usd_under_namespace

    scene = Path(__file__).parents[1] / "modules" / "view_sensor" / "assets" / "scene.usda"
    room = scene.read_text().replace(
        'def Scope "Geometry"',
        f'def Xform "dog" {{\ndouble3 xformOp:translate = ({SPOT_XY[0]}, {SPOT_XY[1]}, 0)\n'
        f"double3 xformOp:rotateXYZ = (0, 0, {np.degrees(SPOT_YAW)})\n"
        'uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]\n}\n'
        'def Scope "Geometry"',
        1,
    )
    # Its lidar, l1 (upside down) and l1_up sites are plain prims of its USD.
    dog = UsdModel.from_file(TOY)
    world_usd = compose_usds(
        [
            (room, None),
            (usd_under_namespace(dog.usd, DOG), DOG),
            # The sensor's own files come over its hardware_file streams, as in a running blueprint.
            (fetched_usd(_providing_hardware_files(sensor)), mount),
        ]
    ).usd
    writer, mirror = WorldWriter(), WorldMirror()
    writer.start_ns = 0
    writer.add("world")
    writer.add(DOG, **{ROBOT: True, ODOM_FRAME: f"{DOG}/odom"})
    still = [0.0] * 6
    writer.body_state(
        DOG, [*SPOT_XY, 0.3, 0, 0, np.sin(SPOT_YAW / 2), np.cos(SPOT_YAW / 2)], still, still
    )
    mirror.apply(writer.end_frame(1.0))

    async def ticks(rate_hz: float) -> AsyncIterator[float]:
        for _ in range(TICKS):
            yield mirror.time

    monkeypatch.setattr(mirror, "ticks", ticks)
    sensor._world = mirror
    sensor.world_layer = lambda _world: layer_file(world_usd, "toy-world")
    return mirror


def test_an_l1_maps_in_the_odometry_of_the_robot_it_rides(monkeypatch: pytest.MonkeyPatch) -> None:
    from dimos.packages.sim2.modules.l1.module import SimL1

    clouds = {}
    for mount, attached_to in ((L1_MOUNT, "l1"), (L1_UP_MOUNT, "l1_up")):
        l1 = SimL1(instance_name=f"{mount}/l1", attached_to=attached_to, stamp_tolerance=math.inf)
        published: list[Any] = []
        try:
            _toy_world(l1, mount, monkeypatch)
            monkeypatch.setattr(l1.lidar, "publish", published.append)
            asyncio.run(l1._map())
        finally:
            l1.stop()
        clouds[attached_to] = published[-1]
    cell = l1.config.cell
    points, _ = clouds["l1"].as_numpy()
    floor = points[points[:, 2] < cell]
    assert clouds["l1"].frame_id == f"{DOG}/odom"
    assert len(floor) > 0 and np.abs(floor[:, 2]).max() <= cell
    assert np.abs(floor[:, :2].mean(axis=0)).max() < 0.5, (
        "the floor is mapped around the odom origin"
    )
    # Looking up, it maps none of the robot: the head sits 0.3 m ahead of and 0.5 m up from the odom origin.
    points, _ = clouds["l1_up"].as_numpy()
    near_the_head = np.linalg.norm(points - np.array([0.3, 0.0, 0.5]), axis=1) < 2 * cell
    assert len(points) > 0 and not near_the_head.any(), "the L1 mapped the dog's own head"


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
