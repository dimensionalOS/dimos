# Copyright 2026-2027 Dimensional Inc.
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

"""Following a person with a tracker that always sees them in the center of the picture."""

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from typing import Any, NamedTuple, cast

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex.disposable import Disposable

pytest.importorskip("dimos.registry.models", reason="dimos-models is not installed")

from dimos.agents.skills.person_follow import PersonFollowSkillContainer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.core.transport import ZenohTransport
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.porcelain.dimos import Dimos
from dimos.utils.testing.waiting import wait_until


class SwitchingCamera(Module):
    """Has one camera in the simulation and another one outside, like the Go2."""

    color_image: Out[Image]
    camera_info: Out[CameraInfo]

    @rpc
    def publish_image(self) -> None:
        width, height = self._size()
        self.color_image.publish(Image.from_numpy(np.zeros((height, width, 3), dtype=np.uint8)))

    @rpc
    def publish_camera_info(self) -> None:
        width, height = self._size()
        self.camera_info.publish(CameraInfo.from_fov(fov_deg=60, width=width, height=height))

    def _size(self) -> tuple[int, int]:
        return (640, 360) if self.config.g.simulation else (1280, 720)


class Base(Module):
    """Keeps the commands, like a robot that obeys them."""

    cmd_vel: In[Twist]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._twists: list[Twist] = []

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.cmd_vel.subscribe(self._twists.append)))

    @rpc
    def twists(self) -> list[Twist]:
        return list(self._twists)


class CenterTracker:
    def init_track(self, image: Image, **_: Any) -> ImageDetections2D[Detection2DBBox]:
        return self.process_image(image)

    def process_image(self, image: Image) -> ImageDetections2D[Detection2DBBox]:
        center = image.width / 2
        person = Detection2DBBox(
            bbox=(center - 50, 50, center + 50, 250),
            track_id=1,
            class_id=0,
            confidence=1.0,
            name="person",
            ts=image.ts,
            image=image,
        )
        return ImageDetections2D(image, [person])

    def stop(self) -> None:
        pass


class FollowWithoutModels(PersonFollowSkillContainer):
    _max_image_age = 0.5

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._tracker = CenterTracker()  # type: ignore[assignment]
        self._updates: list[str] = []

    @rpc
    def has(self, name: str) -> bool:
        return getattr(self, f"_latest_{name}") is not None

    def tool_update(self, name: str, message: str) -> None:
        self._updates.append(message)
        super().tool_update(name, message)

    @rpc
    def updates(self) -> list[str]:
        return list(self._updates)


class FollowModules(NamedTuple):
    camera: SwitchingCamera
    skill: FollowWithoutModels
    base: Base


@pytest.fixture
def modules() -> Iterator[FollowModules]:
    # The blueprint is made while the simulation is off. Dimos applies its settings in run().
    blueprint = autoconnect(
        SwitchingCamera.blueprint(), FollowWithoutModels.blueprint(), Base.blueprint()
    )
    app = Dimos(simulation="mujoco", viewer="none", n_workers=1)
    try:
        app.run(blueprint)
        yield FollowModules(
            cast("SwitchingCamera", app.SwitchingCamera),
            cast("FollowWithoutModels", app.FollowWithoutModels),
            cast("Base", app.Base),
        )
    finally:
        app.stop()


def test_a_centered_person_needs_no_turn_in_the_simulation(modules: FollowModules) -> None:
    camera, skill, base = modules
    wait_until(lambda: camera.publish_image() or skill.has("image"), timeout=5.0)

    without = skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    assert without == "No camera calibration available to follow a person."

    _follow_until_the_robot_drives(modules)
    twist = next(command for command in base.twists() if command.linear.x > 0.0)

    assert twist.angular.z == pytest.approx(0.0)


def _follow_until_the_robot_drives(modules: FollowModules) -> None:
    camera, skill, base = modules
    wait_until(lambda: camera.publish_image() or skill.has("image"), timeout=5.0)
    wait_until(lambda: camera.publish_camera_info() or skill.has("camera_info"), timeout=5.0)
    done, first_frame = Event(), Event()

    def feed_camera() -> None:
        while not done.is_set():
            camera.publish_image()
            first_frame.set()
            done.wait(0.05)

    with ThreadPoolExecutor(max_workers=1) as pool:
        feeding = pool.submit(feed_camera)
        try:
            assert first_frame.wait(timeout=5.0)
            assert "Starting to follow" in skill.follow_person(
                "person", initial_bbox=[270, 50, 370, 250]
            )
            wait_until(lambda: any(twist.linear.x > 0.0 for twist in base.twists()), timeout=5.0)
        finally:
            done.set()
        feeding.result()


def test_a_frozen_camera_stops_the_follow(modules: FollowModules) -> None:
    """Images stop when the worker of the camera module dies. The tracker still
    finds the person in the last image, so the last twist would go out forever."""

    _, skill, base = modules
    _follow_until_the_robot_drives(modules)

    wait_until(lambda: len(skill.updates()) > 0, timeout=5.0, interval=0.05)
    assert skill.updates() == [
        "Person follow stopped for 'person'. Reason: the camera stopped sending images."
    ]
    wait_until(lambda: base.twists()[-1].is_zero(), timeout=5.0, interval=0.05)


@pytest.fixture
def ready_skill(mocker: MockerFixture) -> Iterator[FollowWithoutModels]:
    skill = FollowWithoutModels()
    mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    mocker.patch("dimos.agents.skills.person_follow.time").monotonic.return_value = 0.0
    mocker.patch.object(skill, "_transforms", create=True)
    skill._on_camera_info(CameraInfo.from_fov(fov_deg=60, width=640, height=360))
    skill._on_color_image(Image.from_numpy(np.zeros((360, 640, 3), dtype=np.uint8)))
    try:
        yield skill
    finally:
        skill.stop()


@pytest.mark.parametrize("stage", ["start_tool", "init_track"])
def test_stop_during_startup_cancels_the_follow(
    ready_skill: FollowWithoutModels, mocker: MockerFixture, stage: str
) -> None:
    opening, resume = Event(), Event()
    target = ready_skill if stage == "start_tool" else ready_skill._tracker
    original = getattr(target, stage)

    def pause(*args: Any, **kwargs: Any) -> Any:
        result = original(*args, **kwargs)
        opening.set()
        assert resume.wait(timeout=5.0)
        return result

    mocker.patch.object(target, stage, side_effect=pause)
    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(ready_skill.follow_person, "person", initial_bbox=[270, 50, 370, 250])
        try:
            assert opening.wait(timeout=5.0)
            assert ready_skill.stop_following() == "Stopped following."
        finally:
            resume.set()
        assert "cancelled" in result.result(timeout=5.0)
    assert ready_skill._thread is None
    assert "follow_person" not in ready_skill._tools


def test_cancelled_detection_leaves_the_new_follow_tool_open(
    ready_skill: FollowWithoutModels, mocker: MockerFixture
) -> None:
    detecting = {"first": Event(), "second": Event()}
    resume = {"first": Event(), "second": Event()}

    def detect(model: Any, image: Image, query: str) -> tuple[int, int, int, int]:
        detecting[query].set()
        assert resume[query].wait(timeout=10.0)
        return (270, 50, 370, 250)

    mocker.patch("dimos.agents.skills.person_follow.get_object_bbox_from_image", side_effect=detect)
    with ThreadPoolExecutor(max_workers=2) as pool:
        try:
            first = pool.submit(ready_skill.follow_person, "first")
            assert detecting["first"].wait(timeout=5.0)
            second = pool.submit(ready_skill.follow_person, "second")
            assert detecting["second"].wait(timeout=5.0)
            resume["first"].set()
            assert "cancelled" in first.result(timeout=5.0)
            assert "follow_person" in ready_skill._tools
        finally:
            resume["first"].set()
            resume["second"].set()
        assert "Starting to follow" in second.result(timeout=5.0)
    assert "follow_person" in ready_skill._tools
    ready_skill.stop_following()
    assert "follow_person" not in ready_skill._tools


def test_stopping_an_idle_follow_leaves_other_motion_alone(
    ready_skill: FollowWithoutModels, mocker: MockerFixture
) -> None:
    driving = Event()
    commands: list[Twist] = []

    def publish(command: Twist, **kwargs: Any) -> None:
        assert "follow_person" in ready_skill._tools
        commands.append(command)
        driving.set()

    mocker.patch.object(ready_skill.cmd_vel, "publish", side_effect=publish)
    ready_skill.stop_following()
    assert not commands
    ready_skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    assert driving.wait(timeout=5.0)
    ready_skill.stop_following()
    assert commands[-1].is_zero()
    assert "follow_person" not in ready_skill._tools
    ready_skill.stop_following()
    assert sum(command.is_zero() for command in commands) == 1


@pytest.mark.parametrize("raises", [True, False], ids=["first_put_fails", "first_put_dropped"])
def test_follow_repeats_a_dropped_zero_before_releasing_movement(
    ready_skill: FollowWithoutModels,
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
    raises: bool,
) -> None:
    pool = mocker.Mock()
    session = pool.acquire.return_value
    driving, sending, resume = Event(), Event(), Event()
    received: list[Twist] = []

    def put(data: bytes) -> None:
        twist = Twist.lcm_decode(data)
        if twist.is_zero() and not sending.is_set():
            sending.set()
            assert resume.wait(timeout=5.0)
            if raises:
                raise OSError("transient failure")
            return
        assert "follow_person" in ready_skill._tools
        received.append(twist)
        driving.set()

    session.declare_publisher.return_value.put.side_effect = put
    ready_skill.cmd_vel.transport = ZenohTransport("cmd_vel", Twist, session_pool=pool)
    ready_skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    assert driving.wait(timeout=5.0)
    try:
        ready_skill._stop_following("stop")
        assert sending.wait(timeout=5.0)
        assert ready_skill._lock.acquire(timeout=1.0)
        ready_skill._lock.release()
        with monkeypatch.context() as patch:
            patch.setattr("dimos.agents.skills.person_follow.DEFAULT_THREAD_JOIN_TIMEOUT", 0)
            assert "pending" in ready_skill.stop_following()
            assert "still stopping" in ready_skill.follow_person("replacement")
            ready_skill._tools["follow_person"].rebind_acquire_token.assert_called_once()
    finally:
        resume.set()
    ready_skill.stop_following()
    ready_skill.stop_following()
    assert received[-1].is_zero()
    assert sum(twist.is_zero() for twist in received) == 1
    session.put.assert_not_called()


@pytest.mark.parametrize("use_zenoh", [False, True], ids=["raising_transport", "zenoh"])
def test_a_failed_stop_can_be_retried_and_releases_the_tool(
    ready_skill: FollowWithoutModels, mocker: MockerFixture, use_zenoh: bool
) -> None:
    driving = Event()
    received: list[Twist] = []
    offline = True
    drop_next = use_zenoh

    def publish(command: Twist, **kwargs: Any) -> None:
        nonlocal drop_next
        if command.is_zero() and offline:
            raise OSError("velocity transport is offline")
        if command.is_zero() and drop_next:
            drop_next = False
            return
        received.append(command)
        driving.set()

    if use_zenoh:
        pool = mocker.Mock()
        session = pool.acquire.return_value
        publisher = session.declare_publisher.return_value
        publisher.put.side_effect = lambda data: publish(Twist.lcm_decode(data))
        ready_skill.cmd_vel.transport = ZenohTransport("cmd_vel", Twist, session_pool=pool)
    else:
        mocker.patch.object(ready_skill.cmd_vel, "publish", side_effect=publish)

    ready_skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    assert driving.wait(timeout=5.0)
    with pytest.raises(OSError, match="offline"):
        ready_skill.stop_following()
    assert not received[-1].is_zero()
    stream = ready_skill._tools["follow_person"]
    stream.stop.assert_not_called()
    assert "Retry stop_following" in ready_skill.follow_person("replacement")
    stream.stop.assert_not_called()

    offline = False
    result = ready_skill.stop_following()
    stream.stop.assert_called_once_with()
    assert "follow_person" not in ready_skill._tools
    if use_zenoh:
        assert "does not confirm delivery" in result
    else:
        assert result == "Stopped following."
    assert received[-1].is_zero()
    ready_skill.stop_following()
    assert sum(command.is_zero() for command in received) == 1


@pytest.mark.parametrize(
    "camera_live, reason",
    [(False, "the camera stopped sending images"), (True, "the tracker fell behind the camera")],
    ids=["frozen_camera", "newer_images"],
)
def test_a_blocked_tracker_stops_before_it_returns_and_cannot_resume_driving(
    camera_live: bool, reason: str, mocker: MockerFixture
) -> None:
    skill = FollowWithoutModels()
    image = Image.from_numpy(np.zeros((360, 640, 3), dtype=np.uint8))
    blocked, resume, stopped = Event(), Event(), Event()
    commands: list[Twist] = []
    tracker = CenterTracker()

    def track(frame: Image) -> ImageDetections2D[Detection2DBBox]:
        if commands:
            blocked.set()
            assert resume.wait(timeout=10.0)
        return tracker.process_image(frame)

    def record(twist: Twist) -> None:
        commands.append(twist)
        if twist.is_zero():
            stopped.set()

    # Observe the publishes synchronously, without a separate worker's transport delay.
    mocker.patch("dimos.agents.mcp.tool_stream.ToolStream")
    # Keep the first frame fresh until the tracker is blocked, even on a busy runner.
    clock = mocker.patch("dimos.agents.skills.person_follow.time")
    clock.monotonic.return_value = 0.0
    mocker.patch.object(skill, "_transforms", create=True)
    mocker.patch.object(skill._tracker, "process_image", side_effect=track)
    skill.register_disposable(Disposable(skill.cmd_vel.subscribe(record)))
    try:
        skill._on_camera_info(CameraInfo.from_fov(fov_deg=60, width=640, height=360))
        skill._on_color_image(image)
        assert "Starting to follow" in skill.follow_person(
            "person", initial_bbox=[270, 50, 370, 250]
        )
        assert blocked.wait(timeout=5.0)

        if camera_live:
            clock.monotonic.return_value = skill._max_image_age / 2
            skill._on_color_image(image)
        clock.monotonic.return_value = skill._max_image_age
        assert stopped.wait(timeout=3.0)
        skill._on_color_image(image)
        resume.set()
        assert skill._thread is not None
        skill._thread.join(timeout=5.0)
        assert not skill._thread.is_alive()
    finally:
        resume.set()
        skill.stop()

    assert len(commands) == 2
    assert not commands[0].is_zero()
    assert commands[1].is_zero()
    assert skill.updates() == [f"Person follow stopped for 'person'. Reason: {reason}."]


@pytest.mark.parametrize("superseded", [False, True])
def test_camera_receipt_precedes_waiting_for_the_tracker_lock(
    ready_skill: FollowWithoutModels, mocker: MockerFixture, superseded: bool
) -> None:
    received = Event()
    clock = mocker.patch("dimos.agents.skills.person_follow.time")

    def timestamp() -> float:
        if received.is_set():
            return 2.0
        received.set()
        return 1.0

    clock.monotonic.side_effect = timestamp
    older, newer = (
        Image.from_numpy(np.zeros((2, 2, 3), dtype=np.uint8)),
        Image.from_numpy(np.ones((2, 2, 3), dtype=np.uint8)),
    )
    with ThreadPoolExecutor(max_workers=1) as pool:
        with ready_skill._lock:
            delivery = pool.submit(ready_skill._on_color_image, older)
            assert received.wait(timeout=2.0)
            if superseded:
                ready_skill._on_color_image(newer)
        delivery.result(timeout=2.0)
    assert ready_skill._latest_image is (newer if superseded else older)
    assert ready_skill._image_received == (2.0 if superseded else 1.0)


def test_a_blocked_velocity_subscriber_does_not_prevent_the_watchdog_stop(
    ready_skill: FollowWithoutModels, monkeypatch: pytest.MonkeyPatch
) -> None:
    blocked, resume, stopped = Event(), Event(), Event()
    received: list[Twist] = []

    def stall(command: Twist) -> None:
        if not command.is_zero():
            blocked.set()
            assert resume.wait(timeout=10.0)

    def record(command: Twist) -> None:
        received.append(command)
        if command.is_zero():
            stopped.set()

    monkeypatch.setattr("dimos.agents.skills.person_follow.DEFAULT_THREAD_JOIN_TIMEOUT", 0.1)
    ready_skill.register_disposable(Disposable(ready_skill.cmd_vel.subscribe(stall)))
    ready_skill.register_disposable(Disposable(ready_skill.cmd_vel.subscribe(record)))
    ready_skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            assert blocked.wait(timeout=5.0)
            pool.submit(ready_skill.stop_following).result(timeout=3.0)
            assert stopped.wait(timeout=3.0)
        finally:
            resume.set()
    assert ready_skill._thread is not None
    ready_skill._thread.join(timeout=5.0)
    assert not ready_skill._thread.is_alive()
    assert all(twist.is_zero() for twist in received)


def test_the_watchdog_can_overtake_a_drive_still_encoding(
    ready_skill: FollowWithoutModels, mocker: MockerFixture
) -> None:
    pool = mocker.Mock()
    put = pool.acquire.return_value.declare_publisher.return_value.put
    ready_skill.cmd_vel.transport = ZenohTransport("cmd_vel", Twist, session_pool=pool)
    encoding, resume = Event(), Event()
    encode = Twist.lcm_encode

    def pause(command: Twist) -> bytes:
        if not command.is_zero():
            encoding.set()
            assert resume.wait(timeout=10.0)
        return encode(command)

    mocker.patch.object(Twist, "lcm_encode", autospec=True, side_effect=pause)
    ready_skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    try:
        assert encoding.wait(timeout=5.0)
        ready_skill._stop_following("stop")
        wait_until(lambda: "follow_person" not in ready_skill._tools, timeout=5.0)
        assert put.call_count == 2
    finally:
        resume.set()
    ready_skill.stop_following()
    assert ready_skill._thread is None
    assert all(Twist.lcm_decode(call.args[0]).is_zero() for call in put.call_args_list)
