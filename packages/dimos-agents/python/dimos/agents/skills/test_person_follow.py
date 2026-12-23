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

"""Following a person with a tracker that always sees them in the center of the picture."""

from collections.abc import Iterator
import time
from typing import Any

import numpy as np
import pytest
from reactivex.disposable import Disposable

pytest.importorskip("dimos.registry.models", reason="dimos-models is not installed")

from dimos.agents.skills.person_follow import PersonFollowSkillContainer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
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
    inference_s = 0.0

    def init_track(self, image: Image, **_: Any) -> ImageDetections2D[Detection2DBBox]:
        return self.process_image(image)

    def process_image(self, image: Image) -> ImageDetections2D[Detection2DBBox]:
        time.sleep(self.inference_s)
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

    @rpc
    def slow_tracker(self, inference_s: float) -> None:
        self._tracker.inference_s = inference_s  # type: ignore[union-attr]


@pytest.fixture
def app() -> Iterator[Dimos]:
    # The blueprint is made while the simulation is off. Dimos applies its settings in run().
    blueprint = autoconnect(
        SwitchingCamera.blueprint(), FollowWithoutModels.blueprint(), Base.blueprint()
    )
    app = Dimos(simulation="mujoco", viewer="none", n_workers=1)
    try:
        app.run(blueprint)
        yield app
    finally:
        app.stop()


def test_a_centered_person_needs_no_turn_in_the_simulation(app: Dimos) -> None:
    camera, skill = app.SwitchingCamera, app.FollowWithoutModels
    wait_until(lambda: camera.publish_image() or skill.has("image"), timeout=5.0)

    without = skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    assert without == "No camera calibration available to follow a person."

    wait_until(lambda: camera.publish_camera_info() or skill.has("camera_info"), timeout=5.0)
    camera.publish_image()
    assert "Starting to follow" in skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    twist = app.peek_stream("cmd_vel", timeout=5.0)

    assert twist.angular.z == pytest.approx(0.0)
    assert twist.linear.x > 0.0


def _follow_until_the_robot_drives(app: Dimos) -> None:
    camera, skill, base = app.SwitchingCamera, app.FollowWithoutModels, app.Base
    wait_until(lambda: camera.publish_image() or skill.has("image"), timeout=5.0)
    wait_until(lambda: camera.publish_camera_info() or skill.has("camera_info"), timeout=5.0)
    camera.publish_image()
    assert "Starting to follow" in skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    wait_until(
        lambda: camera.publish_image() or any(twist.linear.x > 0.0 for twist in base.twists()),
        timeout=5.0,
        interval=0.05,
    )


def test_a_frozen_camera_stops_the_follow(app: Dimos) -> None:
    """Images stop when the worker of the camera module dies. The tracker still
    finds the person in the last image, so the last twist would go out forever."""

    skill, base = app.FollowWithoutModels, app.Base
    _follow_until_the_robot_drives(app)

    frozen_at = time.monotonic()
    wait_until(lambda: len(skill.updates()) > 0, timeout=5.0, interval=0.05)
    stopped_after = time.monotonic() - frozen_at

    # The polling and the calls to the worker come on top of the limit of 0.5 s.
    assert stopped_after < 1.0
    assert skill.updates() == [
        "Person follow stopped for 'person'. Reason: the camera stopped sending images."
    ]
    wait_until(lambda: base.twists()[-1].is_zero(), timeout=5.0, interval=0.05)


def test_a_slow_tracker_does_not_drive_from_a_camera_that_froze_meanwhile(app: Dimos) -> None:
    """The image is new when the tracker starts on it. The tracker takes longer than
    the limit, and no image arrives in that time. Its result must not move the robot."""

    skill, base = app.FollowWithoutModels, app.Base
    _follow_until_the_robot_drives(app)

    skill.slow_tracker(0.8)
    # The pass that was running with the fast tracker has published by now.
    time.sleep(0.2)
    before_the_slow_pass = len(base.twists())
    wait_until(lambda: len(skill.updates()) > 0, timeout=5.0, interval=0.05)
    wait_until(lambda: len(base.twists()) > before_the_slow_pass, timeout=5.0, interval=0.05)

    assert skill.updates() == [
        "Person follow stopped for 'person'. Reason: the camera stopped sending images."
    ]
    assert all(twist.is_zero() for twist in base.twists()[before_the_slow_pass:])
