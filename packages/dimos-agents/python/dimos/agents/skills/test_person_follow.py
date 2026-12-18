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
from typing import Any

import numpy as np
import pytest

pytest.importorskip("dimos.registry.models", reason="dimos-models is not installed")

from dimos.agents.skills.person_follow import PersonFollowSkillContainer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import Out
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
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._tracker = CenterTracker()  # type: ignore[assignment]

    @rpc
    def has(self, name: str) -> bool:
        return getattr(self, f"_latest_{name}") is not None


@pytest.fixture
def app() -> Iterator[Dimos]:
    # The blueprint is made while the simulation is off. Dimos applies its settings in run().
    blueprint = autoconnect(SwitchingCamera.blueprint(), FollowWithoutModels.blueprint())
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
    assert "Starting to follow" in skill.follow_person("person", initial_bbox=[270, 50, 370, 250])
    twist = app.peek_stream("cmd_vel", timeout=5.0)

    assert twist.angular.z == pytest.approx(0.0)
    assert twist.linear.x > 0.0
