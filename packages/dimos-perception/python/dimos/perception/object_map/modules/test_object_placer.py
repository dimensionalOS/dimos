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

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.perception.detection.detectors.base import Detector
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.object_map.modules.object_placer import ObjectPlacer
from dimos.protocol.tf.tf import MultiTBuffer


class FakeDetector(Detector):
    """Always sees a chair and a person."""

    def process_image(self, image):
        detections = [
            Detection2DBBox(
                bbox=(270.0, 190.0, 370.0, 290.0),
                track_id=-1,
                class_id=0,
                confidence=0.9,
                name=name,
                ts=image.ts,
                image=image,
            )
            for name in ("chair", "person")
        ]
        return ImageDetections2D(image=image, detections=detections)


@pytest.fixture
def placer():
    module = ObjectPlacer(detector=FakeDetector)
    module._camera_info = CameraInfo(
        width=640, height=480, K=[500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
    )
    yield module
    module.stop()


@pytest.fixture
def publish(placer, mocker):
    """Starts the placer with the camera 1 m up, facing x."""
    streams = (placer.lidar, placer.color_image, placer.camera_info, placer.pgo_keyframes)
    for stream in streams:
        mocker.patch.object(stream, "subscribe", return_value=lambda: None)
    poses = MultiTBuffer()
    mocker.patch.object(ObjectPlacer, "tfbuffer", poses)
    placer.start()
    for ts in (9.9, 10.0, 10.1, 15.0):
        poses.receive_transform(
            Transform(
                translation=Vector3(0.0, 0.0, 1.0),
                rotation=Quaternion(-0.5, 0.5, -0.5, 0.5),
                frame_id="world",
                child_frame_id="camera_optical",
                ts=ts,
            )
        )
    return mocker.patch.object(placer.placed_objects, "publish")


def photo(ts):
    return Image(np.zeros((480, 640, 3), dtype=np.uint8), ts=ts)


def chair_scan(ts, x=3.0):
    """A chair standing on a floor."""
    offsets = np.linspace(-0.1, 0.1, 5)
    chair = [(x, y, 1.0 + z) for y in offsets for z in offsets]
    return PointCloud2.from_numpy(np.array([*chair, (x, 0.0, 0.0)]), frame_id="world", timestamp=ts)


def published(publish):
    return publish.call_args.args[0].to_json()


async def test_chair_is_placed_right_away(placer, publish):
    placer._on_lidar(chair_scan(10.0))

    await placer.handle_color_image(photo(10.0))
    assert published(publish) == []
    await placer.handle_color_image(photo(10.1))

    [placed] = published(publish)
    assert placed["label"] == "chair id=0"
    assert placed["position"] == pytest.approx({"x": 3.0, "y": 0.0, "z": 1.0}, abs=0.05)


async def test_chair_is_placed_once_lidar_reaches_it(placer, publish):
    placer._on_lidar(chair_scan(10.0, x=-5.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))
    assert published(publish) == []

    placer._on_lidar(chair_scan(12.0))

    assert [placed["label"] for placed in published(publish)] == ["chair id=0"]


async def test_stops_retrying_after_four_seconds(placer, publish):
    placer._on_lidar(chair_scan(10.0, x=-5.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))
    placer._on_lidar(chair_scan(14.5, x=-5.0))

    placer._on_lidar(chair_scan(15.0))

    assert published(publish) == []


async def test_chair_follows_loop_closure(placer, publish):
    placer._on_keyframes(PoseArray(Header(9.0, "world"), [Pose(0.0, 0.0, 0.0)]))
    placer._on_lidar(chair_scan(10.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    placer._on_lidar(chair_scan(11.0))
    placer._on_keyframes(
        PoseArray(Header(11.0, "world"), [Pose(0.0, 0.5, 0.0), Pose(4.0, 0.0, 0.0)])
    )

    [placed] = published(publish)
    assert placed["position"] == pytest.approx({"x": 3.0, "y": 0.5, "z": 1.0}, abs=0.05)


async def test_uses_the_camera_that_is_running(placer, publish):
    await placer.handle_camera_info(
        CameraInfo(width=320, height=240, K=[250.0, 0.0, 160.0, 0.0, 250.0, 120.0, 0.0, 0.0, 1.0])
    )
    placer._on_lidar(chair_scan(10.0))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    assert published(publish) == []


def empty_scan(ts):
    return PointCloud2.from_numpy(np.empty((0, 3)), frame_id="world", timestamp=ts)


async def test_old_lidar_places_nothing(placer, publish):
    placer._on_lidar(chair_scan(1.0))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    assert published(publish) == []


async def test_expired_lidar_places_nothing(placer, publish):
    placer._on_lidar(chair_scan(1.0))
    placer._on_lidar(empty_scan(8.9))
    placer._on_lidar(empty_scan(9.5))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    assert published(publish) == []


async def test_old_photos_are_dropped_without_lidar(placer, publish):
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(15.0))

    assert [sighting.ts for sighting in placer._waiting] == [15.0]


async def test_looped_replay_starts_over(placer, publish):
    placer._on_lidar(chair_scan(15.0, x=-5.0))
    for ts in (9.8, 9.9, 10.0):
        placer._on_lidar(chair_scan(ts))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    assert [placed["label"] for placed in published(publish)] == ["chair id=0"]


async def test_looped_replay_clears_the_old_map(placer, publish):
    placer._on_lidar(chair_scan(15.0))
    await placer.handle_color_image(photo(15.0))
    await placer.handle_color_image(photo(15.1))
    assert len(published(publish)) == 1

    for ts in (9.8, 9.9, 10.0):
        placer._on_lidar(empty_scan(ts))

    assert published(publish) == []


async def test_loop_is_noticed_after_an_empty_scan(placer, publish):
    placer._on_lidar(chair_scan(5.0))
    await placer.handle_color_image(photo(9.9))
    placer._on_lidar(chair_scan(10.0))
    await placer.handle_color_image(photo(10.0))
    assert len(published(publish)) == 1
    placer._on_lidar(empty_scan(19.0))

    for ts in (9.8, 9.9, 10.0):
        placer._on_lidar(empty_scan(ts))

    assert published(publish) == []


async def test_slow_detector_does_not_use_newer_lidar(placer, publish):
    placer._on_lidar(chair_scan(15.0))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    assert published(publish) == []


async def test_photo_from_before_the_loop_is_dropped(placer, publish):
    await placer.handle_color_image(photo(15.0))

    placer._on_lidar(chair_scan(10.0))

    assert placer._waiting == []


async def test_one_wrong_time_keeps_the_map(placer, publish):
    placer._on_lidar(chair_scan(10.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    for wrong, right in ((1.0, 11.0), (1.0, 12.0), (1.0, 13.0)):
        placer._on_lidar(chair_scan(wrong))
        placer._on_lidar(chair_scan(right))

    assert [placed["label"] for placed in published(publish)] == ["chair id=0"]


async def test_chair_moves_off_the_wall_behind_it(placer, publish):
    placer._on_lidar(chair_scan(10.0, x=4.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    placer._on_lidar(chair_scan(11.5))

    [placed] = published(publish)
    assert placed["position"]["x"] == pytest.approx(3.0, abs=0.05)


async def test_person_in_front_does_not_move_the_chair(placer, publish):
    placer._on_lidar(chair_scan(10.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    placer._on_lidar(chair_scan(12.5, x=1.5))

    [placed] = published(publish)
    assert placed["position"]["x"] == pytest.approx(3.0, abs=0.05)


def test_listens_to_lidar_and_map_corrections(placer, publish):
    placer.lidar.subscribe.assert_called_once_with(placer._on_lidar)
    placer.pgo_keyframes.subscribe.assert_called_once_with(placer._on_keyframes)


async def test_new_objects_use_the_corrected_map(placer, publish):
    placer._on_lidar(chair_scan(10.0))
    placer._on_keyframes(PoseArray(Header(10.0, "world"), [Pose(0.0, 0.0, 0.0)]))
    placer._on_lidar(chair_scan(12.0))
    placer._on_keyframes(
        PoseArray(Header(12.0, "world"), [Pose(0.0, 0.5, 0.0), Pose(9.0, 0.0, 0.0)])
    )

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    [placed] = published(publish)
    assert placed["position"]["y"] == pytest.approx(0.5, abs=0.05)


async def test_map_corrections_work_after_a_loop(placer, publish):
    # The mapper's times keep counting up.
    placer._on_lidar(chair_scan(10.0))
    placer._on_keyframes(PoseArray(Header(60.0, "world"), [Pose(0.0, 0.0, 0.0)]))
    placer._on_lidar(chair_scan(14.5))
    placer._on_keyframes(
        PoseArray(Header(64.5, "world"), [Pose(0.0, 0.0, 0.0), Pose(4.0, 0.0, 0.0)])
    )
    placer._on_lidar(chair_scan(15.0))
    await placer.handle_color_image(photo(15.0))
    await placer.handle_color_image(photo(15.1))

    placer._on_lidar(chair_scan(16.0))
    corrected = [Pose(0.0, 0.0, 0.0), Pose(4.0, 0.5, 0.0), Pose(8.0, 0.0, 0.0)]
    placer._on_keyframes(PoseArray(Header(66.0, "world"), corrected))

    [placed] = published(publish)
    assert placed["position"]["y"] == pytest.approx(0.5, abs=0.05)


async def test_keyframes_between_rebuilds_keep_their_time(placer, publish):
    placer._on_lidar(chair_scan(9.5))
    placer._on_keyframes(PoseArray(Header(60.0, "world"), [Pose(0.0, 0.0, 0.0)]))
    placer._on_lidar(chair_scan(10.0))
    placer._on_lidar(chair_scan(10.4))
    placer._on_keyframes(
        PoseArray(Header(60.9, "world"), [Pose(0.0, 0.0, 0.0), Pose(4.0, 0.0, 0.0)])
    )
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    corrected = [Pose(0.0, 0.5, 0.0), Pose(4.0, 0.0, 0.0), Pose(8.0, 0.0, 0.0)]
    placer._on_keyframes(PoseArray(Header(61.5, "world"), corrected))

    [placed] = published(publish)
    assert placed["position"]["y"] == pytest.approx(0.5, abs=0.05)


async def test_late_scan_keeps_waiting_photos(placer, publish):
    placer._on_lidar(chair_scan(13.0, x=-5.0))
    await placer.handle_color_image(photo(15.0))
    await placer.handle_color_image(photo(15.1))

    placer._on_lidar(chair_scan(10.9, x=-5.0))
    placer._on_lidar(chair_scan(15.5))

    assert len(published(publish)) == 1


async def test_loop_forgets_old_corrections(placer, publish):
    placer._on_lidar(chair_scan(20.0))
    placer._on_keyframes(PoseArray(Header(20.0, "world"), [Pose(0.0, 0.0, 0.0)]))
    placer._on_keyframes(
        PoseArray(Header(21.0, "world"), [Pose(0.0, 0.5, 0.0), Pose(4.0, 0.0, 0.0)])
    )
    for ts in (9.8, 9.9, 10.0):
        placer._on_lidar(chair_scan(ts))

    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    [placed] = published(publish)
    assert placed["position"]["y"] == pytest.approx(0.0, abs=0.05)


async def test_moved_chair_joins_before_new_photos_are_added(placer, publish):
    placer._on_lidar(chair_scan(6.0))
    await placer.handle_color_image(photo(9.9))
    await placer.handle_color_image(photo(9.95))
    placer._on_lidar(chair_scan(14.5, x=3.7))
    await placer.handle_color_image(photo(15.0))
    # This photo has to wait for lidar.
    placer._cloud = None
    await placer.handle_color_image(photo(15.1))

    placer._on_lidar(chair_scan(15.2, x=3.4))

    assert len(published(publish)) == 1


@pytest.mark.parametrize(("simulation", "pose_time"), [("", 9.86), ("mujoco", 9.96)])
async def test_uses_the_camera_pose_from_before_the_delay(
    placer, publish, mocker, simulation, pose_time
):
    mocker.patch.object(placer.config.g, "simulation", simulation)
    lookup = mocker.patch.object(placer.tfbuffer, "get", return_value=None)

    await placer.handle_color_image(photo(10.0))

    assert lookup.call_args.args[2] == pytest.approx(pose_time)


async def test_photos_wait_for_the_camera_info(placer, publish):
    camera_info, placer._camera_info = placer._camera_info, None
    placer._on_lidar(chair_scan(10.0))
    await placer.handle_color_image(photo(10.0))
    await placer.handle_color_image(photo(10.1))

    await placer.handle_camera_info(camera_info)

    assert [placed["label"] for placed in published(publish)] == ["chair id=0"]
