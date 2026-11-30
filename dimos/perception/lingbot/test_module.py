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

import cv2
import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.lingbot.module import LingBotDepth
from dimos.perception.lingbot.router import MappingCloudRouter
from dimos.protocol.tf.tf import TF


@pytest.fixture
def module(mocker):
    instance = LingBotDepth(
        calibration_frames=8,
        min_scale_anchors=3,
        max_height_m=3,
        rectified_width=32,
        rectified_height=32,
        max_output_age_s=0,
    )
    instance._tf = TF(None)
    instance._client = mocker.AsyncMock()
    publish = mocker.patch.object(instance.depth_cloud, "publish")
    yield instance, publish
    instance._client = None
    instance.stop()


@pytest.fixture
def camera():
    return CameraInfo(width=32, height=32, frame_id="camera", K=[16.0, 0, 16, 0, 16, 16, 0, 0, 1])


async def feed(instance, index, frame_id="camera"):
    stamp = 10 + index * 0.2
    instance.tfbuffer.receive_transform(
        *[
            Transform(frame_id="odom", child_frame_id=frame, ts=stamp)
            for frame in ("camera", "base_link", "lidar_pointlio_link")
        ]
    )
    anchors = np.array([[x, y, 2] for x in (-1.0, 0.0, 1.0) for y in (-1.0, 0.0, 1.0)])
    await instance.handle_lidar_reference(
        PointCloud2.from_numpy(anchors, frame_id="lidar_pointlio_link", timestamp=stamp)
    )
    ok, encoded = cv2.imencode(".jpg", np.zeros((32, 32, 3), dtype=np.uint8))
    assert ok
    await instance.handle_image(
        CompressedImage(data=encoded.tobytes(), format="jpeg", frame_id=frame_id, ts=stamp)
    )


async def test_batch_outputs_keep_acquisition_stamp_and_frame(module, camera):
    instance, publish = module
    await instance.handle_camera_info(camera)
    instance._client.predict.side_effect = [
        *[{"input_ids": np.array([])} for _ in range(7)],
        {
            "input_ids": np.arange(8),
            "depth": np.ones((8, 32, 32)),
            "confidence": np.full((8, 32, 32), 5.0),
        },
        {
            "input_ids": np.array([8]),
            "depth": np.ones((1, 32, 32)),
            "confidence": np.full((1, 32, 32), 5.0),
        },
    ]
    for index in range(8):
        await feed(instance, index)
        publish.assert_not_called()
    await feed(instance, 8)
    publish.assert_called_once()
    cloud = publish.call_args.args[0]
    assert cloud.ts == pytest.approx(11.6)
    assert cloud.frame_id == "camera"
    np.testing.assert_allclose(cloud.points_f32()[:, 2], 2.0)


async def test_camera_points_cannot_calibrate_and_wrong_image_frame_is_ignored(module, camera):
    instance, publish = module
    await instance.handle_camera_info(camera)
    await instance.handle_lidar_reference(
        PointCloud2.from_numpy(np.array([[0.0, 0, 2]]), frame_id="camera", timestamp=10)
    )
    assert not instance._lidar
    await feed(instance, 0, frame_id="wrong")
    instance._client.predict.assert_not_called()
    publish.assert_not_called()


async def test_capacity_and_camera_changes_reset_scale(module, camera):
    instance, _ = module
    await instance.handle_camera_info(camera)
    instance._geometry.scale = 2.0
    instance._epoch_frames = instance.config.max_frames
    instance._client.predict.return_value = {"input_ids": np.array([])}
    await feed(instance, 0)
    instance._client.reset.assert_awaited_once()
    assert instance._geometry.scale is None
    assert instance._epoch_frames == 1
    camera.K[0] = 17
    await instance.handle_camera_info(camera)
    assert instance._client.reset.await_count == 2
    assert not instance._pending


async def test_stale_outputs_are_dropped(module, camera, mocker):
    instance, publish = module
    await instance.handle_camera_info(camera)
    instance.config.max_output_age_s = 1.0
    instance._geometry.scale = 2.0
    mocker.patch("dimos.perception.lingbot.module.time.time", return_value=100.0)
    instance._client.predict.return_value = {
        "input_ids": np.array([0]),
        "depth": np.ones((1, 32, 32)),
        "confidence": np.full((1, 32, 32), 5.0),
    }
    await feed(instance, 0)
    assert instance._dropped_stale == 1
    publish.assert_not_called()


@pytest.fixture
def router(mocker):
    instance = MappingCloudRouter(measured_frame="lidar_pointlio_link")
    for port in (instance.lidar, instance.measured_lidar, instance.inferred_cloud):
        mocker.patch.object(port, "publish")
    yield instance
    instance.stop()


async def test_router_preserves_sources_without_calibration_feedback(router):
    scan = PointCloud2.from_numpy(
        np.array([[0.0, 0, 2]]), frame_id="lidar_pointlio_link", timestamp=10
    )
    depth = PointCloud2.from_numpy(np.array([[0.0, 0, 3]]), frame_id="camera", timestamp=10.1)
    await router.handle_pointcloud(scan)
    await router.handle_pointcloud(depth)
    router.measured_lidar.publish.assert_called_once_with(scan)
    router.inferred_cloud.publish.assert_called_once_with(depth)
    assert router.lidar.publish.call_count == 2
