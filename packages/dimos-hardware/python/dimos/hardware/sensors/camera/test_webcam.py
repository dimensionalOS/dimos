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

from typing import Any
from unittest.mock import Mock, call

import cv2
import numpy as np
import pytest
import pytest_mock
import reactivex as rx

from dimos.hardware.sensors.camera.module import WebcamModule, WebcamModuleConfig
from dimos.hardware.sensors.camera.spec import OPTICAL_ROTATION
from dimos.hardware.sensors.camera.webcam import Webcam, WebcamConfig
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.rpc.spec import RPCSpec
from dimos.protocol.tf.tf import MultiTBuffer


class LocalRPC(Mock, RPCSpec):
    """Keep webcam module tests off the network."""


def test_camera_config_defaults_to_one_typed_webcam_field() -> None:
    config = WebcamModuleConfig()

    assert isinstance(config.hardware, WebcamConfig)


def test_camera_config_parses_nested_webcam_settings() -> None:
    config = WebcamModuleConfig.model_validate({"hardware": {"camera_index": 2}})

    assert isinstance(config.hardware, WebcamConfig)
    assert config.hardware.camera_index == 2


def test_camera_can_stop_before_start() -> None:
    camera = WebcamModule(rpc_transport=LocalRPC)

    camera.stop()

    assert camera._module_closed


def test_start_requests_and_reports_camera_mode(mocker: pytest_mock.MockerFixture) -> None:
    capture = mocker.patch("cv2.VideoCapture").return_value
    capture.isOpened.return_value = True
    capture.get.side_effect = [30.0, 640.0, 480.0]
    thread = mocker.patch("dimos.hardware.sensors.camera.webcam.threading.Thread").return_value
    log = mocker.patch("dimos.hardware.sensors.camera.webcam.logger.info")
    webcam = Webcam(camera_index=2, width=640, height=480, fps=30.0)

    webcam.start()

    assert capture.set.call_args_list == [
        call(cv2.CAP_PROP_FRAME_WIDTH, 640),
        call(cv2.CAP_PROP_FRAME_HEIGHT, 480),
        call(cv2.CAP_PROP_FPS, 30.0),
    ]
    log.assert_called_once_with(
        "Webcam %s requested %.1fHz %dx%d; negotiated %.1fHz %dx%d",
        2,
        30.0,
        640,
        480,
        30.0,
        640,
        480,
    )
    thread.start.assert_called_once_with()


def test_capture_timestamp_is_taken_immediately_after_read(
    mocker: pytest_mock.MockerFixture,
) -> None:
    frame = np.zeros((2, 3, 3), dtype=np.uint8)
    capture = mocker.MagicMock()
    calls = []

    def read():
        calls.append("read")
        return True, frame

    def clock():
        calls.append("clock")
        return 42.5

    cvt_color = cv2.cvtColor

    def convert(*args, **kwargs):
        calls.append("conversion")
        return cvt_color(*args, **kwargs)

    capture.read.side_effect = read
    webcam = Webcam(camera_index=2, width=3, height=2, fps=30.0)
    webcam._capture = capture
    now = mocker.patch("dimos.hardware.sensors.camera.webcam.time.time", side_effect=clock)
    mocker.patch.object(cv2, "cvtColor", side_effect=convert)

    image = webcam.capture_frame()

    now.assert_called_once_with()
    assert calls == ["read", "clock", "conversion"]
    assert image.ts == 42.5
    assert image.data.shape == (2, 3, 3)


def test_webcam_without_intrinsics_reports_a_nominal_pinhole() -> None:
    info = Webcam(width=1280, height=720).camera_info
    assert (info.width, info.height) == (1280, 720)
    assert info.K[0] > 0
    assert info.frame_id == "camera_optical"


def test_webcam_keeps_configured_intrinsics() -> None:
    configured = CameraInfo.from_fov(90.0, 640, 480)
    assert Webcam(camera_info=configured).camera_info is configured


def test_webcam_with_size_but_no_focal_length_gets_a_nominal_pinhole() -> None:
    info = Webcam(camera_info=CameraInfo(width=1280, height=720)).camera_info
    assert info.K[0] > 0


def test_webcam_stereo_slice_halves_the_nominal_pinhole_width() -> None:
    info = Webcam(width=1280, height=720, stereo_slice="left").camera_info
    assert (info.width, info.height) == (640, 720)


def _publish_webcam_frame(
    mocker: pytest_mock.MockerFixture, *, times: tuple[float, ...] = (1.0,), **config: Any
) -> tuple[Image, list[CameraInfo], list[TFMessage]]:
    def one_frame(camera: Webcam) -> rx.Observable[Image]:
        capture = mocker.patch.object(camera, "_capture")
        capture.read.return_value = True, np.zeros((2, 4, 3), dtype=np.uint8)
        return rx.just(camera.capture_frame())

    mocker.patch.object(Webcam, "image_stream", one_frame)
    mocker.patch.object(rx, "interval", return_value=rx.never())
    clock = mocker.patch("dimos.hardware.sensors.camera.module.time")
    module = WebcamModule(rpc_transport=LocalRPC, **config)
    images: list[Image] = []
    infos: list[CameraInfo] = []
    messages: list[TFMessage] = []
    module.color_image.subscribe(images.append)
    module.camera_info.subscribe(infos.append)
    module.tf.subscribe(messages.append)
    with module:
        for ts in times:
            clock.time.return_value = ts
            module.publish_metadata()
    (image,) = images
    return image, infos, messages


@pytest.mark.parametrize("device_prefix", [None, "rig/left"])
def test_webcam_keeps_the_external_optical_frame(
    mocker: pytest_mock.MockerFixture, device_prefix: str | None
) -> None:
    calibration = CameraInfo.from_fov(90.0, 4, 2, frame_id="camera_optical")
    image, (info,), messages = _publish_webcam_frame(
        mocker,
        instance_name="lab/cam",
        hardware=WebcamConfig(frame_id_prefix=device_prefix, camera_info=calibration),
        transform=None,
    )

    expected = "rig/left/camera_optical" if device_prefix else "camera_optical"
    assert image.frame_id == info.frame_id == expected
    assert calibration.frame_id == "camera_optical"
    assert not messages


@pytest.mark.parametrize("mount", ["custom", "camera_link", "camera_optical", "mount_link"])
def test_namespaced_webcams_keep_distinct_mounts(
    mocker: pytest_mock.MockerFixture, mount: str
) -> None:
    buffer = MultiTBuffer()
    offsets = {"left": 0.1, "right": -0.2}
    custom_mount = mount == "custom"
    for side, offset in offsets.items():
        prefix = f"r0/{side}"
        child = f"{prefix}_mount" if custom_mount else mount
        image, (info,), (tf,) = _publish_webcam_frame(
            mocker,
            instance_name=prefix,
            hardware=WebcamConfig(frame_id_prefix=prefix if custom_mount else side),
            transform=Transform(Vector3(offset), frame_id="base_link", child_frame_id=child),
        )
        assert image.frame_id == info.frame_id == f"{prefix}/camera_optical"
        assert tf[0].child_frame_id == (child if custom_mount else f"{prefix}/{child}")
        buffer.receive_tfmessage(tf)

    expected_rotation = Quaternion() if mount == "camera_optical" else OPTICAL_ROTATION
    for side, offset in offsets.items():
        pose = buffer.get("r0/base_link", f"r0/{side}/camera_optical")
        assert pose is not None and pose.translation.x == offset
        assert pose.rotation == expected_rotation


def test_webcam_publishes_calibration_and_mount_without_mutating_them(
    mocker: pytest_mock.MockerFixture,
) -> None:
    calibration = CameraInfo.from_fov(90.0, 4, 2, frame_id="camera_optical")
    mount = Transform(Vector3(1, 2, 3), Quaternion(0, 1, 0, 0), "wrist", "old_link", ts=1.0)
    times = (2.0, 3.0)
    image, infos, messages = _publish_webcam_frame(
        mocker,
        times=times,
        hardware=WebcamConfig(frame_id_prefix="right_wrist_image", camera_info=calibration),
        frame_id="right_wrist_camera_link",
        transform=mount,
    )

    assert image.frame_id == "right_wrist_image/camera_optical"
    for ts, info, tf in zip(times, infos, messages, strict=True):
        assert info.frame_id == image.frame_id == tf[1].child_frame_id
        assert info.K == calibration.K
        assert tf[0].frame_id == "wrist"
        assert tf[0].child_frame_id == tf[1].frame_id == "right_wrist_camera_link"
        assert tf[0].translation == Vector3(1, 2, 3)
        assert tf[0].rotation == Quaternion(0, 1, 0, 0)
        assert tf[0].ts == tf[1].ts == info.ts == ts
    assert calibration.frame_id == "camera_optical"
    assert (mount.child_frame_id, mount.ts) == ("old_link", 1.0)


@pytest.mark.parametrize(
    ("child", "device_prefix", "frame_id", "link"),
    [
        ("camera_link", None, "camera_link", "r0/front/camera_link"),
        ("camera_link", None, "camera_optical", "r0/front/camera_link"),
        ("rig_camera_link", "front/", "camera_link", "r0/front/rig_camera_link"),
        ("mount_link", "left", "camera_link", "r0/front/left/mount_link"),
        ("left/mount_link", "left", "camera_link", "r0/front/left/mount_link"),
        ("left/camera_optical", "left", "camera_link", "r0/front/left/camera_optical"),
        ("front/camera_optical", None, "camera_link", "r0/front/camera_optical"),
        ("front/camera_optical", "front", "camera_link", "r0/front/camera_optical"),
        ("front/camera_optical", "front", "wrist_camera_link", "r0/front/camera_optical"),
        ("r0/rig_camera_link", "r0/front", "camera_link", "r0/rig_camera_link"),
    ],
)
def test_webcam_connects_the_mount_to_the_image_once(
    mocker: pytest_mock.MockerFixture,
    child: str,
    device_prefix: str | None,
    frame_id: str,
    link: str,
) -> None:
    mount = Transform(Vector3(1, 2, 3), frame_id="world", child_frame_id=child)
    image, (info,), (tf,) = _publish_webcam_frame(
        mocker,
        instance_name="r0/cam",
        frame_id=frame_id,
        frame_id_prefix="front",
        hardware=WebcamConfig(frame_id_prefix=device_prefix),
        transform=mount,
    )

    prefix = "r0/front/left" if device_prefix == "left" else "r0/front"
    assert info.frame_id == image.frame_id == f"{prefix}/camera_optical"
    assert tf[0] == mount
    edges = [("world", link)]
    if link != image.frame_id:
        edges.append((link, image.frame_id))
    assert [(edge.frame_id, edge.child_frame_id) for edge in tf] == edges


@pytest.fixture
def camera_module():
    camera = WebcamModule(
        hardware=WebcamConfig(camera_index=3, width=320, height=240, fps=20),
        transform=None,
        rpc_transport=LocalRPC,
    )
    yield camera
    camera.stop()


def test_module_uses_configured_webcam_and_stops_it_once(
    camera_module: WebcamModule, mocker: pytest_mock.MockerFixture
) -> None:
    factory = mocker.patch("dimos.hardware.sensors.camera.module.Webcam", autospec=True)
    webcam = factory.return_value
    webcam.image_stream.return_value = rx.never()
    webcam.camera_info = CameraInfo()
    webcam.optical_frame_id = "camera_optical"
    mocker.patch("dimos.hardware.sensors.camera.module.rx.interval", return_value=rx.never())
    infos: list[CameraInfo] = []
    messages: list[TFMessage] = []
    camera_module.camera_info.subscribe(infos.append)
    camera_module.tf.subscribe(messages.append)

    camera_module.start()
    camera_module.publish_metadata()
    camera_module.stop()
    camera_module.stop()

    assert {
        key: factory.call_args.kwargs[key] for key in ("camera_index", "width", "height", "fps")
    } == {
        "camera_index": 3,
        "width": 320,
        "height": 240,
        "fps": 20,
    }
    assert [info.frame_id for info in infos] == ["camera_optical"]
    assert not messages
    webcam.stop.assert_called_once_with()
