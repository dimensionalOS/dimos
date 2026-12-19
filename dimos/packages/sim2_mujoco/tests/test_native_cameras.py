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

"""The native cameras (sim2_camera, sim2_h264_camera) run against a real MuJoCo world stepping beside them: the toy dog standing in the test room, the camera on its head."""

from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest

from dimos.packages.sim2_mujoco.tests.test_native_lidars import LIDAR_MOUNT, _run, _world_usd

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

# Each builds its native binary with nix, and the AgX LUT is a data archive.
pytestmark = pytest.mark.self_hosted

WIDTH, HEIGHT = 64, 48


@pytest.fixture
def camera() -> Iterator[Any]:
    from dimos.packages.sim2.modules.camera.module import SimCamera

    sensor = SimCamera(
        instance_name=f"{LIDAR_MOUNT}/camera",
        attached_to="lidar",
        stamp_tolerance=1.0,
        width=WIDTH,
        height=HEIGHT,
    )
    yield sensor
    sensor.stop()


def test_a_camera_sends_frames_of_the_room_with_their_camera_info_in_its_optical_frame(
    camera: Any,
) -> None:
    run = _run(camera, _world_usd(camera, LIDAR_MOUNT))
    images, infos = run.published["color_image"], run.published["camera_info"]
    assert images and len(images) == len(infos)
    assert (
        {image.frame_id for image in images}
        == {info.frame_id for info in infos}
        == {camera.optical_frame_id}
    )
    assert [image.ts for image in images] == [info.ts for info in infos]
    first = np.asarray(images[0].data)
    assert first.shape == (HEIGHT, WIDTH, 3)
    # The room is drawn: the floor and the crate on it, not one flat color.
    assert first.std() > 0
    lens = camera.lens()
    assert infos[0].K == pytest.approx(lens.K) and infos[0].width == WIDTH


def test_a_camera_off_wall_time_sends_nothing(camera: Any) -> None:
    run = _run(camera, _world_usd(camera, LIDAR_MOUNT), off_wall_s=-10.0)
    assert run.frames
    assert run.published["color_image"] == [] and run.published["camera_info"] == []


def test_the_h264_camera_streams_frames_a_decoder_reads() -> None:
    import av

    from dimos.packages.sim2.modules.camera.h264 import H264CameraSim
    from dimos.packages.sim2.modules.camera.module import SimCameraConfig

    # An H.264 camera's body is its hardware's; the plain sim camera's stands in for one.
    body = SimCameraConfig(width=WIDTH, height=HEIGHT)
    sensor = H264CameraSim(
        usd=body.usd,
        tf_frames_local=body.tf_frames_local,
        instance_name=f"{LIDAR_MOUNT}/camera",
        attached_to="lidar",
        stamp_tolerance=1.0,
        width=WIDTH,
        height=HEIGHT,
        fps=10,
        bitrate_bps=1_000_000,
        gop=10,
        focal_px=WIDTH,
    )
    try:
        run = _run(sensor, _world_usd(sensor, LIDAR_MOUNT))
    finally:
        sensor.stop()
    packets = run.published["video"]
    assert packets and {packet.format for packet in packets} == {"h264"}
    decoder = av.CodecContext.create("h264", "r")
    frames = [
        frame for packet in packets for frame in decoder.decode(av.Packet(bytes(packet.data)))
    ]
    assert frames and (frames[0].width, frames[0].height) == (WIDTH, HEIGHT)
    assert len(run.published["camera_info"]) == len(packets)
