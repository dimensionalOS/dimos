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

from collections.abc import Iterator
from fractions import Fraction

import av
import numpy as np
import pytest

from dimos.agents.graph.modules.front_camera_decode import FrontCameraDecoder
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _h265_keyframe(width: int, height: int) -> bytes:
    codec = av.CodecContext.create("libx265", "w")
    codec.width = width
    codec.height = height
    codec.pix_fmt = "yuv420p"
    codec.time_base = Fraction(1, 30)
    codec.framerate = Fraction(30, 1)
    codec.options = {"x265-params": "keyint=1:log-level=none"}
    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    rgb[:, :] = (12, 34, 56)
    frame = av.VideoFrame.from_ndarray(rgb, format="rgb24").reformat(format="yuv420p")
    frame.pts = 0
    packets = list(codec.encode(frame)) + list(codec.encode(None))
    assert packets
    return b"".join(bytes(packet) for packet in packets)


@pytest.fixture
def decoder() -> Iterator[FrontCameraDecoder]:
    module = FrontCameraDecoder()
    yield module
    module.stop()


def test_h265_keyframe_publishes_color_image(decoder: FrontCameraDecoder) -> None:
    published: list[Image] = []
    decoder.color_image.subscribe(published.append)
    packet = CompressedVideo(
        data=_h265_keyframe(64, 48),
        format="h265",
        frame_id="",
        ts=4.5,
    )
    decoder.decode_packet(packet)
    assert len(published) == 1
    image = published[0]
    assert image.format == ImageFormat.RGB
    assert image.data.shape[0] == 48
    assert image.data.shape[1] == 64
    assert image.frame_id == "front_camera_optical"
    assert image.ts == pytest.approx(4.5)


def test_decode_error_recovers_for_the_next_keyframe(decoder: FrontCameraDecoder) -> None:
    published: list[Image] = []
    decoder.color_image.subscribe(published.append)
    decoder.decode_packet(
        CompressedVideo(data=b"not-a-keyframe", format="h265", frame_id="", ts=1.0)
    )
    decoder._on_decode_error(RuntimeError("forced decode recovery"))
    decoder.decode_packet(
        CompressedVideo(data=_h265_keyframe(64, 48), format="h265", frame_id="", ts=2.0)
    )
    assert len(published) == 1
    assert published[0].ts == pytest.approx(2.0)
    assert published[0].frame_id == "front_camera_optical"


def test_decode_error_replaces_the_previous_subscription(decoder: FrontCameraDecoder) -> None:
    decoder.decode_packet(
        CompressedVideo(data=_h265_keyframe(64, 48), format="h265", frame_id="", ts=1.0)
    )
    first = decoder._decode_sub
    assert first is not None
    decoder.decode_packet(
        CompressedVideo(data=b"not-a-keyframe", format="not-a-codec", frame_id="", ts=2.0)
    )
    assert first.is_disposed is True
    assert decoder._decode_sub is not None
    assert decoder._decode_sub is not first
    assert decoder._decode_sub.is_disposed is False


def test_stop_does_not_restart_the_decoder(decoder: FrontCameraDecoder) -> None:
    published: list[Image] = []
    decoder.color_image.subscribe(published.append)
    decoder.decode_packet(
        CompressedVideo(data=_h265_keyframe(64, 48), format="h265", frame_id="", ts=1.0)
    )
    decoder.stop()
    decoder.decode_packet(
        CompressedVideo(data=_h265_keyframe(64, 48), format="h265", frame_id="", ts=2.0)
    )
    decoder._on_decode_error(RuntimeError("late decode error"))
    assert len(published) == 1
    assert decoder._packets is None
    assert decoder._decode_sub is None
