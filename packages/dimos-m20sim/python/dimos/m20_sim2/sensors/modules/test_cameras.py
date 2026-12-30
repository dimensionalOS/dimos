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

import asyncio

import av
import numpy as np
import pytest

from dimos.m20_sim2.sensors.modules.cameras import M20H264EncoderSim, m20_camera
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import unix_time


def test_a_render_slower_than_the_camera_rate_is_still_published(mocker, request):
    camera = CameraRenderModule(renderer=MujocoRenderer, cameras=("front",))
    request.addfinalizer(camera.stop)
    config = m20_camera(64, 36, hz=10, frame_id="front_camera_optical")
    camera._cameras["front"] = config
    camera._sampling["front"] = Acquisition(config.hz)
    camera.renderer = mocker.Mock()
    camera.renderer.render.return_value = {"front": (None, None)}
    output = mocker.Mock()
    camera._outputs["front"] = (None, None, output)
    camera._publication_rates["front"] = mocker.Mock()
    camera._counts["front"] = 0
    clock = mocker.patch("dimos.sim2.sensors.camera.modules.render_module.time")
    # acquired at 100 s, rendered by 100.5 s: five camera periods late
    clock.time.side_effect = [100.0, 100.5]
    clock.monotonic.return_value = 10.0
    sample = WorldState(
        header=SampleHeader(time_ns=0),
        timestamp=unix_time(100_000_000_000),
    )
    camera.acquire(sample)
    assert camera.renderer.render.call_count == 1
    assert camera.statistics()["stale_images"] == 0
    assert output.publish.call_count == 1
    assert output.publish.call_args.args[0].ts == 100.0


def _nal_types(packet: bytes) -> set[int]:
    return {packet[i + 3] & 0x1F for i in range(len(packet) - 3) if packet[i : i + 3] == b"\0\0\1"}


def _psnr(decoded: np.ndarray, original: np.ndarray) -> float:
    return float(
        10 * np.log10(255**2 / np.mean((decoded.astype(float) - original.astype(float)) ** 2))
    )


def test_h264_twin_sends_decodable_frames_at_its_bitrate_with_a_keyframe_a_second(mocker, request):
    encoder = M20H264EncoderSim(fps=10.0)
    request.addfinalizer(encoder.stop)
    encoder.video = mocker.Mock()
    # a textured scene panning right: smooth shapes with edges, as a rendered street has
    rng = np.random.default_rng(0)
    coarse = rng.integers(0, 256, (24, 64, 3)).astype(np.float32)
    scene = np.kron(coarse, np.ones((16, 16, 1), np.float32))
    scene = (scene + np.roll(scene, 8, axis=0) + np.roll(scene, 8, axis=1)) / 3
    frames = [
        np.ascontiguousarray(scene[:360, 4 * i : 4 * i + 640].astype(np.uint8)) for i in range(25)
    ]
    for frame_index, frame in enumerate(frames):
        image = Image.from_numpy(
            frame, format=ImageFormat.RGB, ts=1_766_000_000.0 + frame_index / 10
        )
        asyncio.run(encoder.handle_image(image))
    packets = [bytes(call.args[0].data) for call in encoder.video.publish.call_args_list]

    assert len(packets) == len(frames)
    # IDR (5) with its SPS (7) and PPS (8) on the first frame and then once a second
    keyframes = [i for i, packet in enumerate(packets) if {5, 7, 8} <= _nal_types(packet)]
    assert keyframes == [0, 10, 20]
    # frames get a share of the 12.5 kB a frame that 1 Mb/s at 10 fps allows (this easy pan needs less), not ~20 bytes
    assert np.median([len(packet) for packet in packets]) > 500
    assert sum(map(len, packets)) * 8 / 2.5 < 1.25 * encoder.config.bitrate_bps
    # a viewer joining at the second keyframe decodes from there
    for start in (0, 10):
        decoder = av.CodecContext.create("h264", "r")
        decoded = [
            f.to_ndarray(format="rgb24")
            for p in packets[start:]
            for f in decoder.decode(av.Packet(p))
        ]
        assert len(decoded) == len(frames) - start
        assert (
            min(
                _psnr(decoded_frame, original_frame)
                for decoded_frame, original_frame in zip(decoded, frames[start:], strict=True)
            )
            > 30
        )


def test_m20_camera_rejects_a_size_h264_cannot_encode():
    with pytest.raises(ValueError, match="even"):
        m20_camera(63, 36, hz=10, frame_id="front_camera_optical")


def test_buffered_h264_packets_keep_their_own_frames_stamps_and_flush_on_stop(mocker):
    # no zerolatency: libx264 holds frames back (lookahead, B-frames) and sends their packets later
    encoder = M20H264EncoderSim(fps=10.0, tune="")
    encoder.video = mocker.Mock()
    rng = np.random.default_rng(0)
    stamps = [1_766_000_000.0 + index / 10 for index in range(12)]
    for stamp in stamps:
        pixels = rng.integers(0, 256, (36, 64, 3)).astype(np.uint8)
        asyncio.run(
            encoder.handle_image(Image.from_numpy(pixels, format=ImageFormat.RGB, ts=stamp))
        )
    held_back = len(stamps) - encoder.video.publish.call_count
    encoder.stop()
    sent = [call.args[0].ts for call in encoder.video.publish.call_args_list]

    assert held_back > 0
    assert sorted(sent) == stamps
