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

"""The M20 cameras' sim twin: each camera rendered by sim2's camera renderer and sent as H.264, as the real ones are. The real ``RockchipH264Cameras`` publishes ``front_camera`` / ``rear_camera`` (H.264 ``CompressedVideo``) and their ``*_camera_info``. Here each camera is sim2's color camera on its M20 mount (``camera_info`` straight onto ``<mount>_info``), its frames encoded by an ``M20H264EncoderSim`` onto ``<mount>``."""

from __future__ import annotations

from fractions import Fraction
import math
import threading
from typing import Any

import av
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.deeprobotics.m20.camera import M20CameraRelayConfig
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import _SimCameraDevice
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def m20_camera(width: int, height: int, hz: float, frame_id: str) -> CameraConfig:
    """A color camera with the real M20 cameras' focal length (M20CameraRelay's, given at 1280 px wide) at ``width``, its optical frame ``frame_id``, mounted on a camera frame (x forward, z up)."""
    focal = M20CameraRelayConfig.model_fields["focal_length_1280_px"].default * width / 1280
    return CameraConfig(
        frame_id,
        hz=hz,
        width=width,
        height=height,
        fx=focal,
        fy=focal,
        cx=width / 2,
        cy=height / 2,
        depth=False,
        # Any image is published, however long its render took, stamped when it was acquired: a renderer slower than hz sends fewer frames, never none (the render module's input keeps only the latest pose, so a busy renderer drops the stale ones).
        stamp_tolerance=math.inf,
    )


class M20CameraSim(_SimCameraDevice):
    """A color camera on an M20 camera mount; give it ``sensor=m20_camera(...)``. Its frames leave raw, for the encoder (sim2 has raw RGB-D and JPEG color devices, not raw color alone)."""

    color_image: Out[Image]


class M20H264EncoderSimConfig(ModuleConfig):
    # The real encoder's bitrate for its stream size (4 Mb/s at 720p, scaled by pixels) and keyframe interval.
    bitrate_bps: int = Field(default=1_000_000, gt=0)
    gop: int = Field(default=30, ge=1)
    # Encoder threads (0: the codec's own choice; libx264 starts 1.5 per core, mostly idle at this size and rate).
    threads: int = Field(default=1, ge=0)


class M20H264EncoderSim(Module):
    """Raw frames in (``image``), H.264 packets out (``video``), as the Rockchip encoder sends them."""

    config: M20H264EncoderSimConfig
    image: In[Image]
    video: Out[CompressedVideo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._codec: Any = None
        self._frames = 0

    def _open(self, image: Image) -> Any:
        codec = av.CodecContext.create("libx264", "w")
        codec.width, codec.height = image.width, image.height
        codec.pix_fmt = "yuv420p"
        codec.bit_rate = self.config.bitrate_bps
        codec.gop_size = self.config.gop
        codec.time_base = Fraction(1, 1000)
        codec.thread_count = self.config.threads
        codec.options = {"tune": "zerolatency", "preset": "veryfast", "repeat-headers": "1"}
        return codec

    async def handle_image(self, image: Image) -> None:
        with self._lock:
            if self._codec is None or (self._codec.width, self._codec.height) != (
                image.width,
                image.height,
            ):
                self._codec = self._open(image)
            frame = av.VideoFrame.from_ndarray(image.to_rgb().as_numpy(), format="rgb24")
            frame.pts = self._frames
            self._frames += 1
            for packet in self._codec.encode(frame):
                self.video.publish(
                    CompressedVideo(
                        bytes(packet), format="h264", frame_id=image.frame_id, ts=image.ts
                    )
                )

    @rpc
    def stop(self) -> None:
        with self._lock:
            self._codec = None
        super().stop()
