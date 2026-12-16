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
"""A simulated Rockchip H.264 camera pair: the real RockchipH264Cameras module's two H.264 streams and camera_infos, drawn from the simulated world and encoded as it encodes them."""

import asyncio
from collections.abc import Callable, Coroutine
from fractions import Fraction
import math
from typing import Any

import av
import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.stream import Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.packages.m20.modules.rockchip_h264.frames import CAMERAS_FRAMES, CAMERAS_USD_PATH
from dimos.packages.m20.modules.rockchip_h264.module import M20RockchipH264CamerasConfig
from dimos.packages.sim2.modules.view_sensor.module import ViewSensor
from dimos.packages.sim2.modules.view_sensor.renders import RenderQuality
from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount
from dimos.packages.sim2.protocols.sim import SimSensorConfig
from dimos.robot.assets.model import UsdModel

_REAL = M20RockchipH264CamerasConfig.model_fields


class M20RockchipH264CamerasSimConfig(SimSensorConfig):
    # The camera pair's housings and optical frames, where the M20 holds them.
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(CAMERAS_USD_PATH))
    # Each camera's optical frame (z forward, x right, y down), which its stream and camera_info are in: named as the real module names them.
    tf_frames_local: dict[str, str] = CAMERAS_FRAMES
    # The real module's stream settings, by the same names and defaults.
    width: int = _REAL["width"].default
    height: int = _REAL["height"].default
    fps: int = _REAL["fps"].default
    bitrate_bps: int = _REAL["bitrate_bps"].default
    gop: int = _REAL["gop"].default
    focal_length_px: float = _REAL["focal_length_px"].default
    focal_length_width_px: int = _REAL["focal_length_width_px"].default
    # Each camera's frames are drawn on this many views at once, so one draws while another is encoded.
    views: int = 2
    render: RenderQuality = RenderQuality()


class M20RockchipH264CamerasSim(ViewSensor):
    """The front and rear camera on their mount, each frame encoded to H.264 (Annex-B) and sent with its camera_info, as the real pair sends them."""

    config: M20RockchipH264CamerasSimConfig
    front_camera: Out[CompressedVideo]
    rear_camera: Out[CompressedVideo]
    front_camera_info: Out[CameraInfo]
    rear_camera_info: Out[CameraInfo]

    def loops(self) -> list[Coroutine[Any, Any, None]]:
        return [
            self._capture("front_camera_optical", self.front_camera, self.front_camera_info),
            self._capture("rear_camera_optical", self.rear_camera, self.rear_camera_info),
        ]

    @property
    def focal_px(self) -> float:
        """The lens's focal length at this stream's width, as the real module scales it."""
        config = self.config
        return config.focal_length_px * config.width / config.focal_length_width_px

    def lens(self, frame_id: str) -> CameraInfo:
        config, focal = self.config, self.focal_px
        cx, cy = config.width / 2, config.height / 2
        return CameraInfo(
            height=config.height,
            width=config.width,
            distortion_model="plumb_bob",
            D=[0.0] * 5,
            K=[focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
            R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            P=[focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame_id=frame_id,
        )

    def _encoder(self) -> av.video.codeccontext.VideoCodecContext:
        config = self.config
        encoder = av.CodecContext.create("libx264", "w")
        encoder.width, encoder.height = config.width, config.height
        encoder.pix_fmt = "yuv420p"
        encoder.time_base = Fraction(1, config.fps)
        encoder.bit_rate = config.bitrate_bps
        encoder.gop_size = config.gop
        # No B-frames and no lookahead, as a hardware encoder streams: each packet is the frame just drawn.
        encoder.options = {"tune": "zerolatency", "preset": "ultrafast"}
        return encoder

    async def _capture(
        self, role: str, stream: Out[CompressedVideo], info: Out[CameraInfo]
    ) -> None:
        config, optical = self.config, self.tf_frames[role]
        lens = self.lens(optical)
        fovy = math.degrees(2 * math.atan(config.height / 2 / self.focal_px))
        # The world it views is composed once the sim runs, which its first frame says.
        await self._world.ready()
        view = await asyncio.to_thread(
            self.open_view, SensorMount("camera", optical, optical, fovy), config.render
        )
        drawers = [view.twin() for _ in range(config.views)]
        encoder = self._encoder()
        try:
            await self.film(
                drawers,
                optical,
                config.width,
                config.height,
                config.fps,
                config.stamp_tolerance,
                self._publisher(encoder, lens, stream, info),
            )
        finally:
            for drawer in drawers:
                drawer.close()
            view.close()

    def _publisher(
        self,
        encoder: av.video.codeccontext.VideoCodecContext,
        lens: CameraInfo,
        stream: Out[CompressedVideo],
        info: Out[CameraInfo],
    ) -> Callable[[NDArray[np.uint8], float], None]:
        def publish(rgb: NDArray[np.uint8], stamp: float) -> None:
            frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(rgb), format="rgb24")
            for packet in encoder.encode(frame.reformat(format="yuv420p")):
                stream.publish(CompressedVideo(bytes(packet), "h264", lens.frame_id, stamp))
            info.publish(lens.with_ts(stamp))
            self.publish_moving_tf(stamp)

        return publish
