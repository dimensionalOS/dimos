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
"""A simulated Rockchip H.264 camera: the real RockchipH264Camera module's H.264 stream and camera_info, drawn from the simulated world by the native sim2_h264_camera (sim2's camera crate) and encoded as a hardware encoder streams."""

import math
from typing import Any

from pydantic import Field

from dimos.core.stream import Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.packages.m20.modules.rockchip_h264.frames import CAMERA_FRAMES, CAMERA_USD_PATH
from dimos.packages.m20.modules.rockchip_h264.module import RockchipH264CameraConfig
from dimos.packages.sim2.modules.camera.native import NativeCamera, NativeCameraConfig
from dimos.robot.assets.model import UsdModel

_REAL = RockchipH264CameraConfig.model_fields


class RockchipH264CameraSimConfig(NativeCameraConfig):
    executable: str = "result/bin/sim2_h264_camera"
    # The camera's housing and optical frame, centered on its mount.
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(CAMERA_USD_PATH))
    # The optical frame (z forward, x right, y down), which the stream and camera_info are in: named as the real module names it.
    tf_frames_local: dict[str, str] = CAMERA_FRAMES
    # The real module's stream settings, by the same names and defaults.
    width: int = _REAL["width"].default
    height: int = _REAL["height"].default
    fps: int = _REAL["fps"].default
    bitrate_bps: int = _REAL["bitrate_bps"].default
    gop: int = _REAL["gop"].default
    focal_length_px: float = _REAL["focal_length_px"].default
    focal_length_width_px: int = _REAL["focal_length_width_px"].default

    @property
    def focal_px(self) -> float:
        """The lens's focal length at this stream's width, as the real module scales it."""
        return self.focal_length_px * self.width / self.focal_length_width_px

    def to_config_dict(self) -> dict[str, Any]:
        fovy = math.degrees(2 * math.atan(self.height / 2 / self.focal_px))
        return {
            "camera": self.camera(self.width, self.height, fovy, self.fps),
            "bitrate_bps": self.bitrate_bps,
            "gop": self.gop,
        }


class RockchipH264CameraSim(NativeCamera):
    """The camera on its mount, each frame encoded to H.264 (Annex-B) and sent with its camera_info, as the real camera sends them."""

    config: RockchipH264CameraSimConfig
    video: Out[CompressedVideo]
    camera_info: Out[CameraInfo]
