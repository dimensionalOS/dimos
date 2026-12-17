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
"""A simulated Rockchip H.264 camera: the real RockchipH264Camera module's H.264 stream and camera_info, drawn from the simulated world by sim2's H264CameraSim with the real camera's settings."""

from pydantic import Field, model_validator

from dimos.packages.m20.modules.rockchip_h264.frames import CAMERA_FRAMES, CAMERA_USD_PATH
from dimos.packages.m20.modules.rockchip_h264.module import RockchipH264CameraConfig
from dimos.packages.sim2.modules.camera.h264 import H264CameraSim, H264CameraSimConfig
from dimos.robot.assets.model import UsdModel

_REAL = RockchipH264CameraConfig.model_fields


class RockchipH264CameraSimConfig(H264CameraSimConfig):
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
    focal_px: float = 0.0

    @model_validator(mode="after")
    def _focal_at_this_width(self) -> "RockchipH264CameraSimConfig":
        # The lens's focal length at this stream's width, as the real module scales it.
        self.focal_px = self.focal_length_px * self.width / self.focal_length_width_px
        return self


class RockchipH264CameraSim(H264CameraSim):
    """The camera on its mount, each frame encoded to H.264 (Annex-B) and sent with its camera_info, as the real camera sends them."""

    config: RockchipH264CameraSimConfig
