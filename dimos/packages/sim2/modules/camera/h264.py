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

"""A simulated H.264 camera (./rust, sim2_h264_camera): each frame drawn from the simulated world and encoded as a hardware encoder streams it."""

import math
from typing import Any

from dimos.core.stream import Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.packages.sim2.modules.camera.native import NativeCamera, NativeCameraConfig


class H264CameraSimConfig(NativeCameraConfig):
    executable: str = "result/bin/sim2_h264_camera"
    # The camera it stands in for sets these.
    width: int
    height: int
    fps: int
    bitrate_bps: int
    gop: int
    # The lens's focal length at this stream's width.
    focal_px: float

    def to_config_dict(self) -> dict[str, Any]:
        fovy = math.degrees(2 * math.atan(self.height / 2 / self.focal_px))
        return {
            "camera": self.camera(self.width, self.height, fovy, self.fps),
            "bitrate_bps": self.bitrate_bps,
            "gop": self.gop,
        }


class H264CameraSim(NativeCamera):
    """The camera on its mount, each frame encoded to H.264 (Annex-B) and sent with its camera_info."""

    config: H264CameraSimConfig
    video: Out[CompressedVideo]
    camera_info: Out[CameraInfo]
