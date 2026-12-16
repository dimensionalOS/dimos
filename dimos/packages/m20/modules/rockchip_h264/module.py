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

"""A front and a rear camera on a Rockchip RK3588, captured off V4L2 (MJPEG) and hardware-encoded to H.264, every frame, by the native ``m20_rockchip_h264_cameras`` module (on the M20, the direct path that replaces the vendor RTSP server).

Each ``CompressedVideo`` is one H.264 Annex-B access unit, so a stream holds P-frames and decodes only
in order. The SPS/PPS go in front of every keyframe, so a late
subscriber starts decoding at the next keyframe, about a GOP away. A lost message corrupts the picture
until the next keyframe, so these topics keep zenoh's reliable delivery rather than ``QOS_LATEST_WINS``.

The Desktop gateway passes an H.264 source straight through to the browser (no decode/re-encode), so
encoding H.264 here frees the robot's big cores that the old H.265 transcode used.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal

from pydantic import Field, field_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.packages.m20.modules.rockchip_h264.frames import CAMERAS_FRAMES, CAMERAS_USD_PATH
from dimos.robot.assets.model import UsdModel


class M20RockchipH264CamerasConfig(NativeModuleConfig, HardwareModuleConfig):
    source_dir: str | None = "dimos/packages/m20/modules/rockchip_h264/rust"
    executable: str = "result/bin/m20_rockchip_h264_cameras"
    build_command: str | None = (
        "nix build -L -f ../../../../../../native/rust dimos-m20-rockchip-h264-cameras"
    )
    # Both cameras where the M20 holds them, on the one mount the pair sits on.
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(CAMERAS_USD_PATH))
    # The optical frames (z forward, x right, y down) each camera's video and CameraInfo are in, by role, as its sim twin names them.
    tf_frames_local: dict[str, str] = Field(default_factory=lambda: dict(CAMERAS_FRAMES))
    stdin_config: bool = True

    # V4L2 device nodes of the two cameras (MJPEG)
    front_device: str = "/dev/video0"
    rear_device: str = "/dev/video2"
    # capture + encode: the pipeline forces these caps and the Rockchip H.264 encoder's bitrate and GOP
    width: int = Field(default=1280, ge=1)
    height: int = Field(default=720, ge=1)
    fps: int = Field(default=30, ge=1, le=120)
    bitrate_bps: int = Field(default=4_000_000, ge=100_000, le=50_000_000)
    gop: int = Field(default=30, ge=1, le=600)
    # "rust": RK3588's hardware JPEG decoder + H.264 encoder in-process; "gstreamer": fallback (its mpp plugin leaks a dmabuf fd per frame).
    encoder: Literal["rust", "gstreamer"] = "rust"
    # The lenses' focal length at focal_length_width_px wide, scaled to each stream's width.
    focal_length_px: float = Field(default=607.0, gt=0.0)
    focal_length_width_px: int = Field(default=1280, ge=1)
    # CameraInfo distortion model (uncalibrated; a plumb-line fit to one rear frame gave equidistant, focal 486 px at 1280 wide, k1..k4 = 0).
    distortion_model: Literal[
        "plumb_bob", "rational_polynomial", "equidistant", "fisheye", "kannala_brandt"
    ] = "plumb_bob"
    distortion_coefficients: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0])
    # Undistort frames before encoding (rust encoder only); CameraInfo then describes the undistorted frames.
    deskew: bool = False
    # "pinhole" keeps all lines straight; "cylindrical"/"equirectangular" keep verticals straight and fit the fisheyes' full width.
    deskew_projection: Literal["pinhole", "cylindrical", "equirectangular"] = "pinhole"
    # Deskewed frame size; 0 keeps the capture's.
    deskew_width: int = Field(default=0, ge=0)
    deskew_height: int = Field(default=0, ge=0)
    # 0 crops to no black borders, 1 keeps the whole view (40% black on the M20), 0.5 black only past the lens edge (16%).
    deskew_balance: float = Field(default=0.5, ge=0.0, le=1.0)
    deskew_interpolation: Literal["bilinear", "nearest"] = "bilinear"
    retry_s: float = Field(default=2.0, ge=0.1, le=60.0)
    # Without an answer or a frame for this long, the stream is dropped and reopened.
    stall_timeout_s: float = Field(default=2.0, ge=0.1, le=60.0)
    # Period of the CameraInfo.
    metadata_period_s: float = Field(default=1.0, ge=0.01, le=60.0)
    # Period of the per-camera fps / keyframe / bitrate log line.
    stats_period_s: float = Field(default=10.0, ge=0.1, le=3600.0)
    # Seconds of frames held while a publish is slow, then new ones are dropped; longer rides out longer hiccups.
    queued_s: float = Field(default=2.0, ge=0.0, le=60.0)
    # Under this share of fps a stats window is sick; keep it under a half, as low light halves a camera's rate.
    sick_fps_fraction: float = Field(default=0.25, gt=0.0, le=1.0)
    # Sick windows in a row before the pipeline restarts; more forgive a longer slump.
    sick_windows: int = Field(default=2, ge=1)
    # V4L2 capture buffers (rust encoder): more ride out a late read, each holds a frame of memory.
    capture_buffers: int = Field(default=4, ge=2, le=32)
    # Encoder peak bitrate as a multiple of bitrate_bps: higher lets busy scenes burst, lower keeps the link steadier.
    peak_bitrate_ratio: float = Field(default=1.25, ge=1.0, le=4.0)
    # Seconds of frames in a row failing to transcode before the stream reopens; one bad JPEG is skipped.
    failed_frames_s: float = Field(default=1.0, gt=0.0, le=60.0)
    # Bytes per read of the gstreamer pipeline's output; larger means fewer reads per frame.
    read_chunk_bytes: int = Field(default=65536, ge=4096, le=16777216)

    @field_validator("frame_id")
    @classmethod
    def _refuse_frame_id(cls, value: str | None) -> str | None:
        if value:
            raise ValueError(
                "the cameras stamp their video and CameraInfo with their USD's optical frames "
                "(tf_frames_local), so frame_id (which nothing reads) is refused; mount them "
                "(M20RockchipH264Cameras.attach) instead"
            )
        return value


class M20RockchipH264Cameras(NativeModule, HardwareModule):
    """Both cameras as H.264 ``CompressedVideo`` (direct V4L2 capture), every frame."""

    config: M20RockchipH264CamerasConfig

    front_camera: Out[CompressedVideo]
    rear_camera: Out[CompressedVideo]
    front_camera_info: Out[CameraInfo]
    rear_camera_info: Out[CameraInfo]


if TYPE_CHECKING:
    M20RockchipH264Cameras()
