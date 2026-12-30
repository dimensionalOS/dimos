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
from pathlib import Path
import threading
from typing import Any

import av
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264CamerasConfig
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.deeprobotics.m20.sim2.constants import VIDEO_RATE_DENOMINATOR
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import _SimCameraDevice
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def m20_camera(
    calibration: Path, width: int | None, height: int | None, hz: float, frame_id: str
) -> CameraConfig:
    """A color camera with a real M20 camera's ``calibration`` (a ROS camera_calibration YAML) scaled to ``width`` x ``height`` (None: the calibration's own size), its optical frame ``frame_id``, mounted on a camera frame (x forward, z up)."""
    lens = CameraInfo.from_yaml(str(calibration), frame_id)
    width, height = width or lens.width, height or lens.height
    # Its frames go to H.264 as yuv420p, which halves both dimensions for color.
    if width % 2 or height % 2:
        raise ValueError(f"an M20 camera's size must be even for H.264, got {width}x{height}")
    across, down = width / lens.width, height / lens.height
    return CameraConfig(
        frame_id,
        hz=hz,
        width=width,
        height=height,
        fx=float(lens.K[0]) * across,
        fy=float(lens.K[4]) * down,
        cx=float(lens.K[2]) * across,
        cy=float(lens.K[5]) * down,
        # An equidistant (fisheye) model's coefficients act on angles, so they hold at any size.
        distortion_model=lens.distortion_model,
        distortion=tuple(map(float, lens.D)),
        depth=False,
        # Any image is published, however long its render took, stamped when it was acquired: a renderer slower than hz sends fewer frames, never none (the render module's input keeps only the latest pose, so a busy renderer drops the stale ones).
        stamp_tolerance=math.inf,
    )


# The real cameras' calibrations, one ``<topic>.yaml`` each (``front_camera``, ``rear_camera``).
CALIBRATION_DIR = Path(__file__).parent.parent / "calibration"


class M20CameraSim(_SimCameraDevice):
    """A color camera on an M20 camera mount; give it ``sensor=m20_camera(...)``. Its frames leave raw, for the encoder (sim2 has raw RGB-D and JPEG color devices, not raw color alone)."""

    color_image: Out[Image]


def scaled_bitrate_bps(width: int, height: int, fps: float) -> int:
    """The real M20 encoder's bitrate (its driver's default bitrate at its default size and rate, 4 Mb/s at 720p30) scaled by pixels a second to a ``width`` x ``height`` stream at ``fps``, so each frame gets the bits the real one's does."""
    real = RockchipH264CamerasConfig.model_fields
    real_bitrate_bps: int = real["bitrate_bps"].default
    real_pixel_rate: float = real["width"].default * real["height"].default * real["fps"].default
    return round(real_bitrate_bps * width * height * fps / real_pixel_rate)


class M20H264EncoderSimConfig(ModuleConfig):
    # The stream's bitrate; None: the real encoder's for the frames' size and rate (scaled_bitrate_bps). Set it to match a real stream of another size or quality.
    bitrate_bps: int | None = Field(default=None, gt=0)
    # The real encoder's bps-max: its rate may peak at this share of the bitrate.
    peak_bitrate_ratio: float = Field(default=1.25, ge=1.0)
    # The frames' rate (the camera's hz): rate control gives each frame the bitrate / fps.
    fps: float = Field(default=10.0, gt=0)
    # Frames per keyframe; None: one keyframe a second, as the real one's gop 30 at 30 fps.
    gop: int | None = Field(default=None, ge=1)
    # Encoder threads (0: the codec's own choice, 1.5 per core, which a 1080p stream needs to keep up; set 1 for a small stream, where they idle).
    threads: int = Field(default=0, ge=0)
    # libx264's speed preset: a slower one makes smaller packets for the same quality, at more CPU per frame.
    preset: str = "veryfast"
    # libx264's tuning: zerolatency sends each frame's packet as it is encoded, as a live stream needs; "" for none.
    tune: str = "zerolatency"


class M20H264EncoderSim(Module):
    """Raw frames in (``image``), H.264 packets out (``video``), as the Rockchip encoder sends them."""

    config: M20H264EncoderSimConfig
    image: In[Image]
    video: Out[CompressedVideo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._codec: Any = None
        # Each frame still in the encoder, by pts: its stamp and frame_id, as its packet may leave on a later frame.
        self._pending: dict[int, tuple[float, str]] = {}
        # The first frame's stamp and the last pts (set when the codec opens), so each frame's pts is its time since the first.
        self._start_ts: float
        self._last_pts: int

    def _open(self, image: Image) -> Any:
        codec = av.CodecContext.create("libx264", "w")
        codec.width, codec.height = image.width, image.height
        codec.pix_fmt = "yuv420p"
        bitrate_bps = self.config.bitrate_bps or scaled_bitrate_bps(
            image.width, image.height, self.config.fps
        )
        codec.bit_rate = bitrate_bps
        codec.gop_size = self.config.gop or max(1, round(self.config.fps))
        # Nanoseconds, the unit of the frames' stamps, so each pts is its frame's time.
        codec.time_base = Fraction(1, NS_PER_SECOND)
        # Without it libx264 takes the rate as 1 / time_base (1e9 fps) and gives each frame almost no bits.
        codec.framerate = Fraction(self.config.fps).limit_denominator(VIDEO_RATE_DENOMINATOR)
        codec.thread_count = self.config.threads
        # repeat-headers lets a viewer that joins late decode; maxrate/bufsize hold the real encoder's near-constant rate, peaking at bps-max over a second.
        peak = str(round(bitrate_bps * self.config.peak_bitrate_ratio))
        options = {
            "preset": self.config.preset,
            "repeat-headers": "1",
            "maxrate": peak,
            "bufsize": peak,
        }
        codec.options = {**options, "tune": self.config.tune} if self.config.tune else options
        self._start_ts, self._last_pts = image.ts, -1
        return codec

    def _publish(self, packets: Any) -> None:
        for packet in packets:
            ts, frame_id = self._pending.pop(packet.pts)
            self.video.publish(
                CompressedVideo(bytes(packet), format="h264", frame_id=frame_id, ts=ts)
            )

    def _flush(self) -> None:
        if self._codec is not None:
            self._publish(self._codec.encode(None))
            self._codec = None

    async def handle_image(self, image: Image) -> None:
        with self._lock:
            if self._codec is None or (self._codec.width, self._codec.height) != (
                image.width,
                image.height,
            ):
                self._flush()
                self._codec = self._open(image)
            frame = av.VideoFrame.from_ndarray(image.to_rgb().as_numpy(), format="rgb24")
            # A frame stamped no later than the last still gets a later pts, as the encoder needs.
            frame.pts = max(self._last_pts + 1, round((image.ts - self._start_ts) * NS_PER_SECOND))
            self._last_pts = frame.pts
            self._pending[frame.pts] = (image.ts, image.frame_id)
            self._publish(self._codec.encode(frame))

    @rpc
    def stop(self) -> None:
        with self._lock:
            self._flush()
        super().stop()
