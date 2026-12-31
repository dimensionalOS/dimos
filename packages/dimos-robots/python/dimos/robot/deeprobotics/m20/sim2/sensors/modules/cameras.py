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

"""The M20 cameras' sim twin: each camera rendered by sim2's camera renderer and sent as H.264, as the real ones are. The real ``RockchipH264Cameras`` publishes ``front_camera`` / ``rear_camera`` (H.264 ``CompressedVideo``) and their ``*_camera_info``. Here each camera is sim2's color camera on its M20 mount, publishing ``<mount>`` and ``<mount>_info``: its renderer, ``M20CameraRenderModule``, draws its frames and sends them H.264-encoded on its outputs."""

from __future__ import annotations

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
from functools import partial
import math
from pathlib import Path
import threading
from typing import Any, Literal, cast, get_args

import av
from pydantic import BaseModel, Field

from dimos.core.stream import Out, Transport
from dimos.hardware.sensors.camera.rockchip_h264.module import RockchipH264CamerasConfig
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.deeprobotics.m20.sim2.constants import VIDEO_RATE_DENOMINATOR
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import CameraModuleConfig, _SimCameraDevice
from dimos.sim2.sensors.camera.modules.render_module import (
    CameraRenderConfig,
    CameraRenderModule,
)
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
        # No contact shadows: each camera sees the robot's own body cm from its lens, which a screen-space trace reads as an overhang and darkens a body-shaped patch of ground.
        look=(("contactShadow", 0.0),),
    )


# The real cameras' calibrations, one ``<topic>.yaml`` each (``front_camera``, ``rear_camera``).
CALIBRATION_DIR = Path(__file__).parent.parent / "calibration"


class M20CameraSimConfig(CameraModuleConfig):
    renderer_name: str = "M20CameraRenderModule"


class M20CameraSim(_SimCameraDevice):
    """A color camera on an M20 camera mount; give it ``sensor=m20_camera(...)``. Its color leaves as H.264, which its renderer (``M20CameraRenderModule``) encodes."""

    config: M20CameraSimConfig
    color_image: Out[CompressedVideo]


def scaled_bitrate_bps(width: int, height: int, fps: float) -> int:
    """The real M20 encoder's bitrate (its driver's default bitrate at its default size and rate, 4 Mb/s at 720p30) scaled by pixels a second to a ``width`` x ``height`` stream at ``fps``, so each frame gets the bits the real one's does."""
    real = RockchipH264CamerasConfig.model_fields
    real_bitrate_bps: int = real["bitrate_bps"].default
    real_pixel_rate: float = real["width"].default * real["height"].default * real["fps"].default
    return round(real_bitrate_bps * width * height * fps / real_pixel_rate)


# H.264 encoders, the first one that opens here encodes: the GPU's (NVIDIA, Apple) before libx264 on the CPU.
H264Encoder = Literal["h264_nvenc", "h264_videotoolbox", "libx264"]
H264_ENCODERS: tuple[H264Encoder, ...] = get_args(H264Encoder)


class H264Settings(BaseModel):
    # Which encoder; None: the first of H264_ENCODERS this machine opens. Force libx264 to compare against the hardware's packets, or to spare a GPU that renders and encodes at its limit.
    encoder: H264Encoder | None = None
    # The stream's bitrate; None: the real encoder's for the frames' size and rate (scaled_bitrate_bps). Set it to match a real stream of another size or quality.
    bitrate_bps: int | None = Field(default=None, gt=0)
    # The real encoder's bps-max: its rate may peak at this share of the bitrate.
    peak_bitrate_ratio: float = Field(default=1.25, ge=1.0)
    # Frames per keyframe; None: one keyframe a second, as the real one's gop 30 at 30 fps.
    gop: int | None = Field(default=None, ge=1)
    # Encoder threads (0: the codec's own choice, 1.5 per core, which a 1080p stream needs to keep up; set 1 for a small stream, where they idle).
    threads: int = Field(default=0, ge=0)
    # libx264's speed preset: a slower one makes smaller packets for the same quality, at more CPU per frame.
    preset: str = "veryfast"
    # NVENC's preset, p1 (fastest) to p7 (smallest packets): raise it where the GPU has time to spare.
    nvenc_preset: str = "p1"
    # Each frame's packet sent as it is encoded (no lookahead or B-frames), as a live stream needs; False lets the encoder hold frames back for smaller packets.
    low_latency: bool = True


class H264Stream:
    """One camera's frames to H.264 packets at ``fps`` (rate control gives each frame the bitrate / fps), as the Rockchip encoder sends them."""

    def __init__(self, settings: H264Settings, fps: float) -> None:
        self._settings, self._fps = settings, fps
        self._codec: Any = None
        # The encoder that opened first, kept for the stream's later sizes.
        self.encoder = settings.encoder
        # Each frame still in the encoder, by pts: its stamp and frame_id, as its packet may leave on a later frame.
        self._pending: dict[int, tuple[float, str]] = {}
        # The first frame's stamp and the last pts (set when the codec opens), so each frame's pts is its time since the first.
        self._start_ts: float
        self._last_pts: int

    def _open(self, image: Image) -> Any:
        tried = []
        for encoder in (self.encoder,) if self.encoder else H264_ENCODERS:
            try:
                codec = self._codec_for(encoder, image)
                codec.open()
            except (av.FFmpegError, ValueError) as error:
                tried.append(f"{encoder}: {error}")
                continue
            if self.encoder is None:
                logger.info("H.264 encoder", encoder=encoder, unavailable=tried)
            self.encoder = encoder
            self._start_ts, self._last_pts = image.ts, -1
            return codec
        raise RuntimeError(f"no H.264 encoder opens: {tried}")

    def _codec_for(self, encoder: H264Encoder, image: Image) -> Any:
        settings = self._settings
        codec: Any = av.CodecContext.create(encoder, "w")
        codec.width, codec.height = image.width, image.height
        codec.pix_fmt = "yuv420p"
        bitrate_bps = settings.bitrate_bps or scaled_bitrate_bps(
            image.width, image.height, self._fps
        )
        codec.bit_rate = bitrate_bps
        codec.gop_size = settings.gop or max(1, round(self._fps))
        # Nanoseconds, the unit of the frames' stamps, so each pts is its frame's time.
        codec.time_base = Fraction(1, NS_PER_SECOND)
        # Without it the encoder takes the rate as 1 / time_base (1e9 fps) and gives each frame almost no bits.
        codec.framerate = Fraction(self._fps).limit_denominator(VIDEO_RATE_DENOMINATOR)
        codec.thread_count = settings.threads
        if settings.low_latency:
            codec.max_b_frames = 0
        # maxrate/bufsize hold the real encoder's near-constant rate, peaking at bps-max over a second.
        peak = str(round(bitrate_bps * settings.peak_bitrate_ratio))
        options = {"maxrate": peak, "bufsize": peak}
        # Each keyframe carries its SPS and PPS, so a viewer that joins late decodes from it (the hardware encoders' in-band headers do so).
        if encoder == "libx264":
            options |= {"preset": settings.preset, "repeat-headers": "1"}
            if settings.low_latency:
                options["tune"] = "zerolatency"
        elif encoder == "h264_nvenc":
            options |= {"preset": settings.nvenc_preset, "rc": "vbr"}
            if settings.low_latency:
                options |= {"tune": "ull", "zerolatency": "1", "delay": "0"}
        elif settings.low_latency:
            options["realtime"] = "1"
        codec.options = options
        return codec

    def _packets(self, packets: Any) -> list[CompressedVideo]:
        sent = []
        for packet in packets:
            ts, frame_id = self._pending.pop(packet.pts)
            sent.append(CompressedVideo(bytes(packet), format="h264", frame_id=frame_id, ts=ts))
        return sent

    def flush(self) -> list[CompressedVideo]:
        """The packets of every frame still in the encoder; the next frame opens a new stream."""
        if self._codec is None:
            return []
        packets = self._packets(self._codec.encode(None))
        self._codec = None
        return packets

    def encode(self, image: Image) -> list[CompressedVideo]:
        """The packets ``image`` lets out: its own, or (with lookahead) earlier frames'."""
        sent = []
        if self._codec is None or (self._codec.width, self._codec.height) != (
            image.width,
            image.height,
        ):
            sent = self.flush()
            self._codec = self._open(image)
        frame = av.VideoFrame.from_ndarray(image.to_rgb().as_numpy(), format="rgb24")
        # A frame stamped no later than the last still gets a later pts, as the encoder needs.
        frame.pts = max(self._last_pts + 1, round((image.ts - self._start_ts) * NS_PER_SECOND))
        self._last_pts = frame.pts
        self._pending[frame.pts] = (image.ts, image.frame_id)
        return sent + self._packets(self._codec.encode(frame))


class _H264Output:
    """A camera's color output that sends its frames as H.264, encoded on a worker of its own so the next render need not wait; a frame still waiting when a newer one comes is dropped (``dropped`` is called)."""

    def __init__(
        self,
        transport: Transport[CompressedVideo],
        stream: H264Stream,
        dropped: Callable[[], None],
        failed: Callable[[Exception], None],
    ) -> None:
        self._transport, self._stream = transport, stream
        self._dropped, self._failed = dropped, failed
        self._lock = threading.Lock()
        # The newest frame not yet encoded, and whether the worker is encoding: a frame either starts it or waits for it.
        self._waiting: Image | None = None
        self._busy = self._stopping = False
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="m20-h264")

    def publish(self, image: Image) -> None:
        with self._lock:
            if self._stopping:
                return
            if self._busy:
                if self._waiting is not None:
                    self._dropped()
                self._waiting = image
                return
            self._busy = True
        self._worker.submit(self._encode, image)

    def _encode(self, image: Image | None) -> None:
        # The frames that came while this one encoded, newest only, before the worker is free again.
        while image is not None:
            self._send(partial(self._stream.encode, image))
            with self._lock:
                image, self._waiting = self._waiting, None
                self._busy = image is not None

    def _send(self, encode: Callable[[], list[CompressedVideo]]) -> None:
        try:
            for packet in encode():
                self._transport.publish(packet)
        except Exception as error:
            self._failed(error)

    def stop(self) -> None:
        with self._lock:
            self._stopping = True
        self._worker.shutdown(wait=True)
        # Every frame sent: what the encoder still holds goes out last.
        self._send(self._stream.flush)
        self._transport.stop()


class M20CameraRenderConfig(CameraRenderConfig):
    # The Rockchip encoder's settings, which both cameras' streams share; each stream's rate is its camera's.
    h264: H264Settings = H264Settings()


class M20CameraRenderModule(CameraRenderModule):
    """sim2's camera renderer sending each M20 camera twin's color as H.264 on the twin's own output, as the real ``RockchipH264Cameras`` does: no raw frames leave it."""

    config: M20CameraRenderConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stats["dropped_encodes"] = 0

    def _bind(self, device_name: str, device: Any) -> None:
        super()._bind(device_name, device)
        with self._bindings_lock:
            # A stop while binding may have dropped it already.
            frame = self._frames.get(device_name)
            if frame is None:
                return
            color, depth, info = self._outputs[frame]
            if color is not None:
                stream = H264Stream(self.config.h264, self._cameras[frame].hz)
                encoded = _H264Output(
                    color, stream, lambda: self.count("dropped_encodes"), self._send_failed
                )
                # Published to and stopped as the transport it wraps.
                self._outputs[frame] = (cast("Transport[Any]", encoded), depth, info)

    def _send_failed(self, error: Exception) -> None:
        """An encoded frame not sent, logged once per new error."""
        with self._stats_lock:
            repeated = self._stats["error"] == repr(error)
            self._stats["error"] = repr(error)
            self._stats["publish_errors"] += 1
        if not repeated:
            logger.error("Camera frame not sent", error=repr(error))
