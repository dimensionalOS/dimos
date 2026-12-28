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

"""Compressed RTSP camera relay for the Deep Robotics M20."""

from importlib import import_module
import threading
import time
from typing import Any

from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.deeprobotics.m20.constants import (
    FRONT_CAMERA_RTSP_URL,
    FRONT_CAMERA_XYZ,
    REAR_CAMERA_RTSP_URL,
    REAR_CAMERA_XYZ,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_OPTICAL_ROT = Quaternion(-0.5, 0.5, -0.5, 0.5)


# The image width the focal length is calibrated at; a camera at another width scales it by width / this.
FOCAL_REFERENCE_WIDTH_PX = 1280


def _camera_info(width: int, height: int, focal_length_1280_px: float, frame_id: str) -> CameraInfo:
    """Intrinsics scaled from a focal length measured on 1280 px wide images to this image size."""
    focal_length = focal_length_1280_px * width / FOCAL_REFERENCE_WIDTH_PX
    return CameraInfo.from_intrinsics(
        fx=focal_length,
        fy=focal_length,
        cx=width * 0.5,
        cy=height * 0.5,
        width=width,
        height=height,
        frame_id=frame_id,
    )


class M20CameraRelayConfig(ModuleConfig):
    """Frame ids, image size and retry timing for the M20's vendor RTSP cameras."""

    base_frame_id: str = "base_link"
    front_camera_frame_id: str = "front_camera_link"
    front_camera_optical_frame_id: str = "front_camera_optical"
    rear_camera_frame_id: str = "rear_camera_link"
    rear_camera_optical_frame_id: str = "rear_camera_optical"
    # the size the vendor's push_video.sh asks the cameras for (they can do up to 1920x1080)
    camera_width: int = Field(default=800, gt=0)
    camera_height: int = Field(default=600, gt=0)
    # the provisional M20/Whale calibration's focal length on 1280 px wide images; replace it with a real calibration
    focal_length_1280_px: float = Field(default=607.0, gt=0.0)
    # how often the fixed camera transforms and intrinsics are republished for subscribers that join late
    metadata_period_s: float = Field(default=1.0, gt=0.0)
    # how long opening or reading the RTSP stream may stall before it counts as dropped
    rtsp_timeout_s: float = Field(default=1.0, gt=0.0)
    # How long to wait before retrying a dropped RTSP connection.
    reconnect_retry_s: float = Field(default=2.0, gt=0.0)


class M20CameraRelay(Module):
    """Relay both vendor RTSP cameras as compressed H.265 streams."""

    config: M20CameraRelayConfig

    front_camera: Out[CompressedVideo]
    rear_camera: Out[CompressedVideo]
    front_camera_info: Out[CameraInfo]
    rear_camera_info: Out[CameraInfo]
    tf: Out[TFMessage]

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        try:
            import_module("av")
        except ImportError as exc:
            raise ImportError(
                f"PyAV unavailable, so the M20 cameras can't be relayed: {exc}. "
                "Install it with: pip install dimos-robots, or uv sync in a checkout."
            ) from exc

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = threading.Event()
        self._threads: list[threading.Thread] = []
        self._front_camera_info = _camera_info(
            self.config.camera_width,
            self.config.camera_height,
            self.config.focal_length_1280_px,
            self.config.front_camera_optical_frame_id,
        )
        self._rear_camera_info = _camera_info(
            self.config.camera_width,
            self.config.camera_height,
            self.config.focal_length_1280_px,
            self.config.rear_camera_optical_frame_id,
        )

    @rpc
    def start(self) -> None:
        super().start()
        self._stop_event.clear()
        streams = (
            (FRONT_CAMERA_RTSP_URL, self.front_camera, "m20_front_camera"),
            (REAR_CAMERA_RTSP_URL, self.rear_camera, "m20_rear_camera"),
        )
        relay_threads = [
            threading.Thread(
                target=self._relay,
                args=stream,
                name=f"{stream[2]}-rtsp",
                daemon=True,
            )
            for stream in streams
        ]
        self._threads = [
            threading.Thread(
                target=self._publish_camera_metadata,
                name="m20-camera-metadata",
                daemon=True,
            ),
            *relay_threads,
        ]
        for thread in self._threads:
            thread.start()

    def _publish_camera_metadata(self) -> None:
        while not self._stop_event.is_set():
            try:
                self._publish_metadata_once(time.time())
            except Exception:
                # a publish that fails (e.g. the router is down) is retried on the next tick
                logger.exception("M20 camera metadata publish failed")
            self._stop_event.wait(self.config.metadata_period_s)

    def _publish_metadata_once(self, now: float) -> None:
        self.tf.publish(
            TFMessage(
                Transform(
                    translation=Vector3(*FRONT_CAMERA_XYZ),
                    frame_id=self.config.base_frame_id,
                    child_frame_id=self.config.front_camera_frame_id,
                    ts=now,
                ),
                Transform(
                    rotation=_OPTICAL_ROT,
                    frame_id=self.config.front_camera_frame_id,
                    child_frame_id=self.config.front_camera_optical_frame_id,
                    ts=now,
                ),
                Transform(
                    translation=Vector3(*REAR_CAMERA_XYZ),
                    rotation=Quaternion(0.0, 0.0, 1.0, 0.0),
                    frame_id=self.config.base_frame_id,
                    child_frame_id=self.config.rear_camera_frame_id,
                    ts=now,
                ),
                Transform(
                    rotation=_OPTICAL_ROT,
                    frame_id=self.config.rear_camera_frame_id,
                    child_frame_id=self.config.rear_camera_optical_frame_id,
                    ts=now,
                ),
            )
        )
        self.front_camera_info.publish(self._front_camera_info.with_ts(now))
        self.rear_camera_info.publish(self._rear_camera_info.with_ts(now))

    def _relay(self, url: str, output: Out[CompressedVideo], camera_name: str) -> None:
        import av

        unavailable = False
        while not self._stop_event.is_set():
            try:
                with av.open(
                    url,
                    options={"rtsp_transport": "tcp", "fflags": "nobuffer"},
                    timeout=(self.config.rtsp_timeout_s, self.config.rtsp_timeout_s),
                ) as container:
                    video = container.streams.video[0]
                    if video.codec_context.name != "hevc":
                        raise ValueError(f"expected H.265, got {video.codec_context.name}")
                    logger.info("M20 camera stream connected", camera=camera_name)
                    unavailable = False
                    for packet in container.demux(video):
                        if self._stop_event.is_set():
                            return
                        # Publishing only IDRs (the vendor emits one about every other frame) keeps every Zenoh sample independently decodable.
                        if not packet.size or packet.is_corrupt or not packet.is_keyframe:
                            continue
                        output.publish(
                            CompressedVideo(
                                bytes(packet),
                                format="h265",
                                frame_id="",
                                ts=time.time(),
                            )
                        )
            except (av.FFmpegError, IndexError, ValueError) as exc:
                # Warn once per outage; the retries after that go to debug
                (logger.debug if unavailable else logger.warning)(
                    "M20 camera stream unavailable",
                    camera=camera_name,
                    error=str(exc),
                )
                unavailable = True
                self._stop_event.wait(self.config.reconnect_retry_s)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        # no limit: the relays' reads time out after rtsp_timeout_s, so they always see the stop
        for thread in self._threads:
            thread.join()
        self._threads.clear()
        super().stop()
