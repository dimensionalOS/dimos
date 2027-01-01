# Copyright 2026-2027 Dimensional Inc.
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

"""Decode vendor M20 ``front_camera`` packets into graph ``color_image`` frames."""

from __future__ import annotations

import threading

from reactivex.abc import DisposableBase
from reactivex.disposable import Disposable
from reactivex.subject import Subject

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo, decode_video
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

FRONT_CAMERA_OPTICAL = "front_camera_optical"


class FrontCameraDecoderConfig(ModuleConfig):
    optical_frame: str = FRONT_CAMERA_OPTICAL


class FrontCameraDecoder(Module):
    """Turn keyframe ``CompressedVideo`` on ``front_camera`` into RGB ``color_image``.

    Vendor M20 packets are independent h265 keyframes and often arrive with an
    empty ``frame_id``. Each decoded frame is published as ``front_camera_optical``.
    """

    config: FrontCameraDecoderConfig

    front_camera: In[CompressedVideo]
    color_image: Out[Image]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._stopped = threading.Event()
        self._packets: Subject[CompressedVideo] | None = None
        self._decode_sub: DisposableBase | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._stopped.clear()
        self._start_decoder()
        self.register_disposable(Disposable(self.front_camera.subscribe(self._on_packet)))

    @rpc
    def stop(self) -> None:
        self._stopped.set()
        with self._lock:
            packets = self._packets
            self._packets = None
            sub = self._decode_sub
            self._decode_sub = None
        if packets is not None:
            packets.on_completed()
        if sub is not None:
            sub.dispose()
        super().stop()

    def decode_packet(self, packet: CompressedVideo) -> None:
        """Decode one packet. Tests call this without starting transports."""
        if self._stopped.is_set():
            return
        if self._packets is None:
            self._start_decoder()
        self._on_packet(packet)

    def _start_decoder(self) -> None:
        if self._stopped.is_set():
            return
        packets: Subject[CompressedVideo] = Subject()
        decoded = decode_video(keyframes_only=True, image_format=ImageFormat.RGB)(packets)
        sub = decoded.subscribe(self._publish_color, self._on_decode_error)
        previous: DisposableBase | None
        accepted = False
        with self._lock:
            if self._stopped.is_set():
                previous = None
                self._packets = None
            else:
                previous = self._decode_sub
                self._packets = packets
                self._decode_sub = sub
                accepted = True
        if previous is not None:
            previous.dispose()
        if not accepted:
            sub.dispose()
            packets.on_completed()

    def _on_decode_error(self, error: Exception) -> None:
        if self._stopped.is_set():
            return
        logger.error("front camera decode failed: %s", error)
        with self._lock:
            packets = self._packets
            self._packets = None
        if packets is not None:
            try:
                packets.on_completed()
            except Exception:
                logger.exception("front camera decoder shutdown failed")
        self._start_decoder()

    def _on_packet(self, packet: CompressedVideo) -> None:
        if self._stopped.is_set():
            return
        packets = self._packets
        if packets is None:
            self._start_decoder()
            packets = self._packets
        if packets is None or self._stopped.is_set():
            return
        try:
            packets.on_next(packet)
        except Exception:
            logger.exception("front camera decode failed")
            self._on_decode_error(Exception("front camera decode failed"))

    def _publish_color(self, image: Image) -> None:
        if self._stopped.is_set():
            return
        image.frame_id = self.config.optical_frame
        self.color_image.publish(image)
