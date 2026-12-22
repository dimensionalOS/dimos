# Copyright 2025-2026 Dimensional Inc.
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

from functools import cache
import sys
import threading
import time
from typing import Annotated, Any, Literal

from pydantic import BeforeValidator, Field
from reactivex import create
from reactivex.observable import Observable

from dimos.hardware.sensors.camera.spec import CameraConfig, CameraHardware
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.utils.logging_config import setup_logger
from dimos.utils.reactive import backpressure

logger = setup_logger()


def _parse_camera_device(value: Any) -> Any:
    if isinstance(value, str):
        if not value.strip():
            raise ValueError("camera_index requires a device index or a non-empty device path")
        try:
            return int(value)
        except ValueError:
            pass
    return value


CameraDevice = Annotated[int | str, BeforeValidator(_parse_camera_device)]


class WebcamConfig(CameraConfig):
    camera_index: CameraDevice = 0  # Index or device path such as /dev/v4l/by-id/...
    width: int = 640
    height: int = 480
    fps: float = 15.0
    buffer_size: int | None = 1  # Minimal V4L2 ring buffer to avoid multi-frame stale lag
    camera_info: CameraInfo = Field(default_factory=CameraInfo)
    frame_id_prefix: str | None = None
    stereo_slice: Literal["left", "right"] | None = None  # For stereo cameras


class Webcam(CameraHardware):
    config: WebcamConfig

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._capture = None
        self._capture_thread = None
        self._stop_event = threading.Event()
        self._observer = None
        self._emitted_size: tuple[int, int] | None = None
        self._v4l2_backend = False
        self._negotiated_fps = 0.0

    @cache
    def image_stream(self) -> Observable[Image]:
        """Create an observable that starts/stops camera on subscription"""

        def subscribe(observer, scheduler=None):  # type: ignore[no-untyped-def]
            # Store the observer so emit() can use it
            self._observer = observer

            # Start the camera when someone subscribes
            try:
                self.start()  # type: ignore[no-untyped-call]
            except Exception as e:
                observer.on_error(e)
                return

            # Return a dispose function to stop camera when unsubscribed
            def dispose() -> None:
                self._observer = None
                self.stop()

            return dispose

        return backpressure(create(subscribe))

    def start(self):  # type: ignore[no-untyped-def]
        import cv2

        if self._capture_thread and self._capture_thread.is_alive():
            return

        # Device paths otherwise let FFmpeg open the camera, which cannot apply
        # the requested capture dimensions and frame rate through set().
        device = self.config.camera_index
        backend = cv2.CAP_ANY
        if sys.platform == "linux" and isinstance(device, str) and device.startswith("/dev/"):
            backend = cv2.CAP_V4L2
        self._capture = cv2.VideoCapture(device, backend)  # type: ignore[assignment]
        if not self._capture.isOpened():  # type: ignore[attr-defined]
            raise RuntimeError(f"Failed to open camera {self.config.camera_index}")

        # Set camera properties
        self._v4l2_backend = backend == cv2.CAP_V4L2
        if (
            self._v4l2_backend
            and self.config.buffer_size is not None
            and self.config.buffer_size > 0
        ):
            self._capture.set(cv2.CAP_PROP_BUFFERSIZE, self.config.buffer_size)  # type: ignore[attr-defined]
        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.width)  # type: ignore[attr-defined]
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.height)  # type: ignore[attr-defined]
        if self.config.fps > 0:
            self._capture.set(cv2.CAP_PROP_FPS, self.config.fps)  # type: ignore[attr-defined]
        negotiated_fps = self._capture.get(cv2.CAP_PROP_FPS)  # type: ignore[attr-defined]
        self._negotiated_fps = (
            float(negotiated_fps) if isinstance(negotiated_fps, (int, float)) else 0.0
        )
        logger.info(
            "Webcam %s requested %.1fHz %dx%d; negotiated %.1fHz %dx%d",
            self.config.camera_index,
            self.config.fps,
            self.config.width,
            self.config.height,
            negotiated_fps,
            round(self._capture.get(cv2.CAP_PROP_FRAME_WIDTH)),  # type: ignore[attr-defined]
            round(self._capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),  # type: ignore[attr-defined]
        )

        # Clear stop event and start the capture thread
        self._stop_event.clear()
        self._capture_thread = threading.Thread(target=self._capture_loop, daemon=True)  # type: ignore[assignment]
        self._capture_thread.start()  # type: ignore[attr-defined]

    def stop(self) -> None:
        """Stop capturing frames"""
        # Signal thread to stop
        self._stop_event.set()

        # Wait for thread to finish
        if self._capture_thread and self._capture_thread.is_alive():
            timeout = 0.1 if self.config.fps <= 0 else (1.0 / self.config.fps) + 0.1
            self._capture_thread.join(timeout=timeout)

        # Release the capture
        if self._capture:
            self._capture.release()
            self._capture = None

    def _frame(self, frame: str):  # type: ignore[no-untyped-def]
        if not self.config.frame_id_prefix:
            return frame
        else:
            return f"{self.config.frame_id_prefix}/{frame}"

    def capture_frame(self) -> Image:
        # Read frame
        import cv2

        ret, frame = self._capture.read()  # type: ignore[attr-defined]
        acquired_at = time.time()
        if not ret:
            raise RuntimeError(f"Failed to read frame from camera {self.config.camera_index}")

        # Convert BGR to RGB (OpenCV uses BGR by default)
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        # Create Image message
        # Using Image.from_numpy() since it's designed for numpy arrays
        # Setting format to RGB since we converted from BGR->RGB above
        image = Image.from_numpy(
            frame_rgb,
            format=ImageFormat.RGB,  # We converted to RGB above
            frame_id=self._frame("camera_optical"),  # Standard frame ID for camera images
            ts=acquired_at,
        )

        if self.config.stereo_slice in ("left", "right"):
            half_width = image.width // 2
            if self.config.stereo_slice == "left":
                image = image.crop(0, 0, half_width, image.height)
            else:
                image = image.crop(half_width, 0, half_width, image.height)

        self._emitted_size = (image.width, image.height)
        return image

    def _capture_loop(self) -> None:
        """Capture frames at the configured frequency without building a stale V4L2 queue."""
        frame_interval = 0.0 if self.config.fps <= 0 else 1.0 / self.config.fps
        # When V4L2 hardware VSYNC already runs at (or below) the requested fps, sleeping on top of
        # capture.read() drifts behind hardware VSYNC and permanently fills the driver ring buffer.
        vsync_paced = (
            self._v4l2_backend
            and self.config.fps > 0
            and 0.0 < self._negotiated_fps <= self.config.fps * 1.05
        )
        next_frame_time = time.time()

        while self._capture and not self._stop_event.is_set():
            image = self.capture_frame()

            # Emit the image to the observer only if not stopping
            if self._observer and not self._stop_event.is_set():
                self._observer.on_next(image)

            # Wait for next frame time or until stopped
            if frame_interval <= 0 or vsync_paced:
                continue
            next_frame_time += frame_interval
            if self._v4l2_backend:
                # Hardware runs faster than target fps: drain intermediate frames with grab()
                # rather than sleeping so the next read() returns the freshest frame, not a queued one.
                while not self._stop_event.is_set() and time.time() < next_frame_time:
                    if not self._capture.grab():  # type: ignore[attr-defined]
                        break
                if time.time() - next_frame_time > frame_interval:
                    next_frame_time = time.time()
                continue
            sleep_time = next_frame_time - time.time()
            if sleep_time > 0:
                # Use event.wait so we can be interrupted by stop
                if self._stop_event.wait(timeout=sleep_time):
                    break  # Stop was requested
            else:
                # We're running behind, reset timing
                next_frame_time = time.time()

    @property
    def camera_info(self) -> CameraInfo:
        info = self.config.camera_info
        if info.width and info.height and info.K[0] > 0 and info.K[4] > 0:
            return info
        # No intrinsics configured: a nominal pinhole so the image still renders.
        # Sized from the frames actually emitted (the stereo slice halves them).
        if self._emitted_size is not None:
            width, height = self._emitted_size
        else:
            width = self.config.width // 2 if self.config.stereo_slice else self.config.width
            height = self.config.height
        return CameraInfo.from_fov(
            60.0, width, height, axis="horizontal", frame_id=self._frame("camera_optical")
        )

    def emit(self, image: Image) -> None: ...
