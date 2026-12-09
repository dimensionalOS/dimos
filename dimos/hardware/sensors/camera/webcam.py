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

import fcntl
from functools import cache
import glob
import os
from pathlib import Path
import struct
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

_VIDIOC_ENUM_FMT = 0xC0405602
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1


def _enum_v4l2_fourccs(device_path: str) -> list[str]:
    fourccs: list[str] = []
    try:
        fd = os.open(device_path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return fourccs
    try:
        for index in range(16):
            buf = bytearray(
                struct.pack("=III32sII12s", index, _V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, b"", 0, 0, b"")
            )
            try:
                fcntl.ioctl(fd, _VIDIOC_ENUM_FMT, buf)
            except OSError:
                break
            _, _, _, _, pixfmt, _, _ = struct.unpack("=III32sII12s", buf)
            fourccs.append(pixfmt.to_bytes(4, "little").decode("latin1").strip())
    finally:
        os.close(fd)
    return fourccs


def _usb_serial_for_video_sysfs(sys_video_dir: str) -> str | None:
    dev_link = Path(sys_video_dir) / "device"
    if not dev_link.exists():
        return None
    cur = Path(os.path.realpath(dev_link))
    for _ in range(5):
        serial_file = cur / "serial"
        if serial_file.is_file():
            try:
                return serial_file.read_text(encoding="utf-8", errors="ignore").strip()
            except OSError:
                return None
        if cur.parent == cur:
            break
        cur = cur.parent
    return None


def resolve_v4l2_rgb_device(
    usb_serial: str | None = None,
    preferred_fourcc: str = "MJPG",
) -> str:
    """Locate a V4L2 RGB capture ``/dev/videoN`` node supporting MJPG or YUYV.

    Args:
        usb_serial: Optional USB serial number to match in sysfs so multi-node
            RGB-D cameras (such as Orbbec Gemini) pick the RGB UVC node rather
            than depth or IR interfaces.
        preferred_fourcc: Four-character pixel format preferred when choosing
            among matching V4L2 capture nodes.

    Raises:
        RuntimeError: If no matching RGB V4L2 capture node is found.
    """
    candidates: list[tuple[int, str, list[str]]] = []
    serial_filter = usb_serial.strip() if usb_serial else ""
    for sys_dir in sorted(glob.glob("/sys/class/video4linux/video*")):
        vname = os.path.basename(sys_dir)
        try:
            vnum = int(vname.removeprefix("video"))
        except ValueError:
            continue
        if serial_filter and _usb_serial_for_video_sysfs(sys_dir) != serial_filter:
            continue
        dev_path = f"/dev/{vname}"
        fourccs = _enum_v4l2_fourccs(dev_path)
        if any(fmt in fourccs for fmt in (preferred_fourcc, "MJPG", "YUYV")):
            candidates.append((vnum, dev_path, fourccs))

    if not candidates:
        detail = f" for USB serial {serial_filter!r}" if serial_filter else ""
        raise RuntimeError(f"Could not find an RGB V4L2 video node (MJPG/YUYV){detail}")

    ordered = sorted(candidates, key=lambda item: item[0])
    for _, dev_path, fourccs in ordered:
        if preferred_fourcc in fourccs:
            return dev_path
    return ordered[0][1]


def _parse_camera_device(value: Any) -> Any:
    if isinstance(value, str):
        try:
            return int(value)
        except ValueError:
            pass
    return value


CameraDevice = Annotated[int | str, BeforeValidator(_parse_camera_device)]


class WebcamConfig(CameraConfig):
    camera_index: CameraDevice = 0  # Index, "auto", or device path such as /dev/v4l/by-id/...
    usb_serial: str | None = None
    fourcc: str | None = Field(default=None, min_length=4, max_length=4)
    buffer_size: int | None = Field(default=None, ge=1)
    width: int = 640
    height: int = 480
    fps: float = 15.0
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
        if sys.platform == "linux" and (self.config.usb_serial is not None or device == "auto"):
            device = resolve_v4l2_rgb_device(
                self.config.usb_serial,
                preferred_fourcc=self.config.fourcc or "MJPG",
            )
        backend = cv2.CAP_ANY
        if sys.platform == "linux" and isinstance(device, str) and device.startswith("/dev/"):
            backend = cv2.CAP_V4L2
        self._capture = cv2.VideoCapture(device, backend)  # type: ignore[assignment]
        if not self._capture.isOpened():  # type: ignore[attr-defined]
            raise RuntimeError(f"Failed to open camera {device}")

        # Set camera properties
        if self.config.fourcc is not None:
            self._capture.set(  # type: ignore[attr-defined]
                cv2.CAP_PROP_FOURCC, cv2.VideoWriter.fourcc(*self.config.fourcc)
            )
        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.config.width)  # type: ignore[attr-defined]
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config.height)  # type: ignore[attr-defined]
        if self.config.fps > 0:
            self._capture.set(cv2.CAP_PROP_FPS, self.config.fps)  # type: ignore[attr-defined]
        if self.config.buffer_size is not None:
            self._capture.set(cv2.CAP_PROP_BUFFERSIZE, self.config.buffer_size)  # type: ignore[attr-defined]
        logger.info(
            "Webcam %s requested %.1fHz %dx%d; negotiated %.1fHz %dx%d",
            device,
            self.config.fps,
            self.config.width,
            self.config.height,
            self._capture.get(cv2.CAP_PROP_FPS),  # type: ignore[attr-defined]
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
        """Capture frames at the configured frequency"""
        frame_interval = 0.0 if self.config.fps <= 0 else 1.0 / self.config.fps
        next_frame_time = time.time()

        while self._capture and not self._stop_event.is_set():
            image = self.capture_frame()

            # Emit the image to the observer only if not stopping
            if self._observer and not self._stop_event.is_set():
                self._observer.on_next(image)

            # Wait for next frame time or until stopped
            if frame_interval <= 0:
                continue
            next_frame_time += frame_interval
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
