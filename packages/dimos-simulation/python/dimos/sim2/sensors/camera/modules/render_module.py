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

"""One rendering worker serves camera devices through their existing output transports."""

from collections.abc import Callable
import threading
import time
from typing import Any

import numpy as np
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module_events import ModuleEvent
from dimos.core.stream import Transport
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.publication import PublicationRate, PublicationRateConfig
from dimos.sim2.sensors.camera.config import NO_COLOR, NO_DEPTH, CameraConfig, CameraRenderer
from dimos.sim2.sensors.poses import PoseSensorConfig, _PoseSensorModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import measured_ns
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# A device's color (Image or CompressedImage, as it declares it), depth and CameraInfo transports; None for an image its sensor lacks.
_Outputs = tuple[Transport[Any] | None, Transport[Image] | None, Transport[CameraInfo]]
_PORTS = ("color_image", "depth_image", "camera_info")


class CameraRenderConfig(PoseSensorConfig):
    renderer: Callable[[], CameraRenderer]
    cameras: tuple[str, ...]
    # Whether the renderer draws each camera's lens distortion: camera_info carries it only then, else the pinhole it draws (MuJoCo has no lens distortion).
    draws_distortion: bool = False
    # When a camera's frame rate counts as too low: lengthen the window or lower the fraction for a renderer whose frame time varies.
    publication: PublicationRateConfig = PublicationRateConfig()


class CameraRenderModule(_PoseSensorModule):
    """Receive WorldState once, render due cameras together, publish without an image relay."""

    config: CameraRenderConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stats["stale_images"] = 0
        self._stats["publish_errors"] = 0
        self._cameras: dict[str, CameraConfig] = {}
        self._loaded: tuple[CameraConfig, ...] = ()
        # A pipelined renderer's request still being drawn: its sample's stamp and cameras, sent with the images the next render hands back.
        self._drawing: tuple[float, tuple[str, ...]] | None = None
        self._sampling: dict[str, Acquisition] = {}
        self._counts: dict[str, int] = {}
        self._publication_rates: dict[str, PublicationRate] = {}
        self._outputs: dict[str, _Outputs] = {}
        self._jpeg_quality: dict[str, int | None] = {}
        # Each served device's camera frame, its RPC client (None while it is not running), and the devices to read again before the next frame.
        self._frames: dict[str, str] = {}
        self._devices: dict[str, Any] = {}
        self._rebinds: set[str] = set()
        self._devices_lock = threading.Lock()
        # Held while a binding is installed or dropped: stop() may drop them all while startup is still binding.
        self._bindings_lock = threading.Lock()

    def _configure(self, modules: list[Any]) -> None:
        """Resolve camera RPCs from discovery after every device has started."""
        if self._thread is not None:
            return
        if not self.config.cameras or len(set(self.config.cameras)) != len(self.config.cameras):
            raise ValueError("renderer requires a nonempty list of unique camera module names")
        self.register_disposable(Disposable(self._unbind_all))
        devices = {}
        for requested in self.config.cameras:
            device_name = (
                requested.lstrip("/")
                if requested.startswith("/")
                else "/".join(filter(None, (self.namespace, requested)))
            )
            matches = [module for module in modules if module.instance_name == device_name]
            if len(matches) != 1 or "camera_config" not in matches[0].rpcs:
                raise ValueError(f"no camera device named {device_name!r}")
            devices[device_name] = matches[0]
            self._bind(device_name, matches[0])
        if self._done.is_set():
            # stop() ran while these were bound, so it may have missed some.
            self._unbind_all()
            return
        with self._devices_lock:
            self._devices = devices
        self.watch_modules(self._on_device_event)
        super()._configure(modules)

    def _bind(self, device_name: str, device: Any) -> None:
        """Serve ``device``'s camera on the transports it has now."""
        camera: CameraConfig = device.camera_config(
            self.config.instance_name or type(self).__name__
        )
        jpeg_quality: int | None = device.jpeg_quality()
        outputs = {port.name: port.transport for port in device.get_stream_descriptors()}
        for port, has in (("color_image", camera.color), ("depth_image", camera.depth)):
            if has != (port in outputs):
                raise ValueError(
                    f"camera {device_name}: a device publishes {port} exactly when its sensor has that image"
                )
        previous = self._frames.get(device_name)
        if camera.frame_id != previous and camera.frame_id in self._outputs:
            raise ValueError(f"duplicate camera frame: {camera.frame_id}")
        built: list[Transport[Any] | None] = []
        try:
            for port, has in (("color_image", camera.color), ("depth_image", camera.depth)):
                built.append(outputs[port].build() if has else None)
            camera_info = outputs["camera_info"].build()
        except BaseException:
            _stop(built)
            raise
        color_image, depth_image = built
        frame = camera.frame_id
        with self._bindings_lock:
            # A rebind at the same frame and rate (new transports, a restarted device) keeps its schedule and rate check.
            same_rate = frame == previous and self._cameras[frame].hz == camera.hz
            sampling = self._sampling[frame] if same_rate else Acquisition(camera.hz)
            rate = self._publication_rates.pop(frame) if same_rate else None
            self._unbind_locked(device_name)
            self._frames[device_name] = frame
            self._cameras[frame] = camera
            self._jpeg_quality[frame] = jpeg_quality
            self._sampling[frame] = sampling
            self._counts.setdefault(frame, 0)
            self._publication_rates[frame] = rate or PublicationRate(
                self,
                f"{device_name}: " + ", ".join(p for p in _PORTS if p in outputs),
                camera.hz,
                self.config.publication,
            )
            self._outputs[frame] = (color_image, depth_image, camera_info)

    def _unbind(self, device_name: str) -> None:
        """Stop serving ``device_name``'s camera."""
        with self._bindings_lock:
            self._unbind_locked(device_name)

    def _unbind_locked(self, device_name: str) -> None:
        frame = self._frames.pop(device_name, None)
        if frame is None:
            return
        del self._cameras[frame], self._sampling[frame], self._jpeg_quality[frame]
        self._publication_rates.pop(frame, None)
        _stop(self._outputs.pop(frame))

    def _unbind_all(self) -> None:
        with self._bindings_lock:
            for device_name in list(self._frames):
                self._unbind_locked(device_name)

    def _on_device_event(self, event: ModuleEvent) -> None:
        with self._devices_lock:
            if event.name not in self._devices:
                return
            if event.gone:
                self._devices[event.name] = None
            elif event.event == "module_started":
                # Always read again: a quick restart's start can come without the old one's stop.
                self._devices[event.name] = self.module_client(event)
            else:
                return
            self._rebinds.add(event.name)

    @rpc
    def rebind_camera(self, device_name: str) -> None:
        """Read ``device_name``'s camera and transports again before the next frame, as after they change."""
        with self._devices_lock:
            if self._devices.get(device_name) is not None:
                self._rebinds.add(device_name)

    def _apply_rebinds(self) -> None:
        """On the worker: drop stopped devices, serve restarted or rewired ones as they are now, reloading the scene for a changed camera."""
        with self._devices_lock:
            pending = {name: self._devices[name] for name in self._rebinds}
            self._rebinds.clear()
        for device_name, device in pending.items():
            if device is None:
                self._unbind(device_name)
                continue
            try:
                # The new binding replaces the old only once it is built, so a failed one keeps the camera served as it was.
                self._bind(device_name, device)
            except Exception as error:
                self._report_unserved(device_name, error)
        changed = {
            device_name
            for device_name, frame in self._frames.items()
            if self._cameras[frame] not in self._loaded
        }
        if not changed:
            return
        self.renderer.close()
        try:
            self.open_sensor(self._scene)
        except Exception as error:
            # The changed cameras could not load: the others keep rendering without them.
            for device_name in changed:
                self._unbind(device_name)
                self._report_unserved(device_name, error)
            self.renderer.close()
            self.open_sensor(self._scene)

    def _report_unserved(self, device_name: str, error: Exception) -> None:
        logger.error("Camera device could not be served", camera=device_name, error=repr(error))
        with self._stats_lock:
            self._stats["error"] = repr(error)

    @rpc
    def build(self) -> None:
        super().build()
        # A renderer whose worker is compiled (usdcam's) builds it here, before start, not when its cameras first load.
        if (build := getattr(self.config.renderer(), "build", None)) is not None:
            build()

    def open_sensor(self, scene: UsdModel) -> None:
        self.renderer = self.config.renderer()
        # A frame the closed renderer was still drawing is dropped with it.
        self._drawing = None
        if self._done.is_set():
            return
        cameras = tuple(self._cameras.values())
        self._loaded = ()
        # With every camera dropped there is nothing to load until one is served again.
        if cameras:
            try:
                self.renderer.load(scene, cameras)
            except Exception:
                self.renderer.close()
                raise
        self._loaded = cameras
        with self._stats_lock:
            self._stats["cameras"] = len(cameras)
            self._stats["scene_loads"] = self._stats.get("scene_loads", 0) + 1

    def _fresh(
        self, names: tuple[str, ...], acquired: float, *, frames_late: int = 0
    ) -> tuple[str, ...]:
        """Check both sides of GPU work. Pipeline startup can consume a whole period; a pipelined renderer's image is ``frames_late`` periods older by design."""
        age = abs(time.time() - acquired)
        fresh: list[str] = []
        for name in names:
            camera = self._cameras[name]
            tolerance = camera.stamp_tolerance
            if age <= (1 / camera.hz if tolerance is None else tolerance) + frames_late / camera.hz:
                fresh.append(name)
            else:
                self.count("stale_images")
        return tuple(fresh)

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        if self._rebinds:
            self._apply_rebinds()
        for rate in self._publication_rates.values():
            rate.received()
        if not latest:
            return
        due = tuple(
            name for name, schedule in self._sampling.items() if schedule.due(sample.header)
        )
        if not due:
            return
        stamp = measured_ns(sample) / NS_PER_SECOND
        due = self._fresh(due, stamp)
        if not due:
            return
        started = time.monotonic()
        images = self.renderer.render(sample, due)
        elapsed = time.monotonic() - started
        with self._stats_lock:
            self._stats["batch_s"] = elapsed
            self._stats["batches"] = self._stats.get("batches", 0) + 1
        if elapsed > min(1 / self._cameras[name].hz for name in due):
            self.count("overruns")
        frames_late = 0
        if getattr(self.renderer, "pipelined", False) is True:
            # A pipelined renderer hands back the request before this one: its images go out stamped with that request's sample, whose poses drew them.
            (stamp, due), self._drawing = self._drawing or (stamp, ()), (stamp, due)
            frames_late = 1
        if set(images) != set(due):
            raise ValueError("renderer must return exactly the requested cameras")
        for name in due:
            # Each camera is checked as it is sent: shutdown may have begun, and encoding earlier cameras takes time.
            if self._done.is_set():
                return
            # A pipelined frame's camera may have been dropped since it was requested.
            if name not in self._cameras or not self._fresh(
                (name,), stamp, frames_late=frames_late
            ):
                continue
            try:
                self._publish(name, *images[name], stamp)
            except Exception as error:
                # One camera's output failing (a transport that cannot connect) leaves the others served; each new error is logged once.
                with self._stats_lock:
                    repeated = self._stats["error"] == repr(error)
                    self._stats["error"] = repr(error)
                    self._stats["publish_errors"] += 1
                if not repeated:
                    logger.error("Camera frame not sent", camera=name, error=repr(error))

    def _publish(self, name: str, rgb: Any, depth: Any, stamp: float) -> None:
        camera = self._cameras[name]
        color_image, depth_image, camera_info = self._outputs[name]
        if any(
            output is not None
            and (
                image.shape != (camera.height, camera.width, *empty.shape[2:])
                or image.dtype != empty.dtype
            )
            for output, image, empty in (
                (color_image, rgb, NO_COLOR),
                (depth_image, depth, NO_DEPTH),
            )
        ):
            raise ValueError(f"renderer returned invalid image dimensions or dtypes for {name}")
        # Counted before it is sent, so a device's statistics include a frame its subscribers have.
        with self._stats_lock:
            self._counts[name] += 1
            self._stats["acquisitions"] += 1
        if color_image is not None:
            color = Image.from_numpy(rgb, ImageFormat.RGB, camera.frame_id, stamp)
            quality = self._jpeg_quality[name]
            color_image.publish(
                color if quality is None else CompressedImage.from_image(color, quality=quality)
            )
        if depth_image is not None:
            depth = np.where(
                np.isfinite(depth) & (depth >= camera.min_depth_m) & (depth <= camera.max_depth_m),
                depth,
                0,
            ).astype(np.float32, copy=False)
            depth_image.publish(Image.from_numpy(depth, ImageFormat.DEPTH, camera.frame_id, stamp))
        drawn = self.config.draws_distortion
        camera_info.publish(
            CameraInfo(
                width=camera.width,
                height=camera.height,
                distortion_model=camera.distortion_model if drawn else "plumb_bob",
                D=list(camera.distortion) if drawn else [0.0] * 5,
                K=[camera.fx, 0, camera.cx, 0, camera.fy, camera.cy, 0, 0, 1],
                R=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                P=[camera.fx, 0, camera.cx, 0, 0, camera.fy, camera.cy, 0, 0, 0, 1.0, 0],
                frame_id=camera.frame_id,
                ts=stamp,
            )
        )
        self._publication_rates[name].published()

    @rpc
    def statistics(self) -> dict[str, Any]:
        with self._stats_lock:
            return {
                **self._stats,
                "renderer_pid": getattr(getattr(self, "renderer", None), "pid", None),
                "per_camera": dict(self._counts),
            }

    @rpc
    def camera_statistics(self, frame_id: str) -> dict[str, Any]:
        with self._stats_lock:
            return {**self._stats, "acquisitions": self._counts.get(frame_id, 0)}

    def interrupt_sensor(self) -> None:
        if hasattr(self, "renderer") and (cancel := getattr(self.renderer, "cancel", None)):
            cancel()

    def close_sensor(self) -> None:
        self.renderer.close()


def _stop(transports: Any) -> None:
    for transport in transports:
        if transport is not None:
            transport.stop()
