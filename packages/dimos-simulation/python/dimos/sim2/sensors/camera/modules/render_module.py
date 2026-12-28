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
import time
from typing import Any

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.stream import Transport
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.assets.model import UsdModel
from dimos.sim2.projection import wall_stamp
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.camera.config import CameraConfig, CameraRenderer
from dimos.sim2.sensors.poses import PoseSensorConfig, _PoseSensorModule
from dimos.sim2.sensors.sampling import Acquisition


class CameraRenderConfig(PoseSensorConfig):
    renderer: Callable[..., CameraRenderer]
    cameras: tuple[str, ...]
    # The image-based light a USD dome of intensity 1 lights the scene with: Filament's default indirect light (0 leaves a dome to its ambient light, which Filament ignores).
    dome_lux: float = Field(default=30_000.0, ge=0.0)


class CameraRenderModule(_PoseSensorModule):
    """Receive WorldState once, render due cameras together, publish without an image relay."""

    config: CameraRenderConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stats["stale_images"] = 0
        self._cameras: dict[str, CameraConfig] = {}
        self._sampling: dict[str, Acquisition] = {}
        self._counts: dict[str, int] = {}
        self._publication_rates: dict[str, PublicationRate] = {}
        # Color is Image or CompressedImage, as the device declares it. A device has
        # an output for each image its sensor has.
        self._outputs: dict[
            str, tuple[Transport[Any] | None, Transport[Image] | None, Transport[CameraInfo]]
        ] = {}
        self._jpeg_quality: dict[str, int | None] = {}

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        """Resolve camera RPCs from discovery after every device has started."""
        if self._thread is not None:
            return
        if not self.config.cameras or len(set(self.config.cameras)) != len(self.config.cameras):
            raise ValueError("renderer requires a nonempty list of unique camera module names")
        name = self.config.instance_name or type(self).__name__
        for requested in self.config.cameras:
            device_name = (
                requested.lstrip("/")
                if requested.startswith("/")
                else "/".join(filter(None, (self.namespace, requested)))
            )
            matches = [m for m in modules if m.instance_name == device_name]
            if len(matches) != 1 or "camera_config" not in matches[0].rpcs:
                raise ValueError(f"no camera device named {device_name!r}")
            device = matches[0]
            camera: CameraConfig = device.camera_config(name)
            jpeg_quality: int | None = device.jpeg_quality()
            outputs = {port.name: port.transport for port in device.get_stream_descriptors()}
            if camera.frame_id in self._cameras:
                raise ValueError(f"duplicate camera frame: {camera.frame_id}")
            self._cameras[camera.frame_id] = camera
            self._jpeg_quality[camera.frame_id] = jpeg_quality
            self._sampling[camera.frame_id] = Acquisition(camera.hz)
            self._counts[camera.frame_id] = 0
            for port, has in (("color_image", camera.color), ("depth_image", camera.depth)):
                if has != (port in outputs):
                    raise ValueError(
                        f"camera {device_name}: a device publishes {port} exactly when "
                        f"its sensor has that image"
                    )
            ports = ("color_image", "depth_image", "camera_info")
            self._publication_rates[camera.frame_id] = PublicationRate(
                self, f"{device_name}: " + ", ".join(p for p in ports if p in outputs), camera.hz
            )
            transports = (
                outputs["color_image"].build() if camera.color else None,
                outputs["depth_image"].build() if camera.depth else None,
                outputs["camera_info"].build(),
            )
            self._outputs[camera.frame_id] = transports
            for transport in transports:
                if transport is not None:
                    self.register_disposable(Disposable(transport.stop))

        super().on_system_modules(modules)

    def open_sensor(self, scene: UsdModel) -> None:
        self.renderer = self.config.renderer(dome_lux=self.config.dome_lux)
        try:
            self.renderer.load(scene, tuple(self._cameras.values()))
        except Exception:
            self.renderer.close()
            raise
        with self._stats_lock:
            self._stats["cameras"] = len(self._cameras)
            self._stats["scene_loads"] = self._stats.get("scene_loads", 0) + 1

    def _fresh(self, names: tuple[str, ...], acquired: float | None) -> tuple[str, ...]:
        """Check both sides of GPU work. Pipeline startup can consume a whole period."""
        if acquired is None:
            return names
        age = abs(time.time() - acquired)
        fresh: list[str] = []
        for name in names:
            camera = self._cameras[name]
            tolerance = camera.stamp_tolerance
            if age <= (1 / camera.hz if tolerance is None else tolerance):
                fresh.append(name)
            else:
                self.count("stale_images")
        return tuple(fresh)

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        for rate in self._publication_rates.values():
            rate.begin()
        if not latest:
            return
        due = tuple(
            name for name, schedule in self._sampling.items() if schedule.due(sample.header)
        )
        if not due:
            return
        acquired = wall_stamp(sample)
        due = self._fresh(due, acquired)
        if not due:
            return
        started = time.monotonic()
        images = self.renderer.render(sample, due)
        elapsed = time.monotonic() - started
        with self._stats_lock:
            self._stats["batch_ms"] = elapsed * 1000
            self._stats["batches"] = self._stats.get("batches", 0) + 1
        if elapsed > min(1 / self._cameras[name].hz for name in due):
            self.count("overruns")
        if set(images) != set(due):
            raise ValueError("renderer must return exactly the requested cameras")
        stamp = sample.header.time_ns / 1e9 if acquired is None else acquired
        for name in self._fresh(due, acquired):
            c = self._cameras[name]
            rgb, depth = images[name]
            color_image, depth_image, camera_info = self._outputs[name]
            if (
                color_image is not None
                and (rgb.shape != (c.height, c.width, 3) or rgb.dtype != np.uint8)
            ) or (
                depth_image is not None
                and (depth.shape != (c.height, c.width) or depth.dtype != np.float32)
            ):
                raise ValueError(f"renderer returned invalid image dimensions or dtypes for {name}")
            if color_image is not None:
                color = Image.from_numpy(rgb, ImageFormat.RGB, c.frame_id, stamp)
                quality = self._jpeg_quality[name]
                color_image.publish(
                    color if quality is None else CompressedImage.from_image(color, quality=quality)
                )
            if depth_image is not None:
                depth = np.where(
                    np.isfinite(depth) & (depth >= c.min_depth_m) & (depth <= c.max_depth_m),
                    depth,
                    0,
                ).astype(np.float32)
                depth_image.publish(Image.from_numpy(depth, ImageFormat.DEPTH, c.frame_id, stamp))
            camera_info.publish(
                CameraInfo(
                    width=c.width,
                    height=c.height,
                    distortion_model="plumb_bob",
                    D=[0.0] * 5,
                    K=[c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1],
                    R=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                    P=[c.fx, 0, c.cx, 0, 0, c.fy, c.cy, 0, 0, 0, 1.0, 0],
                    frame_id=c.frame_id,
                    ts=stamp,
                )
            )
            self._publication_rates[name].published()
            with self._stats_lock:
                self._counts[name] += 1
                self._stats["acquisitions"] += 1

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
            return {**self._stats, "acquisitions": self._counts[frame_id]}

    def interrupt_sensor(self) -> None:
        if hasattr(self, "renderer") and (cancel := getattr(self.renderer, "cancel", None)):
            cancel()

    def close_sensor(self) -> None:
        self.renderer.close()
