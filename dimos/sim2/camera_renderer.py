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

"""One Filament scene for mounted camera devices, using their existing transports.

Adapted from the shared camera renderer introduced in 9c54c0bda1 and its stable
atlas fix e398a754bc. Hardware modules retain their identity and public streams.
"""

import asyncio
from collections.abc import AsyncIterator, Callable
import math
from threading import Event
import time
from typing import Any

from dimos_lcm.world_msgs import WorldObservations
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Transport
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.sim2.camera_config import CameraConfig
from dimos.sim2.mujoco.filament import MujocoRenderer, RenderState
from dimos.sim2.mujoco.sensor_world import robot_ids
from dimos.sim2.scene import layer_file
from dimos.sim2.sim import SimulatedWorldSpec, WorldMirror
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class CameraRenderConfig(ModuleConfig):
    # Device instance names relative to this module's namespace; /names are absolute.
    cameras: tuple[str, ...]


class CameraRenderModule(Module):
    """Render due cameras together in one dedicated worker, never on a physics/IMU worker."""

    dedicated_worker = True
    config: CameraRenderConfig
    world: SimulatedWorldSpec
    world_observations: In[WorldObservations]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._configured = Event()
        self._cameras: dict[str, CameraConfig] = {}
        self._outputs: dict[str, tuple[Transport[Image], Transport[CameraInfo]]] = {}
        self._renderer = MujocoRenderer()
        self._stats: dict[str, Any] = {"scene_loads": 0, "batches": 0, "overruns": 0, "fault": None}
        self._counts: dict[str, int] = {}

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        if self._configured.is_set():
            return
        names = [
            name.lstrip("/")
            if name.startswith("/")
            else "/".join(filter(None, (self.namespace, name)))
            for name in self.config.cameras
        ]
        if not names or len(set(names)) != len(names):
            raise ValueError("renderer requires unique camera device names")
        devices = {m.instance_name: m for m in modules}
        for name in names:
            device = devices[name]
            camera = device.renderer_config(self.config.instance_name or type(self).__name__)
            if camera.frame_id in self._cameras:
                raise ValueError(f"duplicate optical frame: {camera.frame_id}")
            streams = {port.name: port.transport for port in device.get_stream_descriptors()}
            outputs = (streams["color_image"].build(), streams["camera_info"].build())
            self._cameras[camera.frame_id] = camera
            self._outputs[camera.frame_id] = outputs
            self._counts[camera.frame_id] = 0
            for transport in outputs:
                self.register_disposable(Disposable(transport.stop))
        self._configured.set()

    async def main(self) -> AsyncIterator[None]:
        self._world = WorldMirror()
        self._world.subscribe(self.world_observations, self.world.snapshot)
        running = asyncio.create_task(self._run())
        yield
        running.cancel()
        self._renderer.cancel()
        await asyncio.gather(running, return_exceptions=True)

    async def _run(self) -> None:
        try:
            while not self._configured.is_set():
                await asyncio.sleep(0.01)
            await self._world.ready()
            scene = await asyncio.to_thread(
                lambda: layer_file(self.world.get_world_usd(), "cameras")
            )
            await self._native_call(
                self._renderer.load,
                scene,
                tuple(self._cameras.values()),
                tuple(robot_ids(self._world)),
            )
            self._stats["scene_loads"] += 1
            due_at = dict.fromkeys(self._cameras, -math.inf)
            last_stamp = -math.inf
            async for tick in self._world.ticks(max(c.hz for c in self._cameras.values())):
                sample = RenderState.capture(self._world)
                if sample.time <= last_stamp:
                    continue
                due = tuple(
                    name
                    for name, c in self._cameras.items()
                    if tick + 1e-6 >= due_at[name]
                    and abs(time.time() - sample.time)
                    <= (c.stamp_tolerance if c.stamp_tolerance is not None else 1 / c.hz)
                )
                if not due:
                    continue
                for name in due:
                    due_at[name] = tick + 1 / self._cameras[name].hz
                started = time.monotonic()
                images = await self._native_call(self._renderer.render, sample, due)
                elapsed = time.monotonic() - started
                self._stats["batch_ms"] = elapsed * 1000
                self._stats["batches"] += 1
                self._stats["overruns"] += int(
                    elapsed > min(1 / self._cameras[name].hz for name in due)
                )
                if set(images) != set(due):
                    raise ValueError("renderer must return exactly the requested camera frames")
                for name in due:
                    camera = self._cameras[name]
                    rgb, _ = images[name]
                    image_out, info_out = self._outputs[name]
                    image_out.publish(
                        Image(data=rgb, format=ImageFormat.RGB, frame_id=name, ts=sample.time)
                    )
                    info_out.publish(
                        CameraInfo(
                            width=camera.width,
                            height=camera.height,
                            distortion_model="plumb_bob",
                            D=[0.0] * 5,
                            K=[camera.fx, 0, camera.cx, 0, camera.fy, camera.cy, 0, 0, 1],
                            R=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                            P=[
                                camera.fx,
                                0,
                                camera.cx,
                                0,
                                0,
                                camera.fy,
                                camera.cy,
                                0,
                                0,
                                0,
                                1.0,
                                0,
                            ],
                            frame_id=name,
                            ts=sample.time,
                        )
                    )
                    self._counts[name] += 1
                last_stamp = sample.time
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self._stats["fault"] = str(error)
            logger.exception("Shared camera renderer failed")
        finally:
            # cancel unblocks a pending native call; close owns its subprocess and mmap.
            self._renderer.cancel()
            await asyncio.to_thread(self._renderer.close)

    async def _native_call(self, function: Callable[..., Any], *args: Any) -> Any:
        """Drain the owner thread before closing its mmap, even during cancellation."""
        pending = asyncio.create_task(asyncio.to_thread(function, *args))
        try:
            return await asyncio.shield(pending)
        except asyncio.CancelledError:
            self._renderer.cancel()
            await asyncio.gather(pending, return_exceptions=True)
            raise

    @rpc
    def statistics(self) -> dict[str, Any]:
        """Scene ownership, actual render timing and per-camera publication counts."""
        return {
            **self._stats,
            **self._renderer.info,
            "renderer_pid": self._renderer.pid,
            "cameras": dict(self._counts),
        }
