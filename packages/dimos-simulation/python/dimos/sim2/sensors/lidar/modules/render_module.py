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

"""One lidar worker casts every lidar device's sweeps on one copy of the scene and publishes them on the devices' own outputs."""

import sys
from typing import Any, ClassVar

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.stream import Transport
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.lidar.config import LidarConfig, NativeBackend, Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuLidarSweep
from dimos.sim2.sensors.lidar.raycasters.lidar_render import RaycastConfig, RaycasterFactory
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.sensors.rendering import _PoseSensorModule
from dimos.sim2.utils.publication import PublicationRate


class LidarRenderConfig(RaycastConfig):
    # The lidar devices (SimLidarDevice) it casts for, by instance name; relative names are in its own namespace.
    lidars: tuple[str, ...]


class LidarRenderModule(_PoseSensorModule):
    """Receive WorldState once, cast every due lidar sweep on the shared scene, publish on each device's transports."""

    config: LidarRenderConfig
    # How each lidar's sweep is cast (a subclass may cast it another way).
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep
    # The GPU sweep compiles Metal shaders, which a forkserver worker can't on macOS.
    spawn_worker: ClassVar[bool] = sys.platform == "darwin"

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stats["dropped_sweeps"] = 0
        self._sweeps: dict[str, LidarSweep] = {}
        self._outputs: dict[str, tuple[Transport[PointCloud2], Transport[PointCloud2]]] = {}
        self._publication_rates: dict[str, PublicationRate] = {}
        self._counts: dict[str, int] = {}
        # Each lidar's due sweep (its start, ns), cast once no newer observation is queued.
        self._pending: dict[str, int] = {}
        self._raycasters: list[Raycaster] = []

    def _configure(self, modules: list[Any]) -> None:
        """Resolve the lidar devices from discovery after every device has started."""
        if self._thread is not None:
            return
        if not self.config.lidars or len(set(self.config.lidars)) != len(self.config.lidars):
            raise ValueError("a lidar renderer requires a nonempty list of unique lidar names")
        name = self.config.instance_name or type(self).__name__
        for requested in self.config.lidars:
            device_name = (
                requested.lstrip("/")
                if requested.startswith("/")
                else "/".join(filter(None, (self.namespace, requested)))
            )
            matches = [module for module in modules if module.instance_name == device_name]
            if len(matches) != 1 or "lidar_config" not in matches[0].rpcs:
                raise ValueError(f"no lidar device named {device_name!r}")
            device = matches[0]
            outputs = {port.name: port.transport for port in device.get_stream_descriptors()}
            lidar, pointcloud = outputs["lidar"].build(), outputs["pointcloud"].build()
            for transport in (lidar, pointcloud):
                self.register_disposable(Disposable(transport.stop))
            self.add_lidar(device.lidar_config(name), lidar, pointcloud, device_name)
        super()._configure(modules)

    def add_lidar(
        self,
        sensor: LidarConfig,
        lidar: Transport[PointCloud2],
        pointcloud: Transport[PointCloud2],
        label: str,
    ) -> None:
        """Cast ``sensor``'s sweeps (its frame_id its tf frame) and publish them on ``lidar`` and, with publish_truth, ``pointcloud``."""
        if sensor.frame_id in self._sweeps:
            raise ValueError(f"duplicate lidar frame: {sensor.frame_id}")
        self._sweeps[sensor.frame_id] = self.sweep_type(sensor, self.count)
        self._outputs[sensor.frame_id] = (lidar, pointcloud)
        self._publication_rates[sensor.frame_id] = PublicationRate(
            self, f"{label}: lidar", sensor.scan_hz
        )
        self._counts[sensor.frame_id] = 0

    @rpc
    def build(self) -> None:
        super().build()
        self._factory = self.config.prepare_raycaster()

    def open_sensor(self, scene: UsdModel) -> None:
        factory = getattr(self, "_factory", self.config.make_raycaster)
        try:
            self._open_scene(scene, factory)
        except BaseException:
            self.close_sensor()
            raise

    def _open_scene(self, scene: UsdModel, factory: RaycasterFactory) -> None:
        # One scene per set of excluded bodies: lidars that leave out the same bodies (one robot's) share it.
        groups: dict[tuple[str, ...], list[LidarSweep]] = {}
        for sweep in self._sweeps.values():
            groups.setdefault(tuple(sorted(sweep.sensor.excluded_bodies)), []).append(sweep)

        loads = 0

        def load(excluded: tuple[str, ...], preferred: NativeBackend) -> Raycaster:
            nonlocal loads
            caster = factory(preferred)
            self._raycasters.append(caster)
            caster.load(scene, excluded)
            loads += 1
            return caster

        for excluded, sweeps in groups.items():
            # Keep one shared scene when any device can cast its whole sweep on the GPU.
            preferred: NativeBackend = (
                "gpu" if any(sweep.auto_backend == "gpu" for sweep in sweeps) else "embree"
            )
            raycaster = load(excluded, preferred)
            shared = False
            for sweep in sweeps:
                frame = sweep.sensor.frame_id
                if isinstance(raycaster, RaySceneRaycaster) and raycaster.sees(frame):
                    # Hide only this lidar's housing. The other lidars still see it.
                    sweep.open(load((*excluded, frame), preferred))
                else:
                    sweep.open(raycaster)
                    shared = True
            if not shared:
                self._raycasters.remove(raycaster)
                raycaster.close()
        with self._stats_lock:
            self._stats["lidars"] = len(self._sweeps)
            self._stats["scene_loads"] = self._stats.get("scene_loads", 0) + loads

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        # Every sample goes into every lidar's pose history; a sweep is cast once the queue is drained, and a lidar whose next sweep came due before then drops the older one.
        for frame, sweep in self._sweeps.items():
            self._publication_rates[frame].begin()
            if sweep.starts_new_history(sample):
                self._pending.pop(frame, None)
            start = sweep.due(sample)
            if start is not None:
                if frame in self._pending:
                    self.count("dropped_sweeps")
                self._pending[frame] = start
        if not latest:
            return
        pending, self._pending = self._pending, {}
        for frame, start in pending.items():
            clouds = self._sweeps[frame].cast(start)
            if clouds is None:
                continue
            raw, world = clouds
            # Counted before it is sent, so a device's statistics include a sweep its subscribers have.
            with self._stats_lock:
                self._counts[frame] += 1
                self._stats["acquisitions"] += 1
            lidar, pointcloud = self._outputs[frame]
            lidar.publish(raw)
            if self._sweeps[frame].sensor.publish_truth and world is not None:
                pointcloud.publish(world)
            self._publication_rates[frame].published()

    @rpc
    def statistics(self) -> dict[str, Any]:
        with self._stats_lock:
            return {**self._stats, "per_lidar": dict(self._counts)}

    @rpc
    def lidar_statistics(self, frame_id: str) -> dict[str, Any]:
        with self._stats_lock:
            return {**self._stats, "acquisitions": self._counts.get(frame_id, 0)}

    def close_sensor(self) -> None:
        for sweep in self._sweeps.values():
            sweep.close()
        for raycaster in self._raycasters:
            raycaster.close()
        self._raycasters.clear()
