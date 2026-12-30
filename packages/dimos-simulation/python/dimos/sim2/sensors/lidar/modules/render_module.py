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

"""One lidar worker casts every lidar device's sweeps on one copy of the scene and publishes them on the devices' own outputs."""

import threading
from typing import Any, ClassVar

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module_events import ModuleEvent
from dimos.core.stream import Transport
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import meeting
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.lidar.config import LidarConfig, NativeBackend, Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuLidarSweep
from dimos.sim2.sensors.lidar.raycasters.lidar_render import RaycastConfig, RaycasterFactories
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.sensors.poses import _PoseSensorModule
from dimos.sim2.sensors.sampling import simulator_step
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class LidarRenderConfig(RaycastConfig):
    # The lidar devices (SimLidarDevice) it casts for, by instance name; relative names are in its own namespace.
    lidars: tuple[str, ...]


class LidarRenderModule(_PoseSensorModule):
    """Receive WorldState once, cast every due lidar sweep on the shared scene, publish on each device's transports."""

    config: LidarRenderConfig
    # How each lidar's sweep is cast (a subclass may cast it another way).
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep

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
        # Each served device's lidar frame, its RPC client (None while it is not running), and the devices to read again before the next sweep.
        self._frames: dict[str, str] = {}
        self._devices: dict[str, Any] = {}
        self._rebinds: set[str] = set()
        self._devices_lock = threading.Lock()
        # The simulator's step: configured, or read from the simulator once it is found.
        self._step_ns = self.config.sim_step_ns

    def _configure(self, modules: list[Any]) -> None:
        """Resolve the lidar devices from discovery after every device has started."""
        if self._thread is not None:
            return
        if not self.config.lidars or len(set(self.config.lidars)) != len(self.config.lidars):
            raise ValueError("a lidar renderer requires a nonempty list of unique lidar names")
        self._step_ns = simulator_step(
            self.config.sim_step_ns, meeting(SimulatedWorldSpec, modules)
        )
        self.register_disposable(Disposable(self._unbind_all))
        devices = {}
        for requested in self.config.lidars:
            device_name = (
                requested.lstrip("/")
                if requested.startswith("/")
                else "/".join(filter(None, (self.namespace, requested)))
            )
            matches = [module for module in modules if module.instance_name == device_name]
            if len(matches) != 1 or "lidar_config" not in matches[0].rpcs:
                raise ValueError(f"no lidar device named {device_name!r}")
            devices[device_name] = matches[0]
            self._bind(device_name, matches[0])
        with self._devices_lock:
            self._devices = devices
        self.watch_modules(self._on_device_event)
        super()._configure(modules)

    def _bind(self, device_name: str, device: Any) -> None:
        """Cast ``device``'s lidar, as its config and transports are now."""
        outputs = {port.name: port.transport for port in device.get_stream_descriptors()}
        lidar = outputs["lidar"].build()
        try:
            pointcloud = outputs["pointcloud"].build()
        except BaseException:
            lidar.stop()
            raise
        sensor = device.lidar_config(self.config.instance_name or type(self).__name__)
        try:
            self.add_lidar(sensor, lidar, pointcloud, device_name)
        except BaseException:
            lidar.stop()
            pointcloud.stop()
            raise
        self._frames[device_name] = sensor.frame_id

    def _unbind(self, device_name: str) -> None:
        """Stop casting ``device_name``'s lidar."""
        frame = self._frames.pop(device_name, None)
        if frame is None:
            return
        self._sweeps.pop(frame).close()
        self._pending.pop(frame, None)
        self._publication_rates.pop(frame)
        for transport in self._outputs.pop(frame):
            transport.stop()

    def _unbind_all(self) -> None:
        for device_name in list(self._frames):
            self._unbind(device_name)

    def _on_device_event(self, event: ModuleEvent) -> None:
        with self._devices_lock:
            if event.name not in self._devices:
                return
            if event.gone:
                self._devices[event.name] = None
            elif event.event == "module_started" and self._devices[event.name] is None:
                self._devices[event.name] = self.module_client(event)
            else:
                return
            self._rebinds.add(event.name)

    def _apply_rebinds(self) -> None:
        """On the worker: drop stopped devices, cast restarted ones as they are now, reopening the scene for their sweeps."""
        with self._devices_lock:
            pending = {name: self._devices[name] for name in self._rebinds}
            self._rebinds.clear()
        for device_name, device in pending.items():
            self._unbind(device_name)
            if device is None:
                continue
            try:
                self._bind(device_name, device)
            except Exception as error:
                logger.error(
                    "Lidar device could not be served", lidar=device_name, error=repr(error)
                )
                with self._stats_lock:
                    self._stats["error"] = repr(error)
        if any(name in self._frames for name in pending):
            self._close_raycasters()
            self.open_sensor(self._scene)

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
        self._counts.setdefault(sensor.frame_id, 0)

    @rpc
    def build(self) -> None:
        super().build()
        self._factories = self.config.prepare_raycaster()

    def open_sensor(self, scene: UsdModel) -> None:
        try:
            self._open_scene(scene, self._factories)
        except BaseException:
            self.close_sensor()
            raise

    def _open_scene(self, scene: UsdModel, factories: RaycasterFactories) -> None:
        step_ns = self._step_ns
        if step_ns is None:
            raise ValueError("the simulator's step is unknown: set sim_step_ns")
        # One scene per set of excluded bodies: lidars that leave out the same bodies (one robot's) share it.
        groups: dict[tuple[str, ...], list[LidarSweep]] = {}
        for sweep in self._sweeps.values():
            groups.setdefault(tuple(sorted(sweep.sensor.excluded_bodies)), []).append(sweep)

        loads = 0

        def load(excluded: tuple[str, ...], preferred: NativeBackend) -> Raycaster:
            nonlocal loads
            caster = self.config.load_raycaster(factories, scene, excluded, preferred)
            self._raycasters.append(caster)
            loads += 1
            return caster

        for excluded, sweeps in groups.items():
            # One lidar the GPU casts best puts the shared scene on the GPU.
            preferred: NativeBackend = (
                "gpu" if any(sweep.auto_backend == "gpu" for sweep in sweeps) else "embree"
            )
            raycaster = load(excluded, preferred)
            shared = False
            for sweep in sweeps:
                frame = sweep.sensor.frame_id
                if isinstance(raycaster, RaySceneRaycaster) and frame in raycaster.seen_bodies:
                    # Hide only this lidar's housing. The other lidars still see it.
                    sweep.open(load((*excluded, frame), preferred), step_ns)
                else:
                    sweep.open(raycaster, step_ns)
                    shared = True
            if not shared:
                self._raycasters.remove(raycaster)
                raycaster.close()
        with self._stats_lock:
            self._stats["lidars"] = len(self._sweeps)
            self._stats["gpu_lidars"] = sum(
                isinstance(sweep, GpuLidarSweep) and sweep.gpu is not None
                for sweep in self._sweeps.values()
            )
            self._stats["scene_loads"] = self._stats.get("scene_loads", 0) + loads

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        if self._rebinds:
            self._apply_rebinds()
        # Every sample goes into every lidar's pose history; a sweep is cast once the queue is drained, and a lidar whose next sweep came due before then drops the older one.
        for frame, sweep in self._sweeps.items():
            self._publication_rates[frame].received()
            if sweep.restarts_at(sample):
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
        self._close_raycasters()

    def _close_raycasters(self) -> None:
        for raycaster in self._raycasters:
            raycaster.close()
        self._raycasters.clear()
