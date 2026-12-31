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

"""Rolling lidar acquisition from pose history and generic ray queries."""

from dataclasses import replace
from functools import partial
from typing import Any, ClassVar, cast

from pydantic import TypeAdapter, model_validator

from dimos.core.core import rpc
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import meeting
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuLidarSweep, GpuRaySceneRaycaster
from dimos.sim2.sensors.lidar.raycasters.lidar_render import (
    _UNAVAILABLE,
    RaycastConfig,
    RaycasterFactories,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.sensors.model import sensor_model
from dimos.sim2.sensors.poses import _PoseSensorModule, renderer_names, watch_renderer
from dimos.sim2.sensors.sampling import simulator_step
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class _LidarDescription(SimHardwareConfig):
    """A lidar's sensor and, when it has none, its USD: one rigid frame, the sensor's."""

    sensor: LidarConfig
    # The top frame of the lidar's own USD when it has none: rename it to match a robot's frame names.
    root_frame: str = "lidar"

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            sensor = TypeAdapter(LidarConfig).validate_python(data.get("sensor"))
            root = data.get("root_frame", cls.model_fields["root_frame"].default)
            model = sensor_model(root, sensor.frame_id)
            return {**data, "usd": model, "sensor": replace(sensor, frame_id=model.root_link)}
        return data


class LidarModuleConfig(RaycastConfig, _LidarDescription):
    """A lidar that casts its own sweeps: its description and how it casts them."""


class LidarDeviceConfig(_LidarDescription):
    # The LidarRenderModule that casts its sweeps; None when a Sim2LidarNative module casts them and publishes on this device's lidar stream instead.
    renderer_name: str | None = "LidarRenderModule"


class SimLidarDevice(SimHardwareModule):
    """A lidar's description and outputs; the LidarRenderModule named ``renderer_name`` casts its sweeps (on the scene it shares with other lidars) and publishes them on these outputs."""

    config: LidarDeviceConfig
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits (when its sensor's publish_truth is set): never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    @rpc
    def lidar_config(self, renderer_name: str) -> LidarConfig:
        """The sensor, its frame its tf frame, for this device's renderer."""
        configured = self.config.renderer_name
        if configured is None or renderer_name not in renderer_names(self.namespace, configured):
            raise ValueError(f"lidar belongs to renderer {self.config.renderer_name!r}")
        return replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])

    _renderer: RPCClient | None = None

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.renderer_name is not None:
            watch_renderer(self, self.config.renderer_name, "lidar", self._bind_renderer)

    def _bind_renderer(self, renderer: RPCClient | None) -> None:
        self._renderer = renderer

    @rpc
    def statistics(self) -> dict[str, Any]:
        renderer = self._renderer
        if renderer is None:
            if self.config.renderer_name is None:
                return {
                    "acquisitions": 0,
                    "error": "cast by a native lidar module, which keeps no statistics here",
                }
            return {"acquisitions": 0, "error": "lidar renderer unavailable"}
        return cast(
            "dict[str, Any]",
            renderer.lidar_statistics(self.lidar_config(renderer.instance_name).frame_id),
        )


class SimLidarModule(_PoseSensorModule, SimHardwareModule):
    """A lidar with its own raycaster (its own copy of the scene); LidarRenderModule casts many lidars' sweeps on one."""

    config: LidarModuleConfig
    # The sweep this module casts (a subclass may cast it another way).
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits for inspection/mapping without SLAM: never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        sensor = replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])
        self._sweep = self.sweep_type(sensor, self.count)
        self._publication_rate = PublicationRate(self, self.lidar.name, sensor.scan_hz)
        # The simulator's step: configured, or read from the simulator once it is found.
        self._step_ns = self.config.sim_step_ns

    def _configure(self, modules: list[Any]) -> None:
        if self._thread is None:
            self._step_ns = simulator_step(
                self.config.sim_step_ns, meeting(SimulatedWorldSpec, modules)
            )
        super()._configure(modules)

    @rpc
    def build(self) -> None:
        super().build()
        self._factories = self.config.prepare_raycaster()

    def open_sensor(self, scene: UsdModel) -> None:
        factories = self._factories
        try:
            self._open_scene(scene, factories)
        except BaseException as error:
            self.close_sensor()
            # On "auto", a GPU whose shaders will not compile (a native panic) falls back to Embree, then MuJoCo.
            chosen = factories.get(self._sweep.auto_backend, next(iter(factories.values())))
            caster = chosen.func if isinstance(chosen, partial) else chosen
            gpu = isinstance(caster, type) and issubclass(caster, GpuRaySceneRaycaster)
            stopping = isinstance(error, (KeyboardInterrupt, SystemExit))
            if self.config.lidar_backend != "auto" or stopping or not gpu:
                raise
            fallback: RaycasterFactories = {"embree": RaySceneRaycaster}
            try:
                ray_scene_native()
            except _UNAVAILABLE as cpu_error:
                fallback = {"mujoco": MujocoRaycaster}
                logger.warning(
                    f"Using MuJoCo for lidar. The GPU could not load the scene ({error!r}). Embree unavailable ({cpu_error})."
                )
            else:
                logger.warning(
                    f"Using Embree for lidar. The GPU could not load the scene ({error!r})."
                )
            try:
                self._open_scene(scene, fallback)
            except BaseException:
                self.close_sensor()
                raise

    def _open_scene(self, scene: UsdModel, factories: RaycasterFactories) -> None:
        # The sweep's sensor names its frame as tf does, under this device's namespace.
        sensor = self._sweep.sensor
        excluded = sensor.excluded_bodies
        # Native scenes bake optical exclusions into their acceleration structures; MuJoCo's leaves out the casting body per ray.
        if sensor.frame_id not in excluded:
            excluded = (*excluded, sensor.frame_id)
        if self._step_ns is None:
            raise ValueError("the simulator's step is unknown: set sim_step_ns")
        self.raycaster = self.config.load_raycaster(
            factories, scene, excluded, self._sweep.auto_backend
        )
        self._sweep.open(self.raycaster, self._step_ns)

    def measure(self, sample: WorldState) -> tuple[PointCloud2, PointCloud2 | None] | None:
        start = self._sweep.due(sample)
        return None if start is None else self._sweep.cast(start)

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        self._publication_rate.received()
        clouds = self.measure(sample)
        if clouds is not None:
            raw, world = clouds
            self.lidar.publish(raw)
            self._publication_rate.published()
            if self.config.sensor.publish_truth and world is not None:
                self.pointcloud.publish(world)
            self.count("acquisitions")

    def close_sensor(self) -> None:
        self._sweep.close()
        if hasattr(self, "raycaster"):
            self.raycaster.close()
