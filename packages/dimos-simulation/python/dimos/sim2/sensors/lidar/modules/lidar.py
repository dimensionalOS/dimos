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

"""Rolling lidar acquisition from pose history and generic ray queries."""

from dataclasses import replace
import sys
from typing import Any, ClassVar, cast

from pydantic import model_validator

from dimos.core.coordination.blueprints import Blueprint
from dimos.core.core import rpc
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mount
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import sensor_model
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuLidarSweep
from dimos.sim2.sensors.lidar.raycasters.lidar_render import RaycastConfig, RaycasterFactory
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.sensors.rendering import _PoseSensorModule, renderer_names, watch_renderer
from dimos.sim2.utils.devices import on_mount
from dimos.sim2.utils.publication import PublicationRate


def _describe_lidar(data: Any) -> Any:
    """A lidar's config with, when it has none, its USD: one rigid frame, the sensor's."""
    if isinstance(data, dict) and data.get("usd") is None:
        sensor = data["sensor"]
        if isinstance(sensor, dict):
            sensor = LidarConfig(**sensor)
        model = sensor_model("lidar", sensor.frame_id)
        return {**data, "usd": model, "sensor": replace(sensor, frame_id=model.root_link)}
    return data


class LidarModuleConfig(RaycastConfig, HardwareModuleConfig):
    sensor: LidarConfig

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        return _describe_lidar(data)


class LidarDeviceConfig(HardwareModuleConfig):
    sensor: LidarConfig
    # The LidarRenderModule that casts its sweeps.
    renderer_name: str = "LidarRenderModule"

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        return _describe_lidar(data)


class SimLidarDevice(HardwareModule):
    """A lidar's description and outputs; the LidarRenderModule named ``renderer_name`` casts its sweeps (on the scene it shares with other lidars) and publishes them on these outputs."""

    config: LidarDeviceConfig
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits (when its sensor's publish_truth is set): never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    @rpc
    def lidar_config(self, renderer_name: str) -> LidarConfig:
        """The sensor, its frame its tf frame, for this device's renderer."""
        if renderer_name not in renderer_names(self.namespace, self.config.renderer_name):
            raise ValueError(f"lidar belongs to renderer {self.config.renderer_name!r}")
        return replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])

    _renderer: RPCClient | None = None

    @rpc
    def start(self) -> None:
        super().start()
        watch_renderer(self, self.config.renderer_name, "lidar", self._bind_renderer)

    def _bind_renderer(self, renderer: RPCClient | None) -> None:
        self._renderer = renderer

    @rpc
    def statistics(self) -> dict[str, Any]:
        renderer = self._renderer
        if renderer is None:
            return {"acquisitions": 0, "error": "lidar renderer unavailable"}
        return cast(
            "dict[str, Any]",
            renderer.lidar_statistics(self.lidar_config(renderer.instance_name).frame_id),
        )


class SimLidarModule(_PoseSensorModule, HardwareModule):
    """A lidar with its own raycaster (its own copy of the scene); LidarRenderModule casts many lidars' sweeps on one."""

    config: LidarModuleConfig
    # The sweep this module casts (a subclass may cast it another way).
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep
    # The GPU sweep compiles Metal shaders, which a forkserver worker can't on macOS.
    spawn_worker: ClassVar[bool] = sys.platform == "darwin"
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits for inspection/mapping without SLAM: never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> Blueprint:
        """Keep the world's observation stream shared when mounting a standalone scanner."""
        return on_mount(cls.blueprint(**kwargs, attached_to=mount.name), mount)

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        sensor = replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])
        self._sweep = self.sweep_type(sensor, self.count)
        self._publication_rate = PublicationRate(self, "lidar", sensor.scan_hz)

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
        self.raycaster = factory(self._sweep.auto_backend)
        sensor = self._sweep.sensor
        excluded = sensor.excluded_bodies
        # Native scenes bake optical exclusions into their acceleration structures.
        if isinstance(self.raycaster, RaySceneRaycaster) and sensor.frame_id not in excluded:
            excluded = (*excluded, sensor.frame_id)
        self.raycaster.load(scene, excluded)
        self._sweep.open(self.raycaster)

    def measure(self, sample: WorldState) -> tuple[PointCloud2, PointCloud2 | None] | None:
        start = self._sweep.due(sample)
        return None if start is None else self._sweep.cast(start)

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        self._publication_rate.begin()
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
