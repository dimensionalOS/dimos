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

"""Backend selection shared by standalone and multi-device LiDAR modules."""

from collections.abc import Callable
from functools import partial
import subprocess
from typing import Literal, Protocol

from pydantic import Field

from dimos.sim2.sensors.lidar.config import NativeBackend, Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuRaySceneRaycaster,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.rendering import PoseSensorConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


_UNAVAILABLE = (ImportError, OSError, RuntimeError, subprocess.CalledProcessError)


class RaycasterFactory(Protocol):
    def __call__(self, preferred: NativeBackend = "gpu") -> Raycaster: ...


RaycasterFactories = dict[str, Callable[[], Raycaster]]


def _native_factories(
    backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig
) -> RaycasterFactories:
    """Probe both native backends once so each scene can use its preferred caster."""
    if backend == "embree":
        ray_scene_native()
        return {"embree": RaySceneRaycaster}
    if backend == "gpu":
        gpu_ray_scene_native()
        return {"gpu": partial(GpuRaySceneRaycaster, gpu)}
    factories: RaycasterFactories = {}
    unavailable = []
    try:
        adapter = gpu_ray_scene_native().adapter(
            workgroup_size=gpu.workgroup_size, high_performance=gpu.high_performance
        )
        factories["gpu"] = partial(GpuRaySceneRaycaster, gpu)
        logger.info("GPU LiDAR available", adapter=adapter)
    except _UNAVAILABLE as gpu_error:
        unavailable.append(f"GPU unavailable ({gpu_error}).")
    try:
        ray_scene_native()
        factories["embree"] = RaySceneRaycaster
    except _UNAVAILABLE as cpu_error:
        unavailable.append(f"Embree unavailable ({cpu_error}).")
    if not factories:
        logger.warning("Using MuJoCo for LiDAR", unavailable=unavailable)
        return {"mujoco": MujocoRaycaster}
    if unavailable:
        logger.info("LiDAR backend unavailable", unavailable=unavailable)
    return factories


def _make_raycaster(factories: RaycasterFactories, preferred: NativeBackend = "gpu") -> Raycaster:
    backend: str = preferred
    if backend not in factories:
        backend = next(iter(factories))
    logger.info("Using LiDAR backend", backend=backend)
    return factories[backend]()


def lidar_raycaster(backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig) -> Raycaster:
    return _make_raycaster(_native_factories(backend, gpu))


class RaycastConfig(PoseSensorConfig):
    """An explicit factory takes precedence over the built-in backend selector."""

    raycaster: Callable[[], Raycaster] | None = None
    lidar_backend: Literal["auto", "mujoco", "embree", "gpu"] = "mujoco"
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)

    def prepare_raycaster(self) -> RaycasterFactory:
        """Prepare factories at build time, before the renderer discovers its sensors."""
        if self.raycaster is not None:
            factories: RaycasterFactories = {"custom": self.raycaster}
        elif self.lidar_backend == "mujoco":
            factories = {"mujoco": MujocoRaycaster}
        else:
            factories = _native_factories(self.lidar_backend, self.gpu)
        return partial(_make_raycaster, factories)

    def make_raycaster(self, preferred: NativeBackend = "gpu") -> Raycaster:
        return self.prepare_raycaster()(preferred)
