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

"""Backend selection shared by standalone and multi-device LiDAR modules."""

from collections.abc import Callable
import subprocess
from typing import Literal

from pydantic import Field

from dimos.sim2.sensors.lidar.config import Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuRaySceneRaycaster,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.poses import PoseSensorConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


_UNAVAILABLE = (ImportError, OSError, RuntimeError, subprocess.CalledProcessError)


def lidar_raycaster(backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig) -> Raycaster:
    """Prefer a hardware ray-query adapter, then Embree, then the built-in MuJoCo caster."""
    if backend == "embree":
        return RaySceneRaycaster()
    if backend == "gpu":
        return GpuRaySceneRaycaster(gpu)
    try:
        adapter = gpu_ray_scene_native().adapter(
            workgroup_size=gpu.workgroup_size, high_performance=gpu.high_performance
        )
    except _UNAVAILABLE as gpu_error:
        try:
            ray_scene_native()
        except _UNAVAILABLE as cpu_error:
            logger.warning(
                f"Using MuJoCo for lidar. GPU unavailable ({gpu_error}). Embree unavailable ({cpu_error})."
            )
            return MujocoRaycaster()
        logger.info(f"Using Embree for lidar. GPU unavailable ({gpu_error}).")
        return RaySceneRaycaster()
    logger.info(f"Using GPU lidar on {adapter}")
    return GpuRaySceneRaycaster(gpu)


class RaycastConfig(PoseSensorConfig):
    """An explicit factory takes precedence over the built-in backend selector."""

    raycaster: Callable[[], Raycaster] | None = None
    lidar_backend: Literal["auto", "mujoco", "embree", "gpu"] = "mujoco"
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)

    def make_raycaster(self) -> Raycaster:
        if self.raycaster is not None:
            return self.raycaster()
        if self.lidar_backend == "mujoco":
            return MujocoRaycaster()
        return lidar_raycaster(self.lidar_backend, self.gpu)
