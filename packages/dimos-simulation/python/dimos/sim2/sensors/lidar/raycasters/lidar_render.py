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
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.poses import PoseSensorConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def lidar_raycaster(backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig) -> Raycaster:
    """The ray scene on ``backend``: with auto, the GPU's where this machine has one with ray queries, else Embree's; one log line says which and why."""
    if backend == "embree":
        logger.info("lidar backend: embree (lidar_backend=embree)")
        return RaySceneRaycaster()
    if backend == "auto":
        try:
            adapter = gpu_ray_scene_native().adapter(
                workgroup_size=gpu.workgroup_size, high_performance=gpu.high_performance
            )
        # No GPU extension (it did not build here), no GPU adapter, or a GPU without ray queries.
        except (ImportError, OSError, RuntimeError, subprocess.CalledProcessError) as error:
            logger.warning(
                f"lidar backend: embree, on the CPU (lidar_backend=auto, no usable GPU: {error})"
            )
            return RaySceneRaycaster()
        logger.info(f"lidar backend: gpu on {adapter} (lidar_backend=auto)")
    else:
        logger.info("lidar backend: gpu (lidar_backend=gpu)")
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
