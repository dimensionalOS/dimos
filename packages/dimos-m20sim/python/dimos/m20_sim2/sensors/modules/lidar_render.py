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

"""The M20's lidar renderer: sim2's LidarRenderModule casting both Airy twins' sweeps on one copy of the scene, its rays in the Rust ray scene on Embree or the GPU."""

from functools import partial
import subprocess
from typing import Any, ClassVar, Literal

from pydantic import Field, model_validator

from dimos.m20_sim2.sensors.modules.gpu_lidar import (
    GpuLidarConfig,
    GpuLidarSweep,
    GpuRaySceneRaycaster,
    gpu_ray_scene_native,
)
from dimos.m20_sim2.sensors.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.config import Raycaster
from dimos.sim2.sensors.lidar.modules.lidar import LidarSweep
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderConfig, LidarRenderModule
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


class M20LidarRenderConfig(LidarRenderConfig):
    """Its raycaster is the Rust ray scene on ``lidar_backend`` when none is given."""

    # Where the rays are cast: the GPU (each sweep cast, noised and packed in one GPU submission), Embree on the CPU, or auto: the GPU where this machine has one with ray queries, else Embree.
    lidar_backend: Literal["auto", "embree", "gpu"] = "auto"
    # The GPU work's tuning, when the rays are cast on the GPU.
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)

    @model_validator(mode="before")
    @classmethod
    def describe_raycaster(cls, data: Any) -> Any:
        if isinstance(data, dict) and "raycaster" not in data:
            backend = data.get("lidar_backend", cls.model_fields["lidar_backend"].default)
            gpu = GpuLidarConfig.model_validate(data.get("gpu", {}))
            return {**data, "raycaster": partial(lidar_raycaster, backend, gpu)}
        return data


class M20LidarRenderModule(LidarRenderModule):
    """Every Airy twin's sweeps (``lidars``: their instance names), cast on one scene and published on each twin's own ``lidar``."""

    config: M20LidarRenderConfig
    # Each sweep whole on the GPU when the raycaster is the GPU's, else sim2's.
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep
