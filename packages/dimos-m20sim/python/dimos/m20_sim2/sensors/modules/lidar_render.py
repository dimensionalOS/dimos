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
from typing import Any, ClassVar, Literal

from pydantic import Field, model_validator

from dimos.m20_sim2.sensors.modules.gpu_lidar import (
    GpuLidarConfig,
    GpuLidarSweep,
    GpuRaySceneRaycaster,
)
from dimos.m20_sim2.sensors.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.modules.lidar import LidarSweep
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderConfig, LidarRenderModule


class M20LidarRenderConfig(LidarRenderConfig):
    """Its raycaster is the Rust ray scene on ``lidar_backend`` when none is given."""

    # Where the rays are cast: Embree on the CPU, or the GPU (each sweep cast, noised and packed in one GPU submission).
    lidar_backend: Literal["embree", "gpu"] = "embree"
    # The GPU work's tuning, when lidar_backend is gpu.
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)

    @model_validator(mode="before")
    @classmethod
    def describe_raycaster(cls, data: Any) -> Any:
        if isinstance(data, dict) and "raycaster" not in data:
            if data.get("lidar_backend", cls.model_fields["lidar_backend"].default) == "gpu":
                gpu = GpuLidarConfig.model_validate(data.get("gpu", {}))
                return {**data, "raycaster": partial(GpuRaySceneRaycaster, gpu)}
            return {**data, "raycaster": RaySceneRaycaster}
        return data


class M20LidarRenderModule(LidarRenderModule):
    """Every Airy twin's sweeps (``lidars``: their instance names), cast on one scene and published on each twin's own ``lidar``."""

    config: M20LidarRenderConfig
    # Each sweep whole on the GPU when the raycaster is the GPU's, else sim2's.
    sweep_type: ClassVar[type[LidarSweep]] = GpuLidarSweep
