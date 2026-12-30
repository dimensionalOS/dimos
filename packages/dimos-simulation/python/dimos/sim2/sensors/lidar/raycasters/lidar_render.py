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
from functools import partial
import subprocess
from typing import Any, Literal

from pydantic import Field

from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import meeting
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.sensors.lidar.config import Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuRaySceneRaycaster,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster, UncastableSceneError
from dimos.sim2.sensors.poses import PoseSensorConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


_UNAVAILABLE = (ImportError, OSError, RuntimeError, subprocess.CalledProcessError)


def _native_factory(
    backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig
) -> Callable[[], Raycaster]:
    """Prefer a hardware ray-query adapter, then Embree, then the built-in MuJoCo caster."""
    if backend == "embree":
        ray_scene_native()
        return RaySceneRaycaster
    if backend == "gpu":
        gpu_ray_scene_native()
        return partial(GpuRaySceneRaycaster, gpu)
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
            return MujocoRaycaster
        logger.info(f"Using Embree for lidar. GPU unavailable ({gpu_error}).")
        return RaySceneRaycaster
    logger.info(f"Using GPU lidar on {adapter}")
    return partial(GpuRaySceneRaycaster, gpu)


class RaycastConfig(PoseSensorConfig):
    """An explicit factory takes precedence over the built-in backend selector."""

    raycaster: Callable[[], Raycaster] | None = None
    lidar_backend: Literal["auto", "mujoco", "embree", "gpu"] = "mujoco"
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)
    # The simulator's physics step (ns), which a sample's sequence counts: sweeps are scheduled and cast on it. None reads it from the one simulator at start; set it only where no simulator is deployed (replaying recorded samples).
    sim_step_ns: int | None = Field(default=None, gt=0)

    def simulator_step(self, modules: list[Any]) -> int:
        """The simulator's step (ns): this config's, else the one deployed simulator's."""
        if self.sim_step_ns is not None:
            return self.sim_step_ns
        worlds = meeting(SimulatedWorldSpec, modules)
        if len(worlds) != 1:
            raise ValueError(
                f"a lidar reads its timing from one simulator, found {len(worlds)}: set sim_step_ns"
            )
        return int(worlds[0].get_config()["dt_ns"])

    def prepare_raycaster(self) -> Callable[[], Raycaster]:
        """Complete native builds during module build, before acquisition starts."""
        if self.raycaster is not None:
            return self.raycaster
        if self.lidar_backend == "mujoco":
            return MujocoRaycaster
        return _native_factory(self.lidar_backend, self.gpu)

    def load_raycaster(
        self, factory: Callable[[], Raycaster], scene: UsdModel, excluded: tuple[str, ...]
    ) -> Raycaster:
        """A raycaster from ``factory`` loaded with ``scene``; the auto backend falls back to MuJoCo's for a scene the native casters cannot cast."""
        raycaster = factory()
        try:
            raycaster.load(scene, excluded)
        except UncastableSceneError as error:
            raycaster.close()
            if self.raycaster is not None or self.lidar_backend != "auto":
                raise
            logger.warning(f"Using MuJoCo for lidar: {error}")
            raycaster = MujocoRaycaster()
            raycaster.load(scene, excluded)
        return raycaster
