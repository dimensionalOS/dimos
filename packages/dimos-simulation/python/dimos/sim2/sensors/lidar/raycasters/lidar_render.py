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
from typing import Literal

from pydantic import Field

from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.lidar.config import NativeBackend, Raycaster
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuRaySceneRaycaster,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster, UncastableSceneError
from dimos.sim2.sensors.poses import PoseSensorConfig
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


_UNAVAILABLE = (ImportError, OSError, RuntimeError, subprocess.CalledProcessError)


# The casters a config may cast with, by backend, in auto's order of preference.
RaycasterFactories = dict[str, Callable[[], Raycaster]]


def _native_factories(
    backend: Literal["auto", "embree", "gpu"], gpu: GpuLidarConfig
) -> RaycasterFactories:
    """An explicit backend builds its caster; auto keeps each of a hardware ray-query adapter and Embree that works, else the built-in MuJoCo caster."""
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
        logger.info(f"GPU lidar available on {adapter}")
    except _UNAVAILABLE as gpu_error:
        unavailable.append(f"GPU unavailable ({gpu_error}).")
    try:
        ray_scene_native()
        factories["embree"] = RaySceneRaycaster
    except _UNAVAILABLE as cpu_error:
        unavailable.append(f"Embree unavailable ({cpu_error}).")
    if not factories:
        logger.warning(f"Using MuJoCo for lidar. {' '.join(unavailable)}")
        return {"mujoco": MujocoRaycaster}
    if unavailable:
        logger.info(f"Lidar casts on {', '.join(factories)}. {' '.join(unavailable)}")
    return factories


class RaycastConfig(PoseSensorConfig):
    """An explicit factory takes precedence over the built-in backend selector."""

    raycaster: Callable[[], Raycaster] | None = None
    lidar_backend: Literal["auto", "mujoco", "embree", "gpu"] = "mujoco"
    # Cast against the scene's colliders (ignoring the realistic mode's optical surfaces) instead of what a camera sees; set it where a scene builds only its colliders, with no optical geometry to cast against.
    collider_cast: bool = False
    gpu: GpuLidarConfig = Field(default_factory=GpuLidarConfig)
    # The simulator's physics step (ns), which a sample's sequence counts: sweeps are scheduled and cast on it. None reads it from the one simulator at start; set it only where no simulator is deployed (replaying recorded samples).
    sim_step_ns: int | None = Field(default=None, gt=0)

    def prepare_raycaster(self) -> RaycasterFactories:
        """Complete native builds during module build, before acquisition starts."""
        if self.raycaster is not None:
            return {"custom": self.raycaster}
        if self.lidar_backend == "mujoco":
            return {"mujoco": MujocoRaycaster}
        return _native_factories(self.lidar_backend, self.gpu)

    def load_raycaster(
        self,
        factories: RaycasterFactories,
        scene: UsdModel,
        excluded: tuple[str, ...],
        preferred: NativeBackend,
    ) -> Raycaster:
        """A raycaster loaded with ``scene``: the ``preferred`` backend's where auto has it, else the first of ``factories``; the auto backend falls back to MuJoCo's for a scene the native casters cannot cast."""
        cast_group = COLLISION_GROUP if self.collider_cast else SCENE_VISUAL_GROUP
        raycaster = factories.get(preferred, next(iter(factories.values())))()
        try:
            raycaster.load(scene, excluded, cast_group=cast_group)
        except UncastableSceneError as error:
            raycaster.close()
            if self.raycaster is not None or self.lidar_backend != "auto":
                raise
            logger.warning(f"Using MuJoCo for lidar: {error}")
            raycaster = MujocoRaycaster()
            raycaster.load(scene, excluded, cast_group=cast_group)
        return raycaster
