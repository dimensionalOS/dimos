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

"""The rays aic_premap maps a scene with, offline: MuJoCo's own mj_ray, which casts a heightfield (ColliderPolicy's ground) as no sim2 lidar's ray scene does. No scan pattern, device model or physics step."""

import math

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.simulation.sim_world.body import SCENE_VISUAL_GROUP


class PremapRaycaster:
    def load(
        self,
        scene: UsdModel,
        *,
        cast_group: int = SCENE_VISUAL_GROUP,
    ) -> None:
        self.geometry = MujocoGeometry(
            build_optical_scene(scene, cast_group=cast_group).compile(), scene_revision(scene)
        )
        self.geometry.select_surfaces(())
        # Static geometry's world pose: the premap's scene never moves.
        mujoco.mj_kinematics(self.geometry.model, self.geometry.data)
        # mj_ray's group mask: cast_group's surfaces only.
        self._groups = np.zeros(len(mujoco.MjvOption().geomgroup), dtype=np.uint8)
        self._groups[cast_group] = 1

    def cast(
        self,
        origins: NDArray[np.float64],
        directions: NDArray[np.float64],
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        if origins.shape != directions.shape or origins.ndim != 2 or origins.shape[1] != 3:
            raise ValueError("ray origins and directions must be matching N x 3 arrays")
        distances = np.empty(len(directions))
        hit = np.empty(len(directions), dtype=np.int32)
        normals = np.zeros_like(directions)
        if len(origins) and np.all(origins == origins[0]):
            mujoco.mj_multiRay(
                self.geometry.model,
                self.geometry.data,
                origins[0],
                directions.ravel(),
                self._groups,
                True,
                -1,
                hit,
                distances,
                normals.ravel(),
                len(directions),
                math.inf,
            )
        else:
            for ray, (origin, direction) in enumerate(zip(origins, directions, strict=True)):
                mujoco.mj_multiRay(
                    self.geometry.model,
                    self.geometry.data,
                    origin,
                    direction,
                    self._groups,
                    True,
                    -1,
                    hit[ray : ray + 1],
                    distances[ray : ray + 1],
                    normals[ray],
                    1,
                    math.inf,
                )
        return distances, normals
