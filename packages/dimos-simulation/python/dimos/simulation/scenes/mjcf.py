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

"""Scenes as MuJoCo geometry."""

from __future__ import annotations

import math

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.simulation.scenes.procedural import Box, Scene

SCENE_GROUP = 0
SCENE_GROUPS: NDArray[np.uint8] = (np.arange(6) == SCENE_GROUP).astype(np.uint8)


def geom_name(index: int, box: Box) -> str:
    return f"{box.kind}_{index}"


def add_boxes(spec: mujoco.MjSpec, scene: Scene) -> None:
    """Every box of the scene as a static box geom, named by geom_name."""
    for i, box in enumerate(scene.boxes):
        geom = spec.worldbody.add_geom()
        geom.type = mujoco.mjtGeom.mjGEOM_BOX
        geom.name = geom_name(i, box)
        geom.pos = box.center
        geom.size = box.half
        geom.quat = (math.cos(box.yaw / 2), 0.0, 0.0, math.sin(box.yaw / 2))
