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

"""Offline collision labels for recorded G1 grasps. No controller inputs."""

from __future__ import annotations

from itertools import product

import mujoco as mj
import numpy as np
from numpy.typing import NDArray

from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.packing_score import PackingBodies

Array = NDArray[np.float64]


class FingerClearance:
    """Minimum signed gap per jaw and load body, in meters.

    Rows follow the active pair in DEX1_PADS. Columns follow bodies.loads.
    Measure the whole rim assembly, including walls, ribs and handles. The
    bottom and visual geometry are excluded. The bottle being grasped is
    included so the teacher can distinguish an intended pinch from contact
    with another object.
    """

    def __init__(self, model: mj.MjModel, bodies: PackingBodies) -> None:
        self.model = model
        colliders = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        colliders[model.geom(bodies.bottom).id] = False

        def solids(name: str) -> list[int]:
            return [
                int(i)
                for i in np.flatnonzero(colliders & (model.geom_bodyid == model.body(name).id))
            ]

        loads = [solids(name) for name in bodies.loads]
        fingers = [solids(name) for name in DEX1_PADS]
        self._pairs = [[tuple(product(finger, load)) for load in loads] for finger in fingers]
        self.joints = np.array([model.joint(f"{name}_joint").id for name in DEX1_PADS]).reshape(
            -1, 2
        )
        self.address = model.jnt_qposadr[self.joints]

    def _query(self, data: mj.MjData, hand: int, nearest: Array | None) -> Array:
        model = self.model
        distance = mj.mj_geomDistance  # type: ignore[attr-defined]
        line = np.empty(6) if nearest is not None else None
        result = np.empty((2, len(self._pairs[0])))
        for jaw, groups in enumerate(self._pairs[2 * hand : 2 * hand + 2]):
            for column, pairs in enumerate(groups):
                best = np.inf
                for a, b in pairs:
                    gap = distance(model, data, a, b, mj.mjMAXVAL, line)  # type: ignore[attr-defined]
                    if gap < best:
                        best = gap
                        if nearest is not None:
                            nearest[jaw, column] = line
                result[jaw, column] = best
        return result

    def __call__(self, data: mj.MjData, hand: int) -> Array:
        """Read the present pose without advancing, re-solving or modifying the simulation."""
        return self._query(data, hand, None)

    def gradient(self, data: mj.MjData, hand: int) -> tuple[Array, Array]:
        """Return gaps and their world-XYZ derivatives for a translation of each jaw.

        The signed nearest-point segment gives the local derivative, including
        penetration. At exact zero the segment has no direction. A change of
        nearest feature can change the derivative discontinuously.
        """
        nearest = np.empty((2, len(self._pairs[0]), 6))
        gaps = self._query(data, hand, nearest)
        diff = nearest[..., :3] - nearest[..., 3:]
        grad = np.divide(diff, gaps[..., None], out=np.zeros_like(diff), where=gaps[..., None] != 0)
        return gaps, grad
