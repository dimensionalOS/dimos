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

"""Learned approach, barrel grasp and insertion targets in the measured worktop frame."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict
from scipy.spatial.transform import Rotation

Array = NDArray[np.float64]
XY = tuple[float, float]
XYZ = tuple[float, float, float]
Column = tuple[XY, XY]


def approach_features(distance: float, transfer: float) -> Array:
    """Lengths of the two reaches from the working shoulder, in decimetres."""
    return np.array([(distance - 0.45) / 0.1, (transfer - 0.45) / 0.1, 1.0])


def reach_features(forward: float, lateral: float, side: int, tip: Array) -> Array:
    """Continuous context shared by the trainer and both arms, relative to the bottle."""
    x, y, z = tip
    return np.array(
        [
            (forward - 0.48) / 0.05,
            (lateral - 0.15) / 0.05,
            side,
            (x - 0.01) / 0.01,
            y * side / 0.01,
            (z - 0.28) / 0.02,
            1.0,
        ]
    )


def pocket_index(hand: int, pocket: XYZ) -> tuple[int, int, int]:
    """Mirror outer rows around the tote midline and center slots around the active hand."""
    x, y, _ = pocket
    return int(x > 0), int(y != 0), int(np.sign(y)) if y else 2 * hand - 1


class ReachActor(BaseModel):
    """Two action values, a mirrored pre-grasp residual, and measured release biases.

    The first action is a direct reach, the second is a stance change. Each
    model consumes one observation per decision and produces no motor commands.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    approach: tuple[XY, XY, XY]
    reach: tuple[XYZ, XYZ, XYZ, XYZ, XYZ, XYZ, XYZ]
    release: tuple[Column, Column]
    alignment: tuple[XY, XY]

    def prefer_direct(self, distance: float, transfer: float) -> bool:
        direct, step = approach_features(distance, transfer) @ self.approach
        return bool(direct > step)

    def correction(self, forward: float, lateral: float, hand: int, tip: Array) -> Array:
        side = 2 * hand - 1
        context = reach_features(forward, lateral, side, tip)
        return np.asarray(context @ self.reach * np.array([1.0, side, 1.0]), dtype=np.float64)

    def sweep(self, hand: int, pregrasp_y: float) -> float:
        """Compensate lateral tracking error before the pads reach the pump paddle."""
        slope, bias = self.alignment[hand]
        return slope * pregrasp_y + bias

    def insertion(self, hand: int, pocket: XYZ, yaw_rad: float) -> Array:
        column, outer, side = pocket_index(hand, pocket)
        x, y = self.release[column][outer]
        return np.asarray(
            Rotation.from_euler("z", yaw_rad).apply([x, side * y, 0.0]), dtype=np.float64
        )
