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

"""One learned pitch command above a two-hand grasp. All rotations are WXYZ."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict
from scipy.spatial.transform import Rotation

FloatArray = NDArray[np.float64]
GRIP_PIVOT_M = 0.154

# One actor action per five 50 Hz SONIC ticks. The dynamics learner models
# exactly the same first-order response over that interval.
ACTION_STRIDE = 5
PITCH_RESPONSE = 0.07


def pitch_about_grip(
    xyz: FloatArray, wxyz: FloatArray, pitch_rad: float, pivot_m: float = GRIP_PIVOT_M
) -> tuple[FloatArray, FloatArray]:
    """Rotate both wrists in the sagittal plane, holding both pinch centers fixed."""
    if pitch_rad == 0:
        return xyz, wxyz
    turn = Rotation.from_quat(wxyz, scalar_first=True)
    corrected = Rotation.from_euler("y", pitch_rad) * turn
    pivot = [pivot_m, 0.0, 0.0]
    return xyz + turn.apply(pivot) - corrected.apply(pivot), corrected.as_quat(scalar_first=True)


def carry_observation(wxyz: FloatArray) -> FloatArray:
    """Level-frame pelvis and two wrist orientations to yaw-independent projections."""
    # The last row of each rotation is world up expressed in that link's axes.
    up = Rotation.from_quat(wxyz[[0, 4, 5]], scalar_first=True).as_matrix()[:, 2]
    return np.array([up[0, 0], up[0, 1], up[1, 2], up[2, 2]])


class CarryActor(BaseModel):
    """Portable tanh actor. The fifth input is the previous filtered pitch in radians."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    weights: tuple[float, float, float, float, float]
    bias: float
    scale_rad: float


class CarryPitch:
    """Filter one actor's outputs for the lifetime of a single transfer."""

    def __init__(self, actor: CarryActor) -> None:
        self.actor = actor
        self.tick = 0
        self.target = 0.0
        self.pitch = 0.0

    def step(self, measured_wxyz: FloatArray, remaining_s: float) -> float:
        if self.tick % ACTION_STRIDE == 0:
            inputs = (*carry_observation(measured_wxyz), self.pitch)
            value = np.dot(self.actor.weights, inputs) + self.actor.bias
            self.target = self.actor.scale_rad * float(np.tanh(value))
        # Blend back to the original set-down reference before the walk ends.
        envelope = float(np.clip(remaining_s / 1.9, 0, 1))
        self.pitch += PITCH_RESPONSE * (envelope * self.target - self.pitch)
        self.tick += 1
        return self.pitch
