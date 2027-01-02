# Copyright 2027 Dimensional Inc.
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


"""Fit one display response for a capture, following SceneAnything supplement S1."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.optimize import least_squares
from typing_extensions import Self

from dimos.real2sim.survey.appearance import display_rgb, linear_rgb

_MIN_GAMMA, _MAX_GAMMA = 0.9, 1.1
_MAX_INVERSE_SHOULDER = 1 / 8


class CameraResponse(BaseModel):
    """A fixed mapping from linearized Sim2 RGB to the recorded camera's display RGB."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    exposure_stops: float
    white_balance: tuple[float, float, float]
    gamma: float = Field(ge=_MIN_GAMMA, le=_MAX_GAMMA)
    inverse_shoulder: float = Field(ge=0, le=_MAX_INVERSE_SHOULDER)

    @model_validator(mode="after")
    def normalized_balance(self) -> Self:
        if min(self.white_balance) <= 0 or self.white_balance[1] != 1:
            raise ValueError("White balance gains must be positive with green fixed at one")
        return self

    def _gain(self, offsets: NDArray[np.float64]) -> NDArray[np.float64]:
        return np.asarray(np.exp2(self.exposure_stops + offsets) * self.white_balance, dtype=float)

    def display(
        self, linear: NDArray[np.float64], offsets: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """Apply measured exposure offsets in stops and encode to display sRGB in [0, 1]."""
        value = (linear * self._gain(offsets)) ** self.gamma
        return display_rgb(np.clip(value / (1 + self.inverse_shoulder * value), 0, 1))

    def inverse(
        self, srgb: NDArray[np.float64], offsets: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """Recover the linearized render where the recording has not clipped."""
        value = linear_rgb(srgb)
        exposed = (value / (1 - self.inverse_shoulder * value)) ** (1 / self.gamma)
        return np.asarray(exposed / self._gain(offsets), dtype=float)


def fit_response(
    linear: NDArray[np.float64], srgb: NDArray[np.float64], offsets: NDArray[np.float64]
) -> CameraResponse:
    """Fit paired RGB medians using the same response across views and measured offsets."""
    if linear.shape != srgb.shape or linear.shape[-1:] != (3,) or not linear.size:
        raise ValueError("Expected paired RGB medians")

    def response(x: NDArray[np.float64]) -> CameraResponse:
        red, green, blue, gamma, shoulder = x
        return CameraResponse(
            exposure_stops=green,
            white_balance=(np.exp2(red - green), 1.0, np.exp2(blue - green)),
            gamma=gamma,
            inverse_shoulder=shoulder,
        )

    def residual(x: NDArray[np.float64]) -> NDArray[np.float64]:
        # Express residuals in code values for the 8-bit camera.
        return (255 * (response(x).display(linear, offsets) - srgb)).ravel()

    fit = least_squares(
        residual,
        [0, 0, 0, 1, 0],
        bounds=(
            [-np.inf, -np.inf, -np.inf, _MIN_GAMMA, 0],
            [np.inf, np.inf, np.inf, _MAX_GAMMA, _MAX_INVERSE_SHOULDER],
        ),
        loss="soft_l1",
    )
    if not fit.success:
        raise ValueError(f"Camera response fit failed: {fit.message}")
    if np.linalg.matrix_rank(fit.jac) < fit.x.size:
        raise ValueError("RGB medians do not identify the camera response")
    return response(fit.x)
