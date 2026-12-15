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


"""Identify a grasped load, a sliding pair and a jaw transducer from bench measurements.

These are separate experiments. A successful lift alone cannot identify
friction, mass or the force conversion of an uncalibrated motor.
"""

from typing import Annotated

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

Positive = Annotated[float, Field(gt=0)]


class LoadDynamics(BaseModel):
    """Mass of the complete object and sliding coefficient of the finger/object pair."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    mass_kg: float = Field(gt=0, le=50)
    sliding_coefficient: float = Field(gt=0, le=3)


class SlidingSample(BaseModel):
    """Forces on a coupon at constant sliding speed, after subtracting tare."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    normal_n: Positive
    tangent_n: Positive


class JawSample(BaseModel):
    """Independent per-jaw load cell and simultaneous signed shaft torque."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    force_n: float = Field(ge=0)
    shaft_nm: float


class ContactBench(BaseModel):
    """Observations from one load and pad material. Use a separate capture for validation."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    capture: str = Field(min_length=1)
    scale_kg: tuple[Positive, ...] = Field(min_length=2)
    sliding: tuple[SlidingSample, ...] = Field(min_length=2)
    jaws: dict[str, tuple[JawSample, ...]] = Field(min_length=1)


class JawFit(BaseModel):
    """Estimated per-jaw normal force equals (zero_nm - shaft_nm) times n_per_nm."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    zero_nm: float
    n_per_nm: Positive
    validation_rmse_n: float = Field(ge=0)


class ContactFit(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    mass_kg: Positive
    sliding_coefficient: Positive
    jaws: dict[str, JawFit]
    validation_mass_rmse_kg: float = Field(ge=0)
    validation_drag_rmse_n: float = Field(ge=0)


def fit_contact(fit: ContactBench, validation: ContactBench) -> ContactFit:
    """Least squares with a zero-intercept Coulomb model and one offset per motor."""
    if fit.capture == validation.capture or fit.jaws.keys() != validation.jaws.keys():
        raise ValueError("Use independent captures of the same jaws")
    mass = float(np.mean(fit.scale_kg))
    normal = np.array([s.normal_n for s in fit.sliding])
    tangent = np.array([s.tangent_n for s in fit.sliding])
    if len(np.unique(normal)) < 2:
        raise ValueError("Slide the material at two or more distinct normal loads")
    coefficient = float(normal @ tangent / (normal @ normal))
    drag_error = [s.tangent_n - coefficient * s.normal_n for s in validation.sliding]
    jaws = {}
    for key, readings in fit.jaws.items():
        loads = np.array([r.force_n for r in readings])
        if len(np.unique(loads)) < 3 or len({r.force_n for r in validation.jaws[key]}) < 2:
            raise ValueError(f"{key} needs a load sweep and independent checks")
        # Applied force is the controlled variable. Regress motor output
        # against it rather than treating torque noise as exact input.
        design = np.column_stack((np.ones_like(loads), -loads))
        zero, nm_per_n = np.linalg.lstsq(design, [r.shaft_nm for r in readings], rcond=None)[0]
        if nm_per_n <= 1e-8:
            raise ValueError(f"{key} needs a negative closing effort response")
        residual = [(zero - r.shaft_nm) / nm_per_n - r.force_n for r in validation.jaws[key]]
        jaws[key] = JawFit(
            zero_nm=zero,
            n_per_nm=1 / nm_per_n,
            validation_rmse_n=float(np.sqrt(np.mean(np.square(residual)))),
        )
    return ContactFit(
        mass_kg=mass,
        sliding_coefficient=coefficient,
        jaws=jaws,
        validation_mass_rmse_kg=float(
            np.sqrt(np.mean(np.square(np.asarray(validation.scale_kg) - mass)))
        ),
        validation_drag_rmse_n=float(np.sqrt(np.mean(np.square(drag_error)))),
    )
