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


"""Apply a measured or perturbed load to an isolated MuJoCo evaluation plant."""

from collections.abc import Sequence
from typing import Any

import mujoco
import numpy as np
from pydantic import BaseModel, ConfigDict, Field


class LoadDynamics(BaseModel):
    """Mass of the complete object and sliding coefficient of the finger/object pair."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    mass_kg: float = Field(gt=0, le=50)
    sliding_coefficient: float = Field(gt=0, le=3)


def apply_load(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    pads: Sequence[str],
    dynamics: LoadDynamics,
    *,
    cap_friction: bool = False,
) -> dict[str, Any]:
    """Scale inertia for unchanged mass distribution. Set both equal-priority surfaces.

    The sensitivity benchmark caps the authored coefficients instead. In
    both cases changing the object's material also affects other contacts
    with that object. The loaded bench must use the same material pair.
    """
    if not pads or len({body_name, *pads}) != 1 + len(pads):
        raise ValueError("Provide separate load and pad bodies")
    body = model.body(body_name).id
    original_mass = float(model.body_mass[body])
    if original_mass <= 0 or data.time > 0:
        raise ValueError("Apply the load before starting a dynamic scene")
    bodies = [body, *[model.body(name).id for name in pads]]
    geoms = np.flatnonzero(
        np.isin(model.geom_bodyid, bodies)
        & ((model.geom_contype != 0) | (model.geom_conaffinity != 0))
    )
    if set(model.geom_bodyid[geoms]) != set(bodies):
        raise ValueError("Missing collision geometry on the load or a pad")
    if model.npair or np.any(model.geom_priority[geoms] != 0):
        raise ValueError("Expected default-priority geom contacts, without explicit pairs")
    factor = dynamics.mass_kg / original_mass
    model.body_mass[body] = dynamics.mass_kg
    model.body_inertia[body] *= factor
    original_friction = model.geom_friction[geoms, 0].copy()
    coefficient = dynamics.sliding_coefficient
    model.geom_friction[geoms, 0] = (
        np.minimum(original_friction, coefficient) if cap_friction else coefficient
    )
    mujoco.mj_setConst(model, mujoco.MjData(model))  # type: ignore[attr-defined]
    mujoco.mj_forward(model, data)
    return {
        "mass_before_kg": original_mass,
        "mass_after_kg": float(model.body_mass[body]),
        "inertia_scale": factor,
        "grip_sliding_friction": coefficient,
        "geoms": [model.geom(int(g)).name for g in geoms],
        "sliding_friction_before": original_friction.tolist(),
        "sliding_friction_after": model.geom_friction[geoms, 0].tolist(),
        "torsional_and_rolling_friction": "unchanged",
    }
