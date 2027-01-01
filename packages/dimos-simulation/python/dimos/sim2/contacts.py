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

"""Coherent contact measurements carried on the existing world observation channel."""

from pydantic import BaseModel, ConfigDict, Field, field_validator

CONTACT_STATE = "contact_state"


class ContactForce(BaseModel):
    model_config = ConfigDict(frozen=True, allow_inf_nan=False)

    body_a: str
    body_b: str
    point: tuple[float, float, float]
    # MuJoCo convention: from A to B; the normal force on A has opposite sign.
    normal_on_b: tuple[float, float, float]
    normal_force_n: float = Field(ge=0)

    @field_validator("normal_on_b")
    @classmethod
    def unit_normal(cls, value: tuple[float, float, float]) -> tuple[float, float, float]:
        if abs(sum(v * v for v in value) - 1) > 1e-6:
            raise ValueError("Contact normal must be a unit vector")
        return value


class ContactSnapshot(BaseModel):
    """One entity's measured contacts and root state at the same physics instant.

    Positions, XYZW orientation and linear-then-angular velocity use world axes.
    A complete empty contacts tuple means measured no contact; absence of this
    metadata means the backend does not supply the capability. No inference of
    ground support is made here, and forces are never fabricated for backends
    without contact-force measurements.
    """

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)

    ts: float
    entity: str
    backend: str
    pose: tuple[float, float, float, float, float, float, float]
    velocity: tuple[float, float, float, float, float, float]
    contacts: tuple[ContactForce, ...]
