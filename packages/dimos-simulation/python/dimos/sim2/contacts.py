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

"""Coherent contact measurements carried on the existing world observation channel."""

import math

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
        if not math.isclose(math.fsum(axis * axis for axis in value), 1.0):
            raise ValueError("Contact normal must be a unit vector")
        return value


class ContactSnapshot(BaseModel):
    """One entity's contacts and root state at one physics instant, in world axes; empty contacts means none measured."""

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)

    ts: float
    entity: str
    backend: str
    pose: tuple[float, float, float, float, float, float, float]
    velocity: tuple[float, float, float, float, float, float]
    contacts: tuple[ContactForce, ...]
