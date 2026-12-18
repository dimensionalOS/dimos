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

"""Passive joint dynamics of one installed device, independent of controller gains."""

from __future__ import annotations

from hashlib import sha256
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

Digest = Annotated[str, Field(pattern=r"^[0-9a-f]{64}$")]
Property = Literal["armature", "damping", "frictionloss"]


class JointValue(BaseModel):
    """Absolute SI value, on a single revolute (rad) or prismatic (m) joint.

    Armature is reflected inertia or mass. Damping is viscous force per velocity,
    frictionloss is Coulomb force. Rotational joints use torque instead of force.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    joint: str = Field(pattern=r"^[^/]+$")
    property: Property
    value: float = Field(ge=0)


class DynamicsCalibration(BaseModel):
    """One calibrated model. Mount names are assigned when composing a simulation.

    The input captures belong to the fit only. Validation evidence references
    this revision and can be extended without changing it.
    """

    model_config = ConfigDict(frozen=True, extra="forbid")
    schema_version: Literal[1]
    unit: str = Field(min_length=1)
    model_sha256: Digest
    fit_sha256: tuple[Digest, ...] = Field(min_length=1)
    values: tuple[JointValue, ...] = Field(min_length=1)

    @model_validator(mode="after")
    def unique_properties(self) -> Self:
        if len({(p.joint, p.property) for p in self.values}) != len(self.values):
            raise ValueError("A joint property can be set only once")
        return self

    @property
    def revision(self) -> str:
        return sha256(self.model_dump_json().encode()).hexdigest()

    @classmethod
    def load(cls, path: Path) -> Self:
        return cls.model_validate_json(path.read_bytes())

    def save(self, path: Path) -> None:
        path.write_text(self.model_dump_json(indent=2) + "\n")
