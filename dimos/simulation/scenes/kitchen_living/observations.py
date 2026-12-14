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

"""Measurements supplied by the apartment when object contacts are enabled."""

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator
from typing_extensions import Self

from dimos.manipulation.surfaces import WorkSurface
from dimos.sim2.contacts import ContactSnapshot
from dimos.simulation.scenes.kitchen_living.table import COUNTER, TABLE, TableFixture


class NearbyBody(BaseModel):
    """The sphere enclosing a movable object about its tracked origin."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    name: str = Field(min_length=1)
    position: tuple[float, float, float]
    radius_m: float = Field(gt=0)


class KitchenObject(BaseModel):
    """Privileged simulation measurement with authored dimensions in metres.

    The contact snapshot uses the short entity name from the world stream.
    Body paths in each contact are absolute names in the compiled model.
    """

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)
    # World from the main spawn. The G1 reports simulator odometry relative
    # to this frame, including when spawned at a rotated approach pose.
    main_pose: tuple[float, float, float, float, float, float, float]  # xyz, xyzw
    frame_id: str = Field(min_length=1)
    body_path: str = Field(min_length=1)
    size: tuple[float, float, float]
    snapshot: ContactSnapshot
    # None means that at least one expected body is unobserved. An empty
    # tuple is evidence that the scene contains no other movable bodies.
    neighbors: tuple[NearbyBody, ...] | None
    table_fixture: TableFixture | None = None

    @property
    def surface(self) -> WorkSurface | None:
        """Known support below the object in scene coordinates, even while carried."""
        point = self.snapshot.pose[:3]
        if self.table_fixture:
            return self.table_fixture.support(point)
        return next((patch for patch in (TABLE, COUNTER) if patch.contains(point)), None)

    @field_validator("size")
    @classmethod
    def validate_size(cls, size: tuple[float, float, float]) -> tuple[float, float, float]:
        if min(size) <= 0:
            raise ValueError("Object dimensions must be positive")
        return size


class KitchenFrame(BaseModel):
    """One solve per message, so latest-value delivery cannot split an observation."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    objects: tuple[KitchenObject, ...] = Field(min_length=1)

    @property
    def ts(self) -> float:
        return self.objects[0].snapshot.ts

    @model_validator(mode="after")
    def consistent(self) -> Self:
        first = self.objects[0]
        if len({item.snapshot.entity for item in self.objects}) != len(self.objects):
            raise ValueError("Duplicate object measurement")
        for item in self.objects[1:]:
            if (
                item.snapshot.ts != self.ts
                or item.frame_id != first.frame_id
                or item.main_pose != first.main_pose
                or item.snapshot.backend != first.snapshot.backend
                or item.table_fixture != first.table_fixture
            ):
                raise ValueError("Object measurements must share one solve, frame and scene")
        return self
