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

"""Scene input for rehearsing a reviewed tabletop region with the existing tote asset."""

from math import cos, sin
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

Positive = Annotated[float, Field(gt=0)]
Digest = Annotated[str, Field(pattern=r"^[a-f0-9]{64}$")]

# Root of the task frame translated into the scene's existing pickup coordinates.
# A fixture uses a rigid alignment. Its measured dimensions stay in metres.
PICKUP_XY = (-0.47, 0.08)
SAGE_XY = (-1.94, 0.08)  # opposite end of the authored sorting table
SMALL_SIZE = (0.30, 0.20, 0.15)


class TableFixture(BaseModel):
    """Task-scale proxy. X points out of the near table edge, Y to the operator's right.

    The survey supplies the table and tote geometry. The author confirms
    clearance and the use of an approximate tote, floor and contact material.
    A table proxy can't support a destination or path outside this region.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    schema_version: Literal[1] = 1
    video_sha256: Digest
    survey_sha256: Digest
    # Dimensions ordered along the outward axis, across the edge, then up.
    table_m: tuple[Positive, Positive, Positive]
    rim_envelope_m: tuple[Positive, Positive, Positive]
    # Offset from tabletop centre, yaw in radians from table X.
    pickup_m: tuple[float, float]
    yaw_rad: float
    # Reviewed allowed CENTRES relative to pickup along the Y axis. The
    # author must inspect the full object and gripper sweep at each end.
    clear_interval_m: tuple[float, float]
    review: str = Field(min_length=10)
    # Sensitivity to omitting a view and maximum rectangle fit error.
    scale_sensitivity: float = Field(ge=0, le=0.02)
    landmark_sensitivity_m: float = Field(ge=0, le=0.012)
    fit_error_m: float = Field(ge=0, le=0.015)

    @model_validator(mode="after")
    def check_geometry(self) -> Self:
        length, width, height = self.table_m
        if max(length, width) > 10 or not 0.1 <= height <= 2:
            raise ValueError("Check tabletop dimensions in metres")
        if any(abs(a - b) > 0.015 for a, b in zip(self.rim_envelope_m, SMALL_SIZE, strict=True)):
            raise ValueError("Observed envelope is incompatible with the small tote proxy")
        low, high = self.clear_interval_m
        if not low <= 0 <= high:
            raise ValueError("The reviewed strip must include the pickup position")
        x, y = self.pickup_m
        c, s = abs(cos(self.yaw_rad)), abs(sin(self.yaw_rad))
        dx, dy, _ = SMALL_SIZE
        margin = 0.02 + max(self.landmark_sensitivity_m, self.fit_error_m)
        if (
            abs(x) + (dx * c + dy * s) / 2 + margin > length / 2
            or max(abs(y + low), abs(y + high)) + (dx * s + dy * c) / 2 + margin > width / 2
        ):
            raise ValueError("Tote footprint or reviewed movement exceeds the support")
        return self

    @property
    def top_center(self) -> tuple[float, float, float]:
        return PICKUP_XY[0] - self.pickup_m[0], PICKUP_XY[1] - self.pickup_m[1], self.table_m[2]
