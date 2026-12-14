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

from dimos.manipulation.surfaces import WorkSurface

Positive = Annotated[float, Field(gt=0)]
Digest = Annotated[str, Field(pattern=r"^[a-f0-9]{64}$")]

# Root of the task frame translated into the scene's existing pickup coordinates.
# A fixture uses a rigid alignment. Its measured dimensions stay in metres.
PICKUP_XY = (-0.47, 0.08)
SAGE_XY = (-1.94, 0.08)  # opposite end of the authored sorting table
SMALL_SIZE = (0.30, 0.20, 0.15)

# These instances share the hollow collision mesh and base-centred frame.
# An arbitrary box with the same bounding dimensions has no verified rim.
RIMMED_TOTES = {
    "tote_sand": "Sand tote",
    "tote_sage": "Sage tote",
    "tote_stack_lower": "Lower tote",
    "tote_stack_upper": "Upper tote",
}


# Usable patches of the authored collision tops, inset from the lips and
# excluding the sink. Only these sides have space for a standing approach.
TABLE = WorkSurface(
    "Sorting table", (-2.20, -0.26), (-0.44, 0.34), 0.72, ("+x", "-x", "+y"), edge_inset=0.08
)
COUNTER = WorkSurface(
    "Kitchen counter", (-1.64, -0.18), (2.33, 2.85), 0.9125, ("-y",), edge_inset=0.08
)


class TableObstacle(BaseModel):
    """Fixed exclusion on the support. Its landmark locates the top centre.

    The author specifies a conservative size along the table axes. Include
    handles, measurement error and any unobserved protrusions in this size.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    landmark: str = Field(pattern=r"^[A-Za-z][A-Za-z0-9_-]{0,62}$")
    offset_m: tuple[float, float]  # relative to the nominal pickup
    size_m: tuple[Positive, Positive, Positive]

    @property
    def xy(self) -> tuple[float, float]:
        return PICKUP_XY[0] + self.offset_m[0], PICKUP_XY[1] + self.offset_m[1]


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
    # Signed X offsets from pickup. Older surveys only checked the line at X=0.
    clear_depth_m: tuple[float, float] | None = None
    obstacles: tuple[TableObstacle, ...] = Field(default=(), exclude_if=lambda v: not v)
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
        back, front = self.clear_depth_m or (0.0, 0.0)
        if not low <= 0 <= high or not back <= 0 <= front:
            raise ValueError("The reviewed strip or patch must include the pickup position")
        x, y = self.pickup_m
        c, s = abs(cos(self.yaw_rad)), abs(sin(self.yaw_rad))
        dx, dy, _ = SMALL_SIZE
        margin = 0.02 + max(self.landmark_sensitivity_m, self.fit_error_m)
        if len({box.landmark for box in self.obstacles}) != len(self.obstacles):
            raise ValueError("Each table obstacle needs a distinct landmark")
        for box in self.obstacles:
            ox, oy = box.offset_m
            lx, ly, _ = box.size_m
            if abs(x + ox) + lx / 2 > length / 2 or abs(y + oy) + ly / 2 > width / 2:
                raise ValueError(f"{box.landmark} extends outside the tabletop")
            if (
                abs(ox) <= (dx * c + dy * s + lx) / 2 + margin
                and abs(oy) <= (dx * s + dy * c + ly) / 2 + margin
            ):
                raise ValueError(f"{box.landmark} overlaps the pickup or its tracking margin")
        if (
            max(abs(x + back), abs(x + front)) + (dx * c + dy * s) / 2 + margin > length / 2
            or max(abs(y + low), abs(y + high)) + (dx * s + dy * c) / 2 + margin > width / 2
        ):
            raise ValueError("Tote footprint or reviewed movement exceeds the support")
        return self

    def contains(self, x: float, y: float) -> bool:
        """Whether the requested tote centre is in the reviewed patch in task coordinates."""
        back, front = self.clear_depth_m or (0.0, 0.0)
        low, high = self.clear_interval_m
        u, v = x - PICKUP_XY[0], y - PICKUP_XY[1]
        return back - 1e-8 <= u <= front + 1e-8 and low - 1e-8 <= v <= high + 1e-8

    def destination(
        self, *, outward_m: float = 0.0, right_m: float = 0.0
    ) -> tuple[float, float, float]:
        """Resolve a local placement at this survey's measured height."""
        x, y = PICKUP_XY[0] + outward_m, PICKUP_XY[1] + right_m
        if not self.contains(x, y):
            raise ValueError("Destination outside the reviewed strip or patch")
        return x, y, self.table_m[2]

    @property
    def top_center(self) -> tuple[float, float, float]:
        return PICKUP_XY[0] - self.pickup_m[0], PICKUP_XY[1] - self.pickup_m[1], self.table_m[2]

    @property
    def surface(self) -> WorkSurface:
        """Reconstructed top in the survey's work frame. The approved patch is narrower."""
        x, y, z = self.top_center
        length, width, _ = self.table_m
        return WorkSurface(
            "Surveyed table",
            (x - length / 2, x + length / 2),
            (y - width / 2, y + width / 2),
            z,
            ("+x",),
        )
