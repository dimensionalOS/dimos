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

"""Surveyed supports, clearances and bindings for horizontal, rimmed tote transfers."""

from math import cos, sin
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

from dimos.manipulation.surfaces import WorkSurface

Positive = Annotated[float, Field(gt=0)]
Digest = Annotated[str, Field(pattern=r"^[a-f0-9]{64}$")]
SiteId = Annotated[str, Field(pattern=r"^[A-Za-z][A-Za-z0-9_-]{0,40}$")]


class TransferRoles(BaseModel):
    """IDs in the operator's workspace, independent of simulation assets and tag numbers."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    item: SiteId
    item_name: str = Field(min_length=1, max_length=80)
    source: SiteId
    source_name: str = Field(min_length=1, max_length=80)
    destination: SiteId

    @model_validator(mode="after")
    def distinct(self) -> Self:
        if len({self.item, self.source, self.destination}) != 3:
            raise ValueError("Object and worktop IDs must be distinct")
        return self


# A surveyed frame uses a standard origin and axes at the near pickup.
# A fixture uses a rigid alignment. Its measured dimensions stay in metres.
PICKUP_XY = (-0.47, 0.08)
SMALL_SIZE = (0.30, 0.20, 0.15)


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


class DeliverySurface(BaseModel):
    """Second measured worktop, in the same level frame as the pickup.

    The near (-Y) edge is physical. A rear edge hidden from the camera can
    instead be bounded by a separately reviewed usable depth. The operator
    checks the landing and approach, including space for the robot.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    name: str = Field(min_length=1, max_length=80)
    x_m: tuple[float, float]
    y_m: tuple[float, float]
    height_m: Positive
    landing_xy_m: tuple[float, float]
    rear_edge: Literal["observed", "reviewed_bound"] = "observed"
    review: str = Field(min_length=10)

    @property
    def reviewed_depth_m(self) -> float | None:
        return self.y_m[1] - self.y_m[0] if self.rear_edge == "reviewed_bound" else None

    @property
    def surface(self) -> WorkSurface:
        return WorkSurface(self.name, self.x_m, self.y_m, self.height_m, ("-y",))

    @property
    def goal(self) -> tuple[float, float, float]:
        return (*self.landing_xy_m, self.height_m)

    @model_validator(mode="after")
    def check_landing(self) -> Self:
        if self.height_m > 2 or any(
            not 0.35 <= high - low <= 10 for low, high in (self.x_m, self.y_m)
        ):
            raise ValueError("Check delivery surface dimensions in metres")
        if not self.surface.contains(self.goal):
            raise ValueError("Landing lacks clear space inside the delivery surface")
        return self


class TableFixture(BaseModel):
    """Task-scale proxy. X points out of the near table edge, Y to the operator's right.

    The survey supplies the table and tote geometry. The author confirms
    clearance and the use of an approximate tote, floor and contact material.
    Crossing to another worktop requires a separate reviewed delivery region.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    schema_version: Literal[1] = 1
    video_sha256: Digest
    survey_sha256: Digest
    roles: TransferRoles | None = Field(default=None, exclude_if=lambda v: v is None)
    # Dimensions ordered along the outward axis, across the edge, then up.
    table_m: tuple[Positive, Positive, Positive]
    rim_envelope_m: tuple[Positive, Positive, Positive]
    # Independent outside dimensions. A few mm of photogrammetry error is
    # significant against a 15 mm rim. Older reviews used the stock tote.
    tote_m: tuple[Positive, Positive, Positive] = Field(
        default=SMALL_SIZE, exclude_if=lambda size: size == SMALL_SIZE
    )
    # Offset from tabletop centre, yaw in radians from table X.
    pickup_m: tuple[float, float]
    yaw_rad: float
    # Reviewed allowed CENTRES relative to pickup along the Y axis. The
    # author must inspect the full object and gripper sweep at each end.
    clear_interval_m: tuple[float, float]
    # Signed X offsets from pickup. Older surveys only checked the line at X=0.
    clear_depth_m: tuple[float, float] | None = None
    obstacles: tuple[TableObstacle, ...] = Field(default=(), exclude_if=lambda v: not v)
    delivery: DeliverySurface | None = Field(default=None, exclude_if=lambda v: v is None)
    review: str = Field(min_length=10)
    # Sensitivity to omitting a view and maximum rectangle fit error.
    scale_sensitivity: float = Field(ge=0, le=0.02)
    landmark_sensitivity_m: float = Field(ge=0, le=0.012)
    fit_error_m: float = Field(ge=0, le=0.015)

    @model_validator(mode="after")
    def check_geometry(self) -> Self:
        if self.roles and not self.delivery:
            raise ValueError("A delivery binding needs a surveyed destination")
        length, width, height = self.table_m
        if max(length, width) > 10 or not 0.1 <= height <= 2:
            raise ValueError("Check tabletop dimensions in metres")
        if self.delivery and self.delivery.y_m[0] <= self.surface.y[1]:
            raise ValueError("Delivery and pickup surfaces need a clear aisle between them")
        dx, dy, dz = self.tote_m
        if dx < dy or any(
            abs(a - b) > 0.015 for a, b in zip(self.rim_envelope_m, self.tote_m, strict=True)
        ):
            raise ValueError(
                "Check the measured tote against the reconstructed long and short rims"
            )
        # A quarter turn places the long rim along Y. Leave 4 cm on each side.
        if self.delivery and not self.delivery.surface.fits(
            self.delivery.goal, (dy + 0.08, dx + 0.08, dz), 0
        ):
            raise ValueError("Landing lacks clear space around the delivered tote")
        low, high = self.clear_interval_m
        back, front = self.clear_depth_m or (0.0, 0.0)
        if not low <= 0 <= high or not back <= 0 <= front:
            raise ValueError("The reviewed strip or patch must include the pickup position")
        x, y = self.pickup_m
        c, s = abs(cos(self.yaw_rad)), abs(sin(self.yaw_rad))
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

    def support(self, point: tuple[float, float, float]) -> WorkSurface | None:
        if self.surface.contains(point):
            return self.surface
        if self.delivery and self.delivery.surface.contains(point):
            return self.delivery.surface
        return None

    def at_heights(self, table_m: float, destination_m: float) -> Self:
        """Bind measured support levels without changing the survey frame or roles."""
        if self.delivery is None:
            raise ValueError("A two-worktop survey is required")
        return type(self).model_validate(
            {
                **self.model_dump(),
                "table_m": (*self.table_m[:2], table_m),
                "delivery": {**self.delivery.model_dump(), "height_m": destination_m},
            }
        )

    @property
    def top_center(self) -> tuple[float, float, float]:
        return PICKUP_XY[0] - self.pickup_m[0], PICKUP_XY[1] - self.pickup_m[1], self.table_m[2]

    @property
    def surface(self) -> WorkSurface:
        """Reconstructed top in the survey's work frame. The approved patch is narrower."""
        x, y, z = self.top_center
        length, width, _ = self.table_m
        return WorkSurface(
            self.roles.source_name if self.roles else "Surveyed table",
            (x - length / 2, x + length / 2),
            (y - width / 2, y + width / 2),
            z,
            ("+x",),
        )
