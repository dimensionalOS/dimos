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

"""Planar approach for two opposed grippers on the long rims of an upright box."""

from dataclasses import dataclass
from math import atan2, cos, degrees, isfinite, pi, sin

from dimos.manipulation.surfaces import WorkSurface


@dataclass(frozen=True)
class RimApproach:
    """Outward edge normal in the work frame and which end of the box faces it."""

    yaw: float
    reverse: bool
    depth: float  # from the physical lip, including the inset

    def offset(self, distance: float) -> tuple[float, float]:
        return distance * cos(self.yaw), distance * sin(self.yaw)


def rim_approach(
    surface: WorkSurface,
    base: tuple[float, float, float],
    size: tuple[float, float, float],
    yaw: float,
    *,
    reach: float,
    angle_limit: float,
    support_tolerance: float,
) -> RimApproach:
    """Resolve the same rim pair after a move or a half turn.

    The object's local X axis follows the long rims. Reach is the allowed
    depth from the physical lip. Contact, tilt, arm and stance checks remain
    with the caller. Angles are in radians and distances in metres.
    """
    if not all(isfinite(v) for v in (*base, *size, yaw, reach, angle_limit, support_tolerance)):
        raise ValueError("Non-finite rim geometry")
    if min(size) <= 0 or reach <= 0 or not 0 <= angle_limit < pi / 2 or support_tolerance < 0:
        raise ValueError("Invalid rim geometry or approach limits")
    x, y, z = base
    if abs(z - surface.height) > support_tolerance:
        raise ValueError("The base is not resting on this surface")
    if not surface.fits(base, size, yaw):
        raise ValueError("Move the whole footprint onto the clear surface")
    edges = {
        "+x": (surface.x[1] - x, 0.0),
        "-x": (x - surface.x[0], pi),
        "+y": (surface.y[1] - y, pi / 2),
        "-y": (y - surface.y[0], -pi / 2),
    }
    best = float("inf")
    for depth, normal in sorted(edges[key] for key in surface.access):
        if depth + surface.edge_inset > reach + 1e-8:
            continue
        along = cos(yaw - normal)
        error = atan2(abs(sin(yaw - normal)), abs(along))
        if error <= angle_limit:
            return RimApproach(normal, reverse=along < 0, depth=depth + surface.edge_inset)
        best = min(error, best)
    if isfinite(best):
        raise ValueError(
            f"Rims rotated {degrees(best):.1f}° from the grasp frame, "
            f"limit {degrees(angle_limit):.1f}°"
        )
    raise ValueError("No accessible edge within reach of both rims")
