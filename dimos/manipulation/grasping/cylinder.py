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

"""Parallel jaw proposals for a measured cylinder on a horizontal support."""

from math import atan2, cos, hypot, isfinite, pi, radians, sin

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate


def cylinder_grasp(
    center: tuple[float, float, float],
    axis: tuple[float, float, float],
    *,
    diameter: float,
    height: float,
    support_z: float,
    heading: float,
    aperture: float,
    margin: float,
) -> GraspCandidate:
    """Propose a centred pinch in the observation frame (metres, radians).

    Same TCP convention as HeuristicGraspModule. Tool Z points down and Y
    closes across the narrow axis. A vertical cylinder is axially symmetric.
    For a horizontal one choose the equivalent jaw direction nearest heading.
    The robot must still check its approach, reach and swept volume.
    """
    if not all(
        isfinite(x)
        for x in (*center, *axis, diameter, height, support_z, heading, aperture, margin)
    ):
        raise ValueError("Missing or non-finite cylinder geometry")
    if min(diameter, height, aperture) <= 0 or margin < 0 or abs(hypot(*axis) - 1) > 1e-4:
        raise ValueError("Invalid cylinder dimensions, axis or jaw opening")
    if diameter + 2 * margin > aperture:
        raise ValueError("Cylinder wider than the open jaws with clearance")
    x, y, z = axis
    if abs(z) >= cos(radians(3)):
        yaw = heading
    elif abs(z) <= sin(radians(3)):
        yaw = heading + (atan2(y, x) - heading + pi / 2) % pi - pi / 2
    else:
        raise ValueError("Wait for the cylinder to settle upright or on its side")
    bottom = center[2] - (abs(z) * height + hypot(x, y) * diameter) / 2
    if abs(bottom - support_z) > 0.005:
        raise ValueError("Cylinder does not rest on the observed support")
    return GraspCandidate(Pose(*center, cos(yaw / 2), sin(yaw / 2), 0.0, 0.0), score=1.0)
