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

"""Shared base for grasp generators an agent can ask for grasps on an object's cloud."""

from __future__ import annotations

import math
from typing import Any

from dimos.core.module import Module
from dimos.manipulation.grasping.grasp_gen_spec import GraspGenSpec
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.service.spec import BaseConfig

# Least gap (metres) kept between the fingertips and the floor.
_FLOOR_CLEARANCE = 0.005
# A grasp whose approach points down less than this (the z of its unit vector) does
# not come down onto the floor, and backing out of it would not lift the fingertips.
_DOWNWARD = 0.3


class GraspFloor(BaseConfig):
    """The surface a robot stands on, and how far its gripper reaches towards it.

    An object's cloud often shows only the object's top, so a grasp at the cloud's
    mid-height can send the fingertips into the table. With this set, no grasp does.
    """

    # Height of the surface, metres, in the frame the grasps are proposed in.
    z: float = 0.0
    # How far past the tool tip the fingertips get while they close, metres.
    fingertip_reach: float
    # Half the gap between the open pads, metres: a tilted jaw puts one pad lower.
    # The pads close along the tool tip's y axis.
    half_opening: float = 0.0


# Half a turn about the tool tip's own approach axis.
_HALF_TURN = Quaternion(0.0, 0.0, 1.0, 0.0)


def _nearer_half_turn(candidate: GraspCandidate, preferred: Quaternion) -> GraspCandidate:
    """The grasp, turned half a turn about its approach when that is nearer ``preferred``.

    A parallel-jaw gripper holds the same grasp either way round, so the turn costs
    nothing; the arm gets there with less wrist travel, farther from its joint limits.
    """
    pose = candidate.pose
    turned = pose.orientation * _HALF_TURN
    if turned.angle_to(preferred) < pose.orientation.angle_to(preferred):
        return GraspCandidate(Pose(pose.position, turned), candidate.score)
    return candidate


def _clear_of_floor(candidate: GraspCandidate, floor: GraspFloor) -> GraspCandidate:
    """The grasp, moved back along its approach until its fingertips clear the floor.

    A grasp that already clears it, or that does not come down onto it, is returned
    as it is.
    """
    pose = candidate.pose
    approach = pose.orientation.rotate_vector(Vector3(0.0, 0.0, 1.0))
    if approach.z > -_DOWNWARD:
        return candidate
    jaw = pose.orientation.rotate_vector(Vector3(0.0, 1.0, 0.0))
    lowest = pose.position.z + floor.fingertip_reach * approach.z - floor.half_opening * abs(jaw.z)
    short = floor.z + _FLOOR_CLEARANCE - lowest
    if short <= 0.0:
        return candidate
    back = short / -approach.z
    position = Vector3(
        pose.position.x - approach.x * back,
        pose.position.y - approach.y * back,
        pose.position.z - approach.z * back,
    )
    return GraspCandidate(Pose(position, pose.orientation), candidate.score)


def _approach_angle(pose: Pose, approach: Vector3 | None) -> float:
    """Angle, in degrees, between the way the gripper moves into a grasp and ``approach``.

    Args:
        pose: The grasp's tool tip pose.
        approach: Unit vector in the pose's frame, or None, which gives 0.
    """
    if approach is None:
        return 0.0
    # A pick's pre-grasp sits back along the tip's -Z, so the gripper travels
    # along the tip's +Z into the grasp.
    axis = pose.orientation.rotate_vector(Vector3(0.0, 0.0, 1.0))
    return math.degrees(math.acos(max(-1.0, min(1.0, axis.dot(approach)))))


class GraspGeneratorModule(Module, GraspGenSpec):
    """A grasp generator that also proposes grasps in a cone of approach directions.

    Subclasses implement ``propose_grasps`` and expose ``propose_grasps_for`` as
    an RPC that calls ``_propose_for``. A subclass whose config has a ``floor``
    (a ``GraspFloor``) gets its grasps kept clear of that floor, and one whose config
    has a ``preferred_orientation`` (x, y, z, w) gets each grasp the way round that is
    nearer to it. An agent calls ``propose_grasps_for`` on each module directly, through
    the dimos Python API.
    """

    def _propose_for(
        self, cloud: PointCloud2, approach: list[float] | None, max_angle_deg: float, limit: int
    ) -> dict[str, Any]:
        """Propose grasps on an object's cloud that come in from about one direction.

        The grasps are not checked for reach or collisions. Each grasp is a tool
        pose: move there, then close the gripper.

        Args:
            cloud: The object's points, as localize's get_pointcloud gives them.
            approach: Unit vector [x, y, z] in the object point cloud's frame, the
                direction the gripper moves into the object. None keeps every grasp.
            max_angle_deg: Half-angle of the cone around ``approach``, degrees.
            limit: Most grasps to return, best score first.

        Returns ``generator`` (this module's name), ``frame`` (the
        point cloud's frame, which the poses are in), ``grasps``, ``considered``
        (how many grasps the generator made) and ``nearest_angle_deg`` (the
        smallest angle among those, or None when there were none). Each grasp has
        ``rank`` (0 is best), ``score``, ``angle_deg``, ``position`` ([x, y, z],
        metres), ``orientation`` ([x, y, z, w]) and ``generator``.

        Raises ValueError for a cloud without points, an ``approach`` of zero
        length or a ``limit`` below 1.
        """
        if limit < 1:
            raise ValueError(f"limit must be at least 1, got {limit}")
        direction = None if approach is None else Vector3(*approach).normalize()
        if direction is not None and not direction.length() > 0.0:
            raise ValueError(f"approach must be a direction, got {approach}")
        if len(cloud) == 0:
            raise ValueError("The object's cloud has no points")
        candidates = self.propose_grasps(cloud).candidates
        floor: GraspFloor | None = getattr(self.config, "floor", None)
        if floor is not None:
            candidates = [_clear_of_floor(candidate, floor) for candidate in candidates]
        preferred = getattr(self.config, "preferred_orientation", None)
        if preferred is not None:
            wanted = Quaternion(*preferred)
            candidates = [_nearer_half_turn(candidate, wanted) for candidate in candidates]
        angles = [_approach_angle(c.pose, direction) for c in candidates]
        in_cone = [(c, a) for c, a in zip(candidates, angles, strict=True) if a <= max_angle_deg]
        best = sorted(in_cone, key=lambda pair: -pair[0].score)[:limit]
        name = self._generator_name()
        return {
            "generator": name,
            "frame": cloud.frame_id,
            "grasps": [
                {
                    "rank": rank,
                    "score": float(c.score),
                    "angle_deg": angle,
                    "position": list(c.pose.position.to_tuple()),
                    "orientation": list(c.pose.orientation.to_tuple()),
                    "generator": name,
                }
                for rank, (c, angle) in enumerate(best)
            ],
            "nearest_angle_deg": min(angles, default=None),
            "considered": len(angles),
        }

    def _generator_name(self) -> str:
        """The name other modules call this one by."""
        return self.config.instance_name or type(self).__name__
