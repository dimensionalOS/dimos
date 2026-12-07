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

"""Deterministic grasp proposals for segmented object point clouds."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.manipulation.grasping.grasp_generator_module import GraspFloor, GraspGeneratorModule
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header

# Least gap (metres) kept between the fingertips and what the object stands on,
# and between the palm and the object's top.
_CLEARANCE = 0.005
# How far under an object's highest points still counts as its top, metres.
_TOP_BAND = 0.01
# The cell of the floor patch an object covers, metres.
_FOOTPRINT_CELL = 0.004
# One length is clearly less than another under this share of it.
_CLEARLY = 0.95
# The share of an object's length, about its middle, a grasp on a part of it may be
# in. The ends of a round object are narrow too, but slope away under the pads.
_MIDDLE_SHARE = 0.6
# A part of an object is narrow when it is under this share of the object's width.
# A round object is a little narrower off its middle, and that is not a part to hold.
_NARROW_PART = 0.8
# Fewer points than this do not show how wide a part of an object is.
_FEWEST_POINTS = 10


class HeuristicGraspModuleConfig(ModuleConfig):
    # Where the gripper's parts sit along its approach, measured from the tool tip,
    # metres. Left unset, the tool tip itself goes to the object's mid-height.
    # The closed finger pads' centre, behind the tool tip.
    pad_behind_tcp: float = 0.0
    # The farthest the fingertips reach past the tool tip while closing.
    fingertip_reach: float | None = None
    # The nearest part other than the fingers (the palm), behind the tool tip.
    palm_behind_tcp: float | None = None
    # The surface the robot stands on; set, no grasp sends the fingertips into it.
    floor: GraspFloor | None = None
    # The gap between the open pads, metres. Set, a grasp on an object too wide to
    # fit between them comes with a warning.
    max_opening: float | None = None
    # How far a finger pad reaches along the object, metres. Set together with
    # max_opening, an object too wide to hold whole is grasped where a part of it
    # is narrow enough: the middle of a banana, the handle of a hammer.
    pad_width: float | None = None
    # The tool tip's orientation (x, y, z, w) the arm is most at ease in, e.g. at its
    # home pose. A parallel gripper holds a grasp either way round; set, each grasp
    # comes the way round that is nearer this.
    preferred_orientation: tuple[float, float, float, float] | None = None


class HeuristicGraspModule(GraspGeneratorModule):
    """Generate one top-down parallel-jaw grasp from a gravity-aligned point cloud.

    The input frame's XY plane must be horizontal and its -Z axis must point down.
    """

    config: HeuristicGraspModuleConfig

    @rpc
    def propose_grasps(self, object_pointcloud: PointCloud2) -> GraspCandidateArray:
        if object_pointcloud.ts is None or not math.isfinite(float(object_pointcloud.ts)):
            raise ValueError("object pointcloud must have a finite timestamp")
        if not object_pointcloud.frame_id:
            raise ValueError("object pointcloud frame_id must not be empty")
        points = object_pointcloud.points_f32()
        if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3:
            raise ValueError("object pointcloud must contain at least three XYZ points")
        if not np.all(np.isfinite(points)):
            raise ValueError("object pointcloud XYZ values must be finite floats in metres")

        yaw = self._narrow_axis_yaw(points[:, :2])
        held = self._part_to_hold(points, yaw)
        center_xy, _ = self._footprint(held, yaw)
        low_z, high_z = np.quantile(held[:, 2], [0.05, 0.95])
        pose = Pose(
            Vector3(float(center_xy[0]), float(center_xy[1]), self._tip_height(low_z, high_z)),
            Quaternion.from_euler(Vector3(-math.pi, 0.0, yaw)),
        )
        return GraspCandidateArray(
            Header(float(object_pointcloud.ts), object_pointcloud.frame_id),
            [GraspCandidate(pose, score=1.0)],
        )

    @rpc
    def propose_grasps_for(
        self,
        cloud: PointCloud2,
        approach: list[float] | None = None,
        max_angle_deg: float = 30.0,
        limit: int = 3,
    ) -> dict[str, Any]:
        """Propose a straight-down grasp on the cloud of a box, can or other upright object.

        Instant and needs no GPU, but it only ever makes one top-down grasp, so an
        approach from the side finds none. The grasps are not checked for reach or
        collisions. Each entry of ``grasps`` is a tool pose: move there, e.g. with
        the Arm SDK's move_pose, then close the gripper.

        Args:
            cloud: The object's points, as localize's get_pointcloud gives them.
            approach: Unit vector [x, y, z] in the arm's base frame: the direction
                the gripper moves in, from the operator's hand into the object.
                [0, 0, -1] is straight down. None accepts any direction.
            max_angle_deg: Half-angle of the cone around approach, degrees.
            limit: How many grasps to return, best first.

        Returns ``grasps`` (each with position, orientation, score and angle_deg),
        ``considered`` and ``nearest_angle_deg``, the angle of the closest grasp
        made, which says how far off approach is when ``grasps`` is empty; and
        ``object_width``, how far (metres) the object's points reach along the line
        the pads close on, at the part of it the grasp holds. A ``warning`` says
        when that is too wide for the gripper.
        """
        proposed = self._propose_for(cloud, approach, max_angle_deg, limit)
        points = cloud.points_f32()
        yaw = self._narrow_axis_yaw(points[:, :2])
        _, width = self._footprint(self._part_to_hold(points, yaw), yaw)
        proposed["object_width"] = round(width, 3)
        opening = self.config.max_opening
        if opening is not None and width > opening - _CLEARANCE:
            proposed["warning"] = (
                f"The object is {width:.3f} m across where the pads would close and the "
                f"gripper opens {opening:.3f} m, so this grasp cannot hold it. Grasp a "
                "narrower part of it (a handle, a stem, a rim, an edge), come from "
                "another side, or move it another way."
            )
        return proposed

    def _part_to_hold(self, points: NDArray[np.float32], yaw: float) -> NDArray[np.float32]:
        """The object's points a straight-down grasp at this yaw closes on.

        All of them when the object fits between the open pads, or the gripper's
        sizes are not set. An object too wide for that can still have a part that
        fits. The object is cut across into slices one pad wide; the slice nearest
        its middle that fits, and is clearly narrower than the object, is the part
        to hold. With no such slice it is all of the points again.

        Args:
            points: The object's points (x, y, z), z up, metres.
            yaw: The grasp's yaw, rad: the pads close along the line at yaw + pi/2.
        """
        opening, pad = self.config.max_opening, self.config.pad_width
        if opening is None or pad is None:
            return points
        fits = opening - _CLEARANCE
        whole = self._footprint(points, yaw)[1]
        if whole <= fits:
            return points
        fits = min(fits, _NARROW_PART * whole)
        along = points[:, :2] @ np.asarray([math.cos(yaw), math.sin(yaw)])
        low, high = np.quantile(along, [0.02, 0.98])
        middle = float(low + high) / 2.0
        reach = _MIDDLE_SHARE * float(high - low) / 2.0
        for step in np.arange(0.0, reach, pad / 2.0):
            for side in (step, -step) if step else (0.0,):
                part: NDArray[np.float32] = points[np.abs(along - (middle + side)) <= pad / 2.0]
                if len(part) >= _FEWEST_POINTS and self._footprint(part, yaw)[1] <= fits:
                    return part
        return points

    @staticmethod
    def _footprint(points: NDArray[np.float32], yaw: float) -> tuple[NDArray[np.float64], float]:
        """Where a straight-down grasp at this yaw goes: its centre (x, y), and how
        far the object reaches along the line the pads close on, metres.

        A camera sees the side of an object that faces it and, from above, its
        top. The side's points all lie on one face, in front of the object's
        middle, so their middle is not the object's. The pads come down either
        side of the top, so along the line they close on the centre is the middle
        of the top; along the other it is the middle of everything seen. The reach
        is the wider of the top's and the whole cloud's.

        Args:
            points: The object's points (x, y, z), z up, metres.
            yaw: The grasp's yaw, rad: the pads close along the line at yaw + pi/2.
        """
        closing = np.asarray([-math.sin(yaw), math.cos(yaw)])
        lengthwise = np.asarray([math.cos(yaw), math.sin(yaw)])

        def span(xy: NDArray[np.float32], axis: NDArray[np.float64]) -> tuple[float, float]:
            low, high = np.quantile(xy @ axis, [0.02, 0.98])
            return float(low), float(high)

        xy = points[:, :2]
        heights = points[:, 2]
        top = xy[heights >= float(np.quantile(heights, 0.98)) - _TOP_BAND]
        across, whole, along = span(top, closing), span(xy, closing), span(xy, lengthwise)
        center = sum(across) / 2.0 * closing + sum(along) / 2.0 * lengthwise
        return center, max(across[1] - across[0], whole[1] - whole[0])

    def _tip_height(self, low_z: float, high_z: float) -> float:
        """Tool tip height (metres) that puts the closed pads at the object's mid-height.

        Prefer clearance above the lowest visible points only when the fingertips
        can still reach the observed surface. A top-only cloud does not locate
        the supporting surface, so the grasp's clearance is not checked here.

        Args:
            low_z: Lower height quantile of the visible object points, metres.
            high_z: Upper height quantile of the visible object points, metres.
        """
        config = self.config
        # Straight down: the pads and palm sit above the tool tip, the fingertips below.
        heights = [float(low_z + high_z) / 2.0 - config.pad_behind_tcp]
        if config.fingertip_reach is not None and low_z + _CLEARANCE < high_z:
            # Otherwise even the farthest-reaching fingertips would stay above
            # every observed point. Aim the pads at the visible surface instead.
            heights.append(float(low_z) + _CLEARANCE + config.fingertip_reach)
        if config.palm_behind_tcp is not None:
            heights.append(float(high_z) + _CLEARANCE - config.palm_behind_tcp)
        return max(heights)

    @staticmethod
    def _narrow_axis_yaw(xy: NDArray[np.float32]) -> float:
        """The yaw (rad) at which the pads close across the object's narrower side.

        Seen from above, the object covers a patch of the floor. The patch's sides
        are those of the smallest rectangle that holds it, and the pads close along
        the shorter one. Each cell of the patch counts once, however many points
        fall in it: a side face of a tall object puts most of the cloud's points on
        one edge of the patch, and would otherwise pull the rectangle round.
        """
        cells = np.unique(np.floor(xy / _FOOTPRINT_CELL).astype(np.int64), axis=0) * _FOOTPRINT_CELL
        best_area, best_yaw = math.inf, 0.0
        for degrees in range(90):
            turn = math.radians(degrees)
            along = cells @ np.asarray([math.cos(turn), math.sin(turn)])
            across = cells @ np.asarray([-math.sin(turn), math.cos(turn)])
            length = float(np.subtract(*np.quantile(along, [0.99, 0.01])))
            width = float(np.subtract(*np.quantile(across, [0.99, 0.01])))
            # A rectangle must be clearly smaller to replace one found at a smaller
            # turn, and clearly longer across than along to turn the pads a quarter
            # more: a round object keeps yaw 0.
            if length * width < _CLEARLY * best_area:
                best_area = length * width
                best_yaw = turn + math.pi / 2.0 if length < _CLEARLY * width else turn
        # A parallel-jaw grasp is unchanged by a 180-degree wrist rotation.
        return (best_yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
