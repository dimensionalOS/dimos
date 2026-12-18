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

"""Fusing estimates of where the map is into one fix.

An estimate is the map's pose in a frame as x, y, z, yaw, with a 4x4 covariance and the chance
that it is in the wrong place altogether.
The covariance is of a small motion made in that frame: a turn about its origin, then a shift.
Estimates that agree are fused by covariance intersection, so repeated errors never make the
fix more certain than its best estimate. Of two that disagree, the one less likely to be in the
wrong place is kept. Pure computation, with ``module.py`` as the runtime.

    fusion = EstimateFusion(FusionConfig())
    outcome = fusion.add(Estimate(stamp, pose, covariance, wrong_place_chance), robot_xy)
    fusion.fix  # the fused estimate, or None before the first
"""

from __future__ import annotations

from collections import deque
from enum import Enum
import math
from typing import NamedTuple

import numpy as np
from numpy.typing import NDArray
from scipy.optimize import minimize_scalar
from scipy.stats import chi2

from dimos.msgs.geometry_msgs.PoseWithCovarianceStamped import PoseWithCovarianceStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.service.spec import BaseConfig

Vector = NDArray[np.float64]
Matrix = NDArray[np.float64]

# Where x, y, z and yaw sit in a pose message's 6x6 covariance
_POSE_AXES = [0, 1, 2, 5]


class FusionConfig(BaseConfig):
    # Sigma (m) that odometry drift adds to the fix's position at the robot in one minute
    position_drift_m_per_min: float = 0.1
    # Sigma (deg) that odometry drift adds to the fix's yaw in one minute
    yaw_drift_deg_per_min: float = 0.5
    # An estimate disagrees with the fix when it is further from it than this share of right ones would be
    gate_probability: float = 0.999
    # Between a fix and estimates equally likely to be in the wrong place: this many such estimates
    # that agree with each other replace the fix ...
    reset_after: int = 2
    # ... when they come within this long (s)
    reset_within_s: float = 10.0


class RelocalizationEstimate(NamedTuple):
    """What a relocalization source publishes: where it puts the map, and how far to trust that."""

    # The map's pose in the message's frame, any tf frame whose z is up, with its x, y, z, yaw covariance
    pose: PoseWithCovarianceStamped
    # Chance (0-1) that the estimate is in the wrong place altogether, which no covariance says
    wrong_place_chance: float


class Estimate(NamedTuple):
    """The map's pose in a frame at a time, and how sure it is."""

    stamp: float
    # x, y, z, yaw
    pose: Vector
    covariance: Matrix
    wrong_place_chance: float


class MapFix(NamedTuple):
    """Where the map is in a frame, and how sure that is."""

    # frame -> map
    transform: Transform
    # Over x, y, z, yaw: a turn about the frame's origin, then a shift
    covariance: Matrix


class Outcome(Enum):
    FIRST = "first"
    FUSED = "fused"
    REJECTED = "rejected"
    REPLACED = "replaced"


def yaw_rotation(yaw: float) -> Matrix:
    """The 3x3 rotation by *yaw* about z."""
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return np.array([[cos_yaw, -sin_yaw, 0.0], [sin_yaw, cos_yaw, 0.0], [0.0, 0.0, 1.0]])


def xyz_yaw(tf: Transform) -> Vector:
    """A transform's x, y, z and yaw."""
    return np.array([*tf.translation.to_numpy(), tf.rotation.euler.z], dtype=np.float64)


def transform_of(pose: Vector, frame_id: str, child_frame_id: str, ts: float) -> Transform:
    return Transform(
        translation=Vector3(pose[:3]),
        rotation=Quaternion.from_euler(Vector3(0.0, 0.0, float(pose[3]))),
        frame_id=frame_id,
        child_frame_id=child_frame_id,
        ts=ts,
    )


def shifted(pose: Vector, motion: Vector) -> Vector:
    """*pose* after *motion*: a turn about the frame's origin, then a shift."""
    return np.array([*(yaw_rotation(motion[3]) @ pose[:3] + motion[:3]), pose[3] + motion[3]])


def motion_between(start: Vector, end: Vector) -> Vector:
    """The motion that takes *start* to *end*."""
    turn = math.remainder(end[3] - start[3], math.tau)
    return np.array([*(end[:3] - yaw_rotation(turn) @ start[:3]), turn])


def seen_from(covariance: Matrix, frame_in_other: Vector) -> Matrix:
    """*covariance* of a motion in one frame, as that of the same motion in another.

    *frame_in_other* is the first frame's pose in the other one.
    """
    origin_x, origin_y = frame_in_other[0], frame_in_other[1]
    adjoint = np.eye(4)
    adjoint[:3, :3] = yaw_rotation(frame_in_other[3])
    adjoint[:3, 3] = [origin_y, -origin_x, 0.0]
    moved: Matrix = adjoint @ covariance @ adjoint.T
    return moved


def reexpressed(fix: MapFix, to_frame: Transform) -> MapFix:
    """A fix given in one frame, in the frame *to_frame* leads from."""
    return MapFix(to_frame + fix.transform, seen_from(fix.covariance, xyz_yaw(to_frame)))


def pose_message(fix: MapFix) -> PoseWithCovarianceStamped:
    """A fix as a message: the map's pose in the fix's frame with its x, y, z, yaw covariance."""
    full = np.zeros((6, 6))
    full[np.ix_(_POSE_AXES, _POSE_AXES)] = fix.covariance
    return PoseWithCovarianceStamped(
        ts=fix.transform.ts,
        frame_id=fix.transform.frame_id,
        pose=fix.transform.to_pose(),
        covariance=full,
    )


def read_pose(msg: PoseWithCovarianceStamped, map_frame: str) -> MapFix:
    """The fix a message holds: the map's pose in the message's frame, and its x, y, z, yaw covariance."""
    map_in_frame = Transform(
        translation=msg.position,
        rotation=msg.orientation,
        frame_id=msg.frame_id,
        child_frame_id=map_frame,
        ts=msg.ts,
    )
    covariance = np.asarray(msg.covariance_matrix, dtype=np.float64)
    return MapFix(map_in_frame, covariance[np.ix_(_POSE_AXES, _POSE_AXES)])


def usable(covariance: Matrix) -> bool:
    """Whether fusion can weigh an estimate by *covariance*: finite and positive definite."""
    return bool(np.all(np.isfinite(covariance)) and np.all(np.linalg.eigvalsh(covariance) > 0.0))


def _distance_squared(a: Estimate, b: Estimate, b_covariance: Matrix) -> float:
    """Squared distance between two estimates in units of their combined spread."""
    apart = motion_between(b.pose, a.pose)
    return float(apart @ np.linalg.solve(a.covariance + b_covariance, apart))


def intersect(fix: Estimate, covariance: Matrix, estimate: Estimate) -> Estimate:
    """*fix* (its covariance aged to *covariance*) and *estimate* fused without assuming their errors are independent."""
    fix_information = np.linalg.inv(covariance)
    information = np.linalg.inv(estimate.covariance)

    def negative_log_det(weight: float) -> float:
        _, log_det = np.linalg.slogdet(weight * fix_information + (1.0 - weight) * information)
        return -float(log_det)

    weight = float(minimize_scalar(negative_log_det, bounds=(0.0, 1.0), method="bounded").x)
    fused = np.linalg.inv(weight * fix_information + (1.0 - weight) * information)
    motion = fused @ ((1.0 - weight) * information) @ motion_between(fix.pose, estimate.pose)
    return Estimate(
        max(fix.stamp, estimate.stamp),
        shifted(fix.pose, motion),
        fused,
        min(fix.wrong_place_chance, estimate.wrong_place_chance),
    )


class EstimateFusion:
    """One fix from every estimate of the map's pose in one frame."""

    def __init__(self, config: FusionConfig) -> None:
        self.config = config
        self.fix: Estimate | None = None
        self._rejected: deque[Estimate] = deque()
        self._gate = float(chi2.ppf(config.gate_probability, df=4))

    def aged(self, stamp: float, robot_xy: tuple[float, float]) -> Matrix:
        """The fix's covariance at *stamp*, grown by the odometry drift since the fix."""
        assert self.fix is not None
        minutes = max(stamp - self.fix.stamp, 0.0) / 60.0
        position = self.config.position_drift_m_per_min**2 * minutes
        yaw = math.radians(self.config.yaw_drift_deg_per_min) ** 2 * minutes
        at_robot = np.diag([position, position, position, yaw])
        grown: Matrix = self.fix.covariance + seen_from(
            at_robot, np.array([robot_xy[0], robot_xy[1], 0.0, 0.0])
        )
        return grown

    def add(self, estimate: Estimate, robot_xy: tuple[float, float]) -> Outcome:
        """Fuse *estimate*, given in the fix's frame, with the robot at *robot_xy* in that frame."""
        if self.fix is None:
            self.fix = estimate
            return Outcome.FIRST
        covariance = self.aged(estimate.stamp, robot_xy)
        if _distance_squared(estimate, self.fix, covariance) <= self._gate:
            self.fix = intersect(self.fix, covariance, estimate)
            return Outcome.FUSED
        if estimate.wrong_place_chance < self.fix.wrong_place_chance:
            return self._replace(estimate)
        if estimate.wrong_place_chance > self.fix.wrong_place_chance:
            return Outcome.REJECTED
        return self._outvote(estimate)

    def _replace(self, estimate: Estimate) -> Outcome:
        self._rejected.clear()
        self.fix = estimate
        return Outcome.REPLACED

    def _outvote(self, estimate: Estimate) -> Outcome:
        """Keep the fix unless enough estimates as trusted as it, close in time, agree with each other against it."""
        self._rejected.append(estimate)
        while self._rejected[0].stamp < estimate.stamp - self.config.reset_within_s:
            self._rejected.popleft()
        assert self.fix is not None
        agreeing = sum(
            other.wrong_place_chance <= self.fix.wrong_place_chance
            and abs(other.stamp - estimate.stamp) <= self.config.reset_within_s
            and _distance_squared(estimate, other, other.covariance) <= self._gate
            for other in self._rejected
        )
        if agreeing < self.config.reset_after:
            return Outcome.REJECTED
        return self._replace(estimate)
