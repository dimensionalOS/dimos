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

"""World-frame keypoint trajectories and wrist corrections shared by G1 policies."""

from collections.abc import Sequence
import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    SparseReference,
    finite,
    keypoint_arrays,
)


def minimum_jerk(progress: FloatArray) -> FloatArray:
    """Quintic interpolation with zero endpoint velocity and acceleration."""
    u = np.clip(progress, 0, 1)
    return u**3 * (10 + u * (-15 + u * 6))


class FivePointTrajectory:
    """World-aligned 50 Hz torso, wrist and ankle targets in native body order.

    Like a motion clip, repeated queries are deterministic, including the
    future slots after the end. Unlike a new clip, the tracker stays in the
    current world frame and retains its observation and action history.
    """

    def __init__(self, positions: FloatArray, orientations: FloatArray) -> None:
        if positions.ndim != 3 or len(positions) < 2:
            raise ValueError("A five-point trajectory requires at least two frames")
        pos, quat = keypoint_arrays(
            positions, orientations, (len(positions), 6), "five-point trajectory"
        )
        self.positions = pos.copy()
        self.orientations = quat.copy()
        self.positions.flags.writeable = False
        self.orientations.flags.writeable = False
        self.duration = (len(pos) - 1) / CONTROL_RATE

    def window(self, elapsed: float, offsets: Sequence[int]) -> SparseReference:
        if not math.isfinite(elapsed) or len(offsets) == 0 or min(offsets) < 0:
            raise ValueError("Expected finite time and a nonnegative lookahead")
        current = round(np.clip(elapsed, 0, self.duration) * CONTROL_RATE)
        frames = np.minimum(current + np.asarray(offsets, dtype=np.int64), len(self.positions) - 1)
        return SparseReference("five_point", self.positions[frames], self.orientations[frames])


class WorldTrajectory:
    """A finite, smooth world-frame wrist/torso reference, not a motion planner.

    Endpoints are prescribed task poses. Other bodies remain masked by the
    native three-point contract. Time completion means holding the endpoint;
    it does not imply the robot reached it or that a grasp succeeded.
    """

    def __init__(
        self,
        initial: KeypointPoses,
        positions: FloatArray,
        orientations: FloatArray,
        duration: float,
    ) -> None:
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("World trajectory duration must be finite and positive")
        start, start_quat = keypoint_arrays(
            initial.positions, initial.orientations, (6,), "initial world poses"
        )
        target, target_quat = keypoint_arrays(positions, orientations, (3,), "world targets")
        self.duration = duration
        self.positions = start.copy()
        self.rotation = Rotation.from_quat(start_quat, scalar_first=True)
        self.delta = np.zeros_like(start)
        self.delta[[4, 5, 1]] = target - start[[4, 5, 1]]
        end_quat = start_quat.copy()
        end_quat[[4, 5, 1]] = target_quat
        self.rotvec = (
            self.rotation.inv() * Rotation.from_quat(end_quat, scalar_first=True)
        ).as_rotvec()

    @property
    def peak_linear_speed(self) -> float:
        return float(np.max(np.linalg.norm(self.delta, axis=1))) * 1.875 / self.duration

    @property
    def peak_angular_speed(self) -> float:
        return float(np.max(np.linalg.norm(self.rotvec, axis=1))) * 1.875 / self.duration

    def window(self, elapsed: float, offsets: Sequence[int]) -> SparseReference:
        """Evaluate the native lookahead, clamped to the initial/final pose."""
        if not math.isfinite(elapsed):
            raise ValueError("World trajectory time must be finite")
        positions, orientations = [], []
        for offset in offsets:
            if offset < 0:
                raise ValueError("World trajectory lookahead must be nonnegative")
            u = min(1.0, max(0.0, (elapsed + offset / CONTROL_RATE) / self.duration))
            alpha = u**3 * (10 + u * (-15 + 6 * u))
            positions.append(self.positions + alpha * self.delta)
            orientations.append(
                (self.rotation * Rotation.from_rotvec(alpha * self.rotvec)).as_quat(
                    scalar_first=True
                )
            )
        return SparseReference("three_point", np.asarray(positions), np.asarray(orientations))


def refine_wrist_positions(
    goal: FloatArray,
    reference: FloatArray,
    measured_wrists: FloatArray,
    *,
    gain: float,
    max_offset: float,
) -> FloatArray:
    """Propose a bounded world-reference correction toward fixed physical goals.

    Inputs are world positions ordered left wrist, right wrist, torso; measured
    positions contain only the two wrists. The prescribed torso does not move.
    This does not command joints or certify feasibility. The caller owns contact,
    settling, freshness, iteration/deadline guards and smooth trajectory limits.
    Arrival must still be measured against ``goal``, never the corrected target.
    """
    goal = finite(goal, (3, 3), "physical world goals")
    reference = finite(reference, (3, 3), "current world reference")
    actual = finite(measured_wrists, (2, 3), "measured world wrists")
    if not math.isfinite(gain) or not 0 < gain <= 1:
        raise ValueError("Reference correction gain must be finite and in (0, 1]")
    if not math.isfinite(max_offset) or max_offset <= 0:
        raise ValueError("Reference correction bound must be finite and positive")
    if not np.array_equal(reference[2], goal[2]):
        raise ValueError("Wrist refinement must preserve the prescribed torso")
    proposal = reference.copy()
    proposal[:2] += gain * (goal[:2] - actual)
    if np.any(np.linalg.norm(proposal[:2] - goal[:2], axis=1) > max_offset):
        raise ValueError("Cumulative world-reference correction bound exceeded")
    return proposal


def refine_wrist_poses(
    goal: KeypointPoses,
    reference: KeypointPoses,
    measured_wrists: KeypointPoses,
    *,
    gain: float,
    max_position_offset: float,
    max_orientation_offset: float,
    saturate_orientation: bool = False,
) -> KeypointPoses:
    """Propose bounded wrist position/rotation corrections in one world frame.

    Goal/reference contain left wrist, right wrist and prescribed torso; feedback
    contains only the two measured wrists. Preserve the torso and accumulated
    compensation when the physical goal is reached. By default an excessive
    correction rejects the proposal. A tracking controller can instead saturate
    its accumulated orientation error, leaving the neural action untouched.
    """
    goal_pos, goal_quat = keypoint_arrays(goal.positions, goal.orientations, (3,), "pose goals")
    ref_pos, ref_quat = keypoint_arrays(
        reference.positions, reference.orientations, (3,), "pose reference"
    )
    actual_pos, actual_quat = keypoint_arrays(
        measured_wrists.positions, measured_wrists.orientations, (2,), "measured wrists"
    )
    if not math.isfinite(max_orientation_offset) or not 0 < max_orientation_offset <= math.pi:
        raise ValueError("Orientation correction bound must be finite and in (0, pi]")
    goal_rot = Rotation.from_quat(goal_quat, scalar_first=True)
    ref_rot = Rotation.from_quat(ref_quat, scalar_first=True)
    if (goal_rot[2].inv() * ref_rot[2]).magnitude() > 1e-10:
        raise ValueError("Wrist refinement must preserve the prescribed torso orientation")
    positions = refine_wrist_positions(
        goal_pos, ref_pos, actual_pos, gain=gain, max_offset=max_position_offset
    )
    actual_rot = Rotation.from_quat(actual_quat, scalar_first=True)
    correction = Rotation.from_rotvec(gain * (goal_rot[:2] * actual_rot.inv()).as_rotvec())
    proposed = correction * ref_rot[:2]
    orientations = goal_quat.copy()
    orientations[:2] = proposed.as_quat(scalar_first=True)
    offset = proposed * goal_rot[:2].inv()
    angles = offset.magnitude()
    for i in np.flatnonzero(angles > max_orientation_offset):
        if not saturate_orientation:
            raise ValueError("Cumulative world-reference orientation correction bound exceeded")
        # Project only the excess wrist onto its shortest arc about the goal.
        turn = Rotation.from_rotvec(offset[i].as_rotvec() * (max_orientation_offset / angles[i]))
        orientations[i] = (turn * goal_rot[i]).as_quat(scalar_first=True)
    return KeypointPoses(positions, orientations)
