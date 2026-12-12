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

"""World-aligned sparse targets for Global tracking, without inverse kinematics."""

from collections.abc import Sequence
import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    SparseReference,
    finite,
    keypoint_arrays,
    quaternion,
)


def tracking_errors(actual: KeypointPoses, desired: SparseReference) -> dict[str, dict[str, float]]:
    """Position and angular errors for the controlled wrists and torso."""
    indices = [4, 5, 1]
    position_errors = np.linalg.norm(
        actual.positions[indices] - desired.positions[0, indices], axis=1
    )
    orientation_errors = (
        Rotation.from_quat(actual.orientations[indices], scalar_first=True).inv()
        * Rotation.from_quat(desired.orientations[0, indices], scalar_first=True)
    ).magnitude()
    return {
        name: {"position_m": float(p), "orientation_rad": float(r)}
        for name, p, r in zip(
            ("left_wrist", "right_wrist", "torso"),
            position_errors,
            orientation_errors,
            strict=True,
        )
    }


class GlobalReference:
    """A prescribed torso and two wrist targets riding on one planar reference.

    The torso starts at measured robot FK. Headset input only changes calibrated
    wrist targets; it is not measured torso or pelvis tracking. Walking moves
    the anchor without resetting those targets or the policy's history.
    """

    def __init__(
        self, local: KeypointPoses, root_position: FloatArray, root_orientation: FloatArray
    ) -> None:
        positions, orientations = keypoint_arrays(
            local.positions, local.orientations, (6,), "initial robot keypoints"
        )
        self.local_positions = positions.copy()
        self.local_orientations = orientations.copy()
        self.position = finite(root_position, (3,), "reference root position").copy()
        self.rotation = Rotation.from_quat(
            quaternion(root_orientation, "reference root orientation"), scalar_first=True
        )

    def set_three_point(self, positions: FloatArray, orientations: FloatArray) -> None:
        """Set calibrated pelvis-relative left wrist, right wrist and torso poses."""
        pos, quat = keypoint_arrays(positions, orientations, (3,), "three-point targets")
        self.local_positions[[4, 5, 1]] = pos
        self.local_orientations[[4, 5, 1]] = quat

    def set_world_three_point(self, positions: FloatArray, orientations: FloatArray) -> None:
        """Set prescribed world-frame wrists/torso without changing the root anchor."""
        pos, quat = keypoint_arrays(positions, orientations, (3,), "world targets")
        inverse = self.rotation.inv()
        self.set_three_point(
            inverse.apply(pos - self.position),
            (inverse * Rotation.from_quat(quat, scalar_first=True)).as_quat(scalar_first=True),
        )

    def reanchor(self, position: FloatArray, orientation: FloatArray) -> None:
        """Drive from the measured pelvis without moving any current targets.

        After a world-frame trajectory the robot may be metres away from
        the original anchor. Turning around that old pivot would swing the
        controlled wrists and torso in an arc even for an in-place turn.
        """
        held = self.window(np.zeros(3), [0])
        origin = finite(position, (3,), "measured pelvis position").copy()
        rotation = Rotation.from_quat(
            quaternion(orientation, "measured pelvis orientation"), scalar_first=True
        )
        inverse = rotation.inv()
        self.local_positions = inverse.apply(held.positions[0] - origin)
        self.local_orientations = (
            inverse * Rotation.from_quat(held.orientations[0], scalar_first=True)
        ).as_quat(scalar_first=True)
        self.position, self.rotation = origin, rotation

    def _project(self, command: FloatArray, duration: float) -> tuple[FloatArray, Rotation]:
        command = finite(command, (3,), "planar velocity")
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("Reference duration must be finite and nonnegative")
        turn = command[2] * duration
        matrix = self.rotation.as_matrix()
        yaw = math.atan2(matrix[1, 0], matrix[0, 0])
        # Exact constant body-velocity integration, including simultaneous turns.
        delta = np.array([command[0], command[1], 0.0]) * duration * np.sinc(turn / (2 * np.pi))
        position = self.position + Rotation.from_euler("z", yaw + turn / 2).apply(delta)
        rotation = Rotation.from_euler("z", turn) * self.rotation
        return position, rotation

    def advance(self, command: FloatArray, dt: float) -> None:
        self.position, self.rotation = self._project(command, dt)

    def window(self, command: FloatArray, offsets: Sequence[int]) -> SparseReference:
        """Predict the same planar command over the model's declared lookahead."""
        positions, orientations = [], []
        local_rotation = Rotation.from_quat(self.local_orientations, scalar_first=True)
        for offset in offsets:
            position, rotation = self._project(command, offset / CONTROL_RATE)
            positions.append(rotation.apply(self.local_positions) + position)
            orientations.append((rotation * local_rotation).as_quat(scalar_first=True))
        return SparseReference("three_point", np.asarray(positions), np.asarray(orientations))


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
) -> KeypointPoses:
    """Propose bounded wrist position/rotation corrections in one world frame.

    Goal/reference contain left wrist, right wrist and prescribed torso; feedback
    contains only the two measured wrists. Preserve the torso and accumulated
    compensation when the physical goal is reached. Reject cumulative bounds
    before returning a proposal; never clamp a neural action or command motors.
    The caller owns contact, freshness, settling, iteration/deadline guards and
    smooth application through the ordinary world-reference interface.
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
    if np.max((proposed * goal_rot[:2].inv()).magnitude()) > max_orientation_offset:
        raise ValueError("Cumulative world-reference orientation correction bound exceeded")
    orientations = goal_quat.copy()
    orientations[:2] = proposed.as_quat(scalar_first=True)
    return KeypointPoses(positions, orientations)
