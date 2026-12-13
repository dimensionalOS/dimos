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
from dataclasses import dataclass
import math
from typing import Any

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


def _controlled(desired: SparseReference) -> dict[str, int]:
    bodies = {"left_wrist": 4, "right_wrist": 5, "torso": 1}
    if desired.mode == "five_point":
        bodies.update(right_ankle=2, left_ankle=3)
    return bodies


def tracking_errors(actual: KeypointPoses, desired: SparseReference) -> dict[str, dict[str, float]]:
    """Position and angular errors for controlled keypoints, in report order."""
    bodies = _controlled(desired)
    indices = list(bodies.values())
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
            bodies,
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

        self._steps: _WalkingSteps | None = None
        self._issued: SparseReference | None = None
        self._steady_command: FloatArray | None = None
        self._idle = _WalkingSteps.PERIOD
        self._steady_time = 0.0

    def set_three_point(self, positions: FloatArray, orientations: FloatArray) -> None:
        """Update local wrist and torso poses without interrupting an ongoing step."""
        pos, quat = keypoint_arrays(positions, orientations, (3,), "three-point targets")
        self.local_positions[[4, 5, 1]] = pos
        self.local_orientations[[4, 5, 1]] = quat

    def set_world_three_point(self, positions: FloatArray, orientations: FloatArray) -> None:
        """Set prescribed world-frame wrists/torso without changing the root anchor."""
        pos, quat = keypoint_arrays(positions, orientations, (3,), "world targets")
        inverse = self.rotation.inv()
        self.clear_drive()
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
        self.clear_drive()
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

    def clear_drive(self) -> None:
        self._steps = None
        self._issued = None
        self._steady_command = None
        self._idle = _WalkingSteps.PERIOD
        self._steady_time = 0.0

    def drive(
        self,
        command: FloatArray,
        dt: float,
        offsets: Sequence[int],
        *,
        stance: KeypointPoses | None = None,
        carrying: bool = False,
    ) -> SparseReference:
        """Always integrate the current input. Add ankle targets for steady strides.

        A turn, reversal or release can invalidate a committed foothold. In
        that case let the tracker choose its feet while steering changes.
        Rejoin from measured feet once the new command has stabilised.
        """
        self.advance(command, dt)
        sparse = self.window(command, offsets)
        if stance is None:
            self.clear_drive()
            return sparse

        # From rest, confirm the input over two ticks. While already in
        # motion, wait for a steady direction and a new stance.
        settled = self._idle >= _WalkingSteps.PERIOD
        self._idle = self._idle + dt if not command.any() else 0.0
        if (
            self._steady_command is None
            or not _WalkingSteps.steady(self._steady_command, command)
            or (self._steps is not None and self._steps.carrying != carrying)
        ):
            self._steps = None
            self._issued = None
            self._steady_command = command.copy() if command.any() else None
            self._steady_time = _WalkingSteps.PERIOD if settled else dt
            return sparse
        if self._steps is None:
            self._steady_time += dt
            # During a reversal the old swing can still be in the air.
            # Never turn that measured ankle into a stationary foothold.
            # Allow two more control ticks for the arms to settle under load.
            replan_after = 0.24 if carrying else 0.20
            if (
                self._steady_time < replan_after
                or np.max(np.abs(stance.positions[2:4, 2] - _WalkingSteps.ANKLE_HEIGHT)) > 0.005
            ):
                return sparse
            self._steps = _WalkingSteps(stance, command, dt, carrying=carrying)
            return sparse
        self._issued = self._steps.window(self, sparse, command, dt, offsets)
        return self._issued

    def describe(self, actual: KeypointPoses, frame_id: str | None) -> dict[str, Any]:
        """Report the current reference without changing the walking plan or anchor."""
        issued = self._issued or self.window(np.zeros(3), [0])
        indices = list(_controlled(issued).values())
        errors = tracking_errors(actual, issued)
        return {
            "frame_id": frame_id,
            "body_names": list(errors),
            "positions": issued.positions[0, indices].tolist(),
            "orientations_wxyz": issued.orientations[0, indices].tolist(),
            "tracking_errors": errors,
            "reference_mode": issued.mode,
        }


def minimum_jerk(progress: FloatArray) -> FloatArray:
    """Quintic interpolation with zero endpoint velocity and acceleration."""
    u = np.clip(progress, 0, 1)
    return u**3 * (10 + u * (-15 + u * 6))


@dataclass(frozen=True)
class _Footstep:
    begin: float
    foot: int  # Right then left, matching keypoints 2 and 3.
    position: FloatArray
    orientation: FloatArray
    height: float


class _WalkingSteps:
    """Short flat-floor preview for the G1 in GlobalMocap.

    Only plan a swing when it enters the network's lookahead. Once shown,
    its landing stays fixed during small steering corrections. A new
    direction or release ends ankle tracking on the same tick.
    """

    ANKLE_HEIGHT = 0.035  # G1 ankle roll frame above the level floor.
    PERIOD = 0.52  # seconds per step
    PREPARE = 0.105  # seconds before the first weight transfer
    DOUBLE_SUPPORT = 0.14  # fraction of a step split across its ends

    @staticmethod
    def steady(initial: FloatArray, command: FloatArray) -> bool:
        """Only use landings in the tested speed range on a steady heading."""
        velocity = float(np.linalg.norm(command[:2]))
        yaw = abs(float(command[2]))
        return (
            float(np.linalg.norm(initial[:2] - command[:2])) <= 0.025
            and abs(float(initial[2] - command[2])) <= 0.025
            and (
                (0.125 <= velocity <= 0.216 and yaw <= 0.105)
                or (velocity <= 0.05 and 0.18 <= yaw <= 0.25)
            )
        )

    def __init__(
        self, stance: KeypointPoses, command: FloatArray, dt: float, *, carrying: bool
    ) -> None:
        self.carrying = carrying
        pos, quat = keypoint_arrays(stance.positions, stance.orientations, (6,), "walking stance")
        self.positions = pos[2:4].copy()
        self.orientations = quat[2:4].copy()
        self.elapsed = dt
        self.first = int(command[1] > 0 or (command[1] == 0 and command[2] > 0))
        self.next_step = 0
        self.preview: list[_Footstep] = []

    def window(
        self,
        anchor: GlobalReference,
        sparse: SparseReference,
        command: FloatArray,
        dt: float,
        offsets: Sequence[int],
    ) -> SparseReference:
        # At the loaded turn limit (0.20 rad/s), use 60% of the weight
        # transfer of a full stride. The feet move much less in a pivot.
        yaw = abs(float(command[2]))
        turn = yaw * 3.0 if self.carrying else yaw / 0.21
        intensity = min(1.0, max(float(np.linalg.norm(command[:2])) / 0.13, turn))
        self.elapsed += dt
        times = self.elapsed + np.asarray(offsets, dtype=np.float64) / CONTROL_RATE
        while self.preview and self.preview[0].begin + self.PERIOD <= self.elapsed:
            done = self.preview.pop(0)
            self.positions[done.foot] = done.position
            self.orientations[done.foot] = done.orientation

        while (begin := self.PREPARE + self.next_step * self.PERIOD) <= times.max():
            # A shorter first step ends below the projected body at touchdown.
            # Subsequent feet aim for the middle of the next support phase.
            landing = begin + (1.0 if self.next_step == 0 else 1.5) * self.PERIOD
            centre, orientation = anchor._project(command, max(0.0, landing - self.elapsed))
            matrix = orientation.as_matrix()
            yaw = math.atan2(matrix[1, 0], matrix[0, 0])
            foot = (self.first + self.next_step) % 2
            side = 2 * foot - 1
            target = centre + Rotation.from_euler("z", yaw).apply([-0.023, side * 0.115, 0.0])
            target[2] = self.ANKLE_HEIGHT
            toe = Rotation.from_euler("z", yaw + side * 0.06).as_quat(scalar_first=True)
            self.preview.append(_Footstep(begin, foot, target, toe, 0.092 * intensity))
            self.next_step += 1

        pos, quat = sparse.positions.copy(), sparse.orientations.copy()
        pos[:, 2:4], quat[:, 2:4] = self.positions, self.orientations
        for step in self.preview:
            phase = (times - step.begin) / self.PERIOD
            u = np.clip((phase - self.DOUBLE_SUPPORT / 2) / (1 - self.DOUBLE_SUPPORT), 0, 1)
            alpha = minimum_jerk(u)[:, None]
            i = step.foot + 2
            pos[:, i] += (step.position - pos[:, i]) * alpha
            pos[:, i, 2] += step.height * (4 * u * (1 - u)) ** 2.25
            start = Rotation.from_quat(quat[:, i], scalar_first=True)
            end = Rotation.from_quat(step.orientation, scalar_first=True)
            delta = Rotation.from_rotvec((start.inv() * end).as_rotvec() * alpha)
            quat[:, i] = (start * delta).as_quat(scalar_first=True)

        # Move the wrists and torso together over the supporting foot.
        # Lead the swing by 7% of a step to begin unloading the foot.
        cycle = (times - self.PREPARE) / self.PERIOD
        weight = (
            (1 - 2 * self.first)
            * 0.041
            * intensity
            * np.sin(np.pi * (cycle + 0.07))
            * minimum_jerk(times / 0.12)
        )
        weight += command[1] * 0.08 * minimum_jerk(times / 0.30)
        matrix = anchor.rotation.as_matrix()
        heading = math.atan2(matrix[1, 0], matrix[0, 0]) + command[2] * (times - self.elapsed)
        rise = 0.007 * intensity * np.sin(np.pi * cycle) ** 2
        shift = np.column_stack((-np.sin(heading) * weight, np.cos(heading) * weight, rise))
        pos[:, 1] += shift
        # Let the arms absorb part of the weight shift when transporting a load.
        pos[:, 4:6] += shift[:, None] * (0.55 if self.carrying else 1.0)
        return SparseReference("five_point", pos, quat)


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
