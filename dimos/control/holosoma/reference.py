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
from itertools import pairwise
import math
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import (
    CONTROL_RATE,
    JOINT_NAMES,
    FloatArray,
    KeypointPoses,
    MotorTargets,
    SparseReference,
    finite,
    keypoint_arrays,
    quaternion,
)

# Both seven-joint arms are contiguous at the end of the G1 control order.
_ARMS = slice(JOINT_NAMES.index("left_shoulder_pitch_joint"), None)


@dataclass(frozen=True)
class ArmReturn:
    """Hand off from a manipulation pose to free walking without a step in arm effort.

    Switching from sparse wrist tracking to joint tracking changes the policy
    output even if the first joint reference is exactly the measured pose.
    Crossfade the two bounded arm commands briefly. Keep the arms up for the
    first step before easing into the planner's swing, so the fingers have
    time to move away from the table. The legs and waist follow every input.
    """

    measured: FloatArray
    previous: MotorTargets

    _COMMAND_S = 0.42
    _CLEARANCE_S = 0.55
    _RETURN_S = 2.15

    @classmethod
    def from_pose(cls, joints: FloatArray, previous: MotorTargets) -> "ArmReturn":
        return cls(joints[_ARMS].copy(), previous)

    def apply_reference(self, joints: FloatArray, frame: int) -> None:
        # Use the same timeline throughout the lookahead, before computing dq.
        times = (frame + np.arange(len(joints))) / CONTROL_RATE
        weight = minimum_jerk((times - self._CLEARANCE_S) / self._RETURN_S)
        arms = joints[:, _ARMS]
        arms[:] = self.measured + weight[:, None] * (arms - self.measured)

    def apply_command(self, frame: int, q: FloatArray, dq: FloatArray, tau: FloatArray) -> None:
        if frame >= CONTROL_RATE * self._COMMAND_S:
            return
        weight = float(minimum_jerk(np.asarray(frame / (CONTROL_RATE * self._COMMAND_S))))
        # Interpolate all three fields together. A position target at a
        # joint bound can carry part of the same PD effort in dq or tau.
        for current, prior in (
            (q, self.previous.q),
            (dq, self.previous.dq),
            (tau, self.previous.tau),
        ):
            # Even a weighted sum of *equal* limits can round one ULP
            # outside them. Stay inside the two already validated endpoints.
            start, end = prior[_ARMS], current[_ARMS]
            current[_ARMS] = np.clip(
                start + weight * (end - start), np.minimum(start, end), np.maximum(start, end)
            )

    def remaining(self, frame: int) -> float:
        return max(0.0, self._CLEARANCE_S + self._RETURN_S - frame / CONTROL_RATE)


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

        self.clear_drive()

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
        self._steps: _WalkingSteps | None = None
        self._carry_steps: _CarrySteps | None = None
        self._issued: SparseReference | None = None
        self._steady_command: FloatArray | None = None
        self._velocity = np.zeros(3)
        self._settling = np.zeros((3, 3))
        self._settling_age = math.inf
        self._idle = _WalkingSteps.REST
        self._steady_time = 0.0

    @staticmethod
    def carry_planner_command(command: FloatArray) -> FloatArray:
        """Request a stepping motion, keeping the operator's turn rate.

        At 0.13 to 0.14 m/s, SONIC can translate both soles together for
        several seconds. Its slow walk around 0.4 m/s alternates support.
        This speed conditions the planner only. The grasp and world path
        always use the original, load-limited velocity.
        """
        velocity = finite(command, (3,), "carry velocity").copy()
        velocity[:2] *= 3
        return velocity

    def follow_lower_body(
        self, plan: Sequence[KeypointPoses], command: FloatArray, offsets: Sequence[int]
    ) -> SparseReference:
        """Transport the measured grasp along the commanded path at 50 Hz.

        SONIC supplies foot motion relative to its pelvis. Its predicted
        world displacement, pelvis yaw oscillation and arm swing must not
        accumulate in either the operator's path or the held object.
        """
        if (
            not plan
            or len(plan) != len(offsets)
            or offsets[0] != 0
            or any(b <= a for a, b in pairwise(offsets))
        ):
            raise ValueError("Carry plan needs one pose per increasing offset, starting at zero")
        if self._carry_steps is None:
            self._carry_steps = _CarrySteps(plan[0])
            # reanchor preserved the old world targets. The pelvis slot
            # now represents the moving origin, not the pre-pickup pose.
            self.local_positions[0] = 0
            self.local_orientations[0] = [1, 0, 0, 0]
        self.advance(command, 1 / CONTROL_RATE)
        held = self.window(command, offsets)
        self._issued = self._carry_steps.retarget(held, plan, offsets)
        return self._issued

    def _walk_command(
        self, command: FloatArray, dt: float, stance: KeypointPoses, carrying: bool
    ) -> FloatArray:
        """Ramp into a stride. Never integrate a released or reversed direction.

        A sidestep leaves less room to brake on the outer foot than a
        forward step. The load controller already limits its own velocity.
        """
        target = finite(command, (3,), "walking velocity").copy()
        speed = float(np.linalg.norm(target[:2]))
        if carrying or speed <= 0.05:
            # Fine alignment commands already move at most 1 mm per tick.
            self._velocity = target.copy()
            return target

        # Preserve the stick direction even when a diagonal hits a limit.
        direction = target[:2] / speed
        speed /= max(1.0, speed / 0.20, abs(target[1]) / 0.15)
        target[:2] = direction * speed
        current = max(0.0, float(self._velocity[:2] @ direction))
        ramp = min(speed, current + _WalkingSteps.ACCELERATION * dt)
        if self._steps is None and self._idle < _WalkingSteps.REST and speed > 0.075:
            # When reversing in mid-swing the body can travel another 6 cm
            # in the old direction. Until we have two feet to plan from,
            # avoid adding a long catch-up step to that error. Keep a slow
            # response in the new direction, never momentum in the old one.
            matrix = self.rotation.as_matrix()
            heading = math.atan2(matrix[1, 0], matrix[0, 0])
            travel_axis = Rotation.from_euler("z", heading).apply([*direction, 0.0])
            lead = float((self.position - stance.positions[0]) @ travel_axis)
            ramp = min(ramp, max(0.015, (0.040 - lead) / 0.20))
        self._velocity[:2] = direction * ramp
        self._velocity[2] = target[2]
        return target

    def _walk_window(self, target: FloatArray, offsets: Sequence[int]) -> SparseReference:
        """Include acceleration in the tracker preview, even while turning.

        Each future interval uses the same body-frame arc as advance().
        Add only displacement above the current speed. This keeps overlapping
        windows identical for a held input, without delaying its release.
        """
        velocity = self._velocity
        preview = self.window(velocity, offsets)
        remaining = target[:2] - velocity[:2]
        increase = float(np.linalg.norm(remaining))
        if increase < 1e-12 or not max(offsets):
            return preview
        ticks = np.arange(1, max(offsets) + 1)
        ramp = ticks[:, None] * (_WalkingSteps.ACCELERATION / CONTROL_RATE)
        dx, dy = (remaining * np.minimum(1.0, ramp / increase)).T
        matrix = self.rotation.as_matrix()
        turn = target[2] / CONTROL_RATE
        heading = math.atan2(matrix[1, 0], matrix[0, 0]) + (ticks - 0.5) * turn
        front, side = np.cos(heading), np.sin(heading)
        delta = np.column_stack((front * dx - side * dy, side * dx + front * dy))
        distance = np.vstack((np.zeros((1, 2)), np.cumsum(delta, axis=0)))
        distance *= np.sinc(turn / (2 * np.pi)) / CONTROL_RATE
        preview.positions[:, :, :2] += distance[list(offsets), None, :]
        return preview

    def drive(
        self,
        command: FloatArray,
        dt: float,
        offsets: Sequence[int],
        *,
        stance: KeypointPoses | None = None,
        carrying: bool = False,
    ) -> SparseReference:
        """Integrate steering now. Only issue foot targets from a measured stance."""
        if stance is None:
            self.clear_drive()
            self.advance(command, dt)
            return self.window(command, offsets)

        command = self._walk_command(command, dt, stance, carrying)
        self.advance(self._velocity, dt)
        sparse = self._walk_window(command, offsets)
        settled = self._idle >= _WalkingSteps.REST
        self._idle = self._idle + dt if not command.any() else 0.0
        compatible = (
            self._steady_command is not None
            and _WalkingSteps.steady(
                self._steady_command, command, carrying, walking=self._steps is not None
            )
            and (self._steps is None or self._steps.carrying == carrying)
        )
        # While steering, compare each stick sample with the preceding one.
        # Small corrections can add up to a turn without breaking stride.
        # A load still requires the narrower envelope of the initial input.
        if not compatible or not carrying:
            self._steady_command = command.copy() if command.any() else None
        if not compatible:
            if self._steps is not None and self._steps.carrying == carrying:
                self._settling = self._steps.offset
                self._settling_age = 0.0
            self._steps = None
            self._issued = None
            self._steady_time = _WalkingSteps.REST if settled else dt
        elif self._steps is None:
            # A reversal can catch the old swing in the air. Never use a
            # raised foot as a foothold. Allow two extra ticks under load.
            self._steady_time += dt
            ready = self._steady_time >= (0.24 if carrying else 0.20)
            heels = stance.positions[2:4, 2] - _WalkingSteps.ANKLE_HEIGHT
            if ready and np.max(np.abs(heels)) <= 0.005:
                self._steps = _WalkingSteps(stance, command, dt, carrying=carrying)
        else:
            if self._steps.adapt_sway:
                self._steps.observe_swing(stance)
            sparse = self._steps.window(self, sparse, command, dt, offsets)

        # Drop ankle targets and travel immediately. Relax the last arm
        # swing or loaded weight shift without changing wrist calibration.
        # Removing the entire offset on release can tip a held object.
        self._settling_age += dt
        # Allow 0.15 s extra for a full 30 mm rise. Keep lowering even
        # if the next stride starts before the upper body has settled.
        duration = 0.26 if carrying else 0.21 + 5.0 * self._settling[0, 2]
        if self._settling_age < duration:
            t = self._settling_age + np.asarray(offsets) / CONTROL_RATE
            decay = (1 - minimum_jerk(t / duration))[:, None, None]
            remaining = decay * self._settling[None]
            sparse.positions[:, [1, 4, 5]] += remaining
            if self._steps is not None:
                self._steps.offset += remaining[0]
        self._issued = sparse
        return sparse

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


class _CarrySteps:
    """Retarget learned G1 footsteps to a rigid load on the flat kitchen floor.

    Use the planned ankle height difference as a signed weight transfer:
    positive lifts the right foot and moves the torso over the left. There
    is no local gait clock or alternating foot schedule. Only slot zero of
    the lookahead is committed to history.
    """

    def __init__(self, entry: KeypointPoses) -> None:
        self.entry_yaw = Rotation.from_quat(entry.orientations[0], scalar_first=True).as_euler(
            "xyz"
        )[2]
        self.stance = entry.positions[2:4, :2] - entry.positions[0, :2]
        self.elapsed = 0.0
        self.feet = entry.positions[2:4].copy()
        self.transfer = 0.0

    def retarget(
        self, held: SparseReference, plan: Sequence[KeypointPoses], offsets: Sequence[int]
    ) -> SparseReference:
        pos, quat = held.positions, held.orientations
        seconds = np.asarray(offsets, dtype=np.float64) / CONTROL_RATE
        yaw = Rotation.from_quat(quat[:, 0], scalar_first=True).as_euler("xyz")[:, 2]
        planned = np.stack([sample.positions[2:4] - sample.positions[0] for sample in plan])
        # Preserve the entry stance width. Ease out the reach over the
        # first second while shortening stride excursions on both sides.
        self.elapsed += 1 / CONTROL_RATE
        centre = self.stance.mean(axis=0)
        neutral = self.stance - (1 - np.exp(-self.elapsed - seconds))[:, None, None] * centre
        turn = Rotation.from_euler("z", (yaw - self.entry_yaw)[:, None]).as_matrix()
        stance = np.einsum("tij,tkj->tki", turn[:, :2, :2], neutral)
        feet = pos[:, 2:4]
        feet[:, :, :2] = pos[:, :1, :2] + stance + 0.4 * (planned[:, :, :2] - stance)

        # The slow walk can put both soles below the floor. Remove common
        # height error, leaving one flat support and up to 100 mm of lift.
        transfer = np.tanh((planned[:, 0, 2] - planned[:, 1, 2]) / 0.045)
        feet[:, :, 2] = _WalkingSteps.ANKLE_HEIGHT + 0.10 * np.maximum(
            transfer[:, None] * [1, -1], 0
        )
        rotations = np.vstack([sample.orientations[2:4] for sample in plan])
        foot_yaw = (
            Rotation.from_quat(rotations, scalar_first=True).as_euler("xyz")[:, 2].reshape(-1, 2)
        )
        toe_out = (foot_yaw - yaw[:, None] + np.pi) % (2 * np.pi) - np.pi
        heading = yaw[:, None] + 0.25 * toe_out
        quat[:, 2:4] = (
            Rotation.from_euler("z", heading.reshape(-1, 1))
            .as_quat(scalar_first=True)
            .reshape(-1, 2, 4)
        )

        # Shift weight toward the upcoming support before lifting a foot.
        # Ease landings over 70 ms. The wrists share a quarter of the
        # lateral shift so the load stays level and the grasp stays rigid.
        feet_at, weight = self.feet, self.transfer
        lateral = np.column_stack((-np.sin(yaw), np.cos(yaw)))
        for i, dt in enumerate(np.diff(seconds, prepend=-1 / CONTROL_RATE)):
            feet_at = feet_at + min(1.0, dt / 0.07) * (feet[i] - feet_at)
            weight += min(1.0, dt / 0.10) * (transfer[-1] - weight)
            feet[i] = feet_at
            shift = 0.065 * weight * lateral[i]
            pos[i, 1, :2] += shift
            pos[i, 4:6, :2] += 0.25 * shift
            if i == 0:
                self.feet, self.transfer = feet_at, weight
        return SparseReference("five_point", pos, quat)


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


@dataclass(frozen=True, kw_only=True)
class _Stride:
    """G1 flat-floor support timing in seconds, metres and fractions of a step."""

    seconds: float
    sway: float
    lift: float
    half_width: float
    lead: float = 0.07
    rollover: float = 0.0  # toe-off to heel strike, radians
    swing_advance: float = 0.0  # fraction of the swing at mid-height
    double_support: float = 0.06
    prepare: float = 0.07
    rise: float = 0.010
    wrist_share: float = 1.0
    ankle_x: float = -0.023

    @classmethod
    def select(cls, command: FloatArray, carrying: bool, *, stagger: float) -> "_Stride":
        forward, side, turn = command
        if carrying:
            # Keep the hands steady during weight transfer. A loaded
            # pivot needs full unloading even at a low yaw rate.
            if abs(turn) > 0.15:
                return cls(
                    seconds=0.62,
                    sway=0.062,
                    lift=0.120,
                    half_width=0.110,
                    lead=0.14,
                    double_support=0.10,
                    prepare=0.105,
                    rise=0.007,
                    wrist_share=0.58,
                )
            if forward < -0.10:
                # Back out on flat feet. If the left foot already trails,
                # transfer farther over the right before lifting it.
                shift = float(np.clip(-0.28 * stagger, -0.006, 0.013))
                return cls(
                    seconds=0.54,
                    sway=0.060 + shift,
                    lift=0.112,
                    half_width=0.110,
                    ankle_x=-0.010,
                    lead=0.11,
                    prepare=0.105,
                    rise=0.007,
                    wrist_share=0.50,
                )
            # A sidestep needs more time on the planted foot. Keep
            # lengthwise travel unchanged as the load approaches the counter.
            across = float(np.clip((abs(side) - abs(forward)) / 0.10, 0.0, 1.0))
            return cls(
                seconds=0.52 + across * (0.56 - 0.52),
                sway=0.041 + across * (0.052 - 0.041),
                lift=0.092 + across * (0.098 - 0.092),
                lead=0.07 + across * (0.125 - 0.07),
                half_width=0.115,
                # During descent the load can take the centre of mass
                # to the front of the soles. Land under the reach.
                ankle_x=0.007,
                double_support=0.14,
                prepare=0.105,
                rise=0.007,
                wrist_share=0.55,
            )
        if np.linalg.norm(command[:2]) < 0.06:
            return cls(
                seconds=0.56,
                sway=0.047,
                lift=0.100,
                half_width=0.115,
                double_support=0.08,
                prepare=0.09,
                rise=0.009,
            )
        if forward < 0:
            # Backing diagonally crosses the old forward/side threshold
            # on almost every stick correction. Blend the support timing
            # and landing width by the lateral share of squared speed.
            lateral = side**2 / (forward**2 + side**2)
            return cls(
                seconds=0.54 + 0.02 * lateral,
                sway=0.055 - 0.007 * lateral,
                lift=0.110 - 0.008 * lateral,
                half_width=0.110 + 0.010 * lateral,
                lead=0.13 * lateral,
                rollover=0.25 - 0.04 * lateral,
            )
        if abs(side) >= forward:
            # Ease off as the forward component unloads the trailing foot.
            fraction = forward / abs(side)
            return cls(
                seconds=0.56,
                sway=0.048 - 0.012 * fraction,
                lift=0.102,
                half_width=0.120,
                lead=0.13 - 0.06 * fraction,
                rollover=0.21,
            )
        # Bring the foot through a little earlier so it has time to
        # slow down before contact. Ease off toward a diagonal step.
        straight = 1.0 - abs(side) / forward
        return cls(
            seconds=0.60,
            sway=0.038,
            lift=0.085 - 0.005 * straight,
            half_width=0.110,
            lead=0.03,
            ankle_x=-0.014 - 0.008 * straight,
            swing_advance=0.055 * straight,
        )


class _WalkingSteps:
    """Commit a landing once it enters the model's lookahead.

    Small steering corrections leave it planted. Release or reversal
    discards it immediately, without forcing a swing through the floor.
    """

    ANKLE_HEIGHT = 0.035
    ACCELERATION = 0.30  # m/s², about one step to full forward speed
    REST = 0.52

    @staticmethod
    def steady(initial: FloatArray, command: FloatArray, carrying: bool, *, walking: bool) -> bool:
        speed = float(np.linalg.norm(command[:2]))
        yaw = abs(float(command[2]))
        linear_change = float(np.linalg.norm(initial[:2] - command[:2]))
        turn_change = abs(float(initial[2] - command[2]))
        if carrying:
            # Braking from a loaded walk still moves the torso 10–16 cm
            # below 0.125 m/s. Keep stepping under the load through that
            # approach. A slow lift or a fine adjustment cannot start a gait.
            if (
                walking
                and initial[0] >= 0.125
                and 0.060 <= command[0] < initial[0]
                and abs(initial[1] - command[1]) <= 0.025
                and yaw <= 0.025
                and turn_change <= 0.025
            ):
                return True
            return (
                linear_change <= 0.025
                and turn_change <= 0.025
                and (
                    (0.125 <= speed <= 0.216 and yaw <= 0.105)
                    or (speed <= 0.05 and 0.18 <= yaw <= 0.25)
                )
            )
        return (speed >= 0.075 or yaw >= 0.12) and linear_change <= 0.065 and turn_change <= 0.09

    def __init__(
        self, stance: KeypointPoses, command: FloatArray, dt: float, *, carrying: bool
    ) -> None:
        self.carrying = carrying
        pos, quat = keypoint_arrays(stance.positions, stance.orientations, (6,), "walking stance")
        pelvis = Rotation.from_quat(quat[0], scalar_first=True)
        stagger = float(pelvis.inv().apply(pos[3] - pos[2])[0])
        self.stride = _Stride.select(command, carrying, stagger=stagger)
        # Keep the feedback mode fixed for a sequence, even if a small
        # steering correction takes the stick across the trigger speed.
        pivot = np.linalg.norm(command[:2]) < 0.06
        backing_across = not carrying and command[0] < 0 and abs(command[1]) > 0.06
        self._loaded_reverse = carrying and command[0] < -0.10
        self._loaded_pivot = carrying and pivot
        self._sidestep = abs(command[1]) > max(abs(command[0]), 0.10 if carrying else 0.06)
        self.adapt_sway = pivot or self._loaded_reverse or self._sidestep or backing_across
        self.positions = pos[2:4].copy()
        self.orientations = quat[2:4].copy()
        self.elapsed = dt
        self.first = int(command[1] > 0 or (command[1] == 0 and command[2] > 0))
        if self._loaded_reverse:
            self.first = 1
        elif self._loaded_pivot:
            # At the end of a backstep, the feet can be farther apart
            # fore and aft than a step of yaw will take them. Bring the
            # trailing foot through first instead of turning across it.
            travel = 2 * self.stride.half_width * math.sin(abs(command[2]) * self.stride.seconds)
            if abs(stagger) > travel:
                self.first = int(stagger < 0)
        elif not carrying and abs(command[0]) > abs(command[1]) + 0.015:
            # Start with the trailing foot. In a nearly square G1 stance
            # the left foot sits slightly ahead. Keep that ordering within
            # the deadband so backing up unloads the left foot first.
            front_foot = int(stagger >= -0.024)
            self.first = front_foot if command[0] < 0 else 1 - front_foot
        self._forward = not carrying and command[0] > max(0.06, abs(command[1]))
        self._extension = 0.0
        self.next_step = 0
        self.preview: list[_Footstep] = []
        self.offset = np.zeros((3, 3))
        self._observed = -1
        self._clearance = 0.0
        self._other_clearance = 0.0
        self._extra_sway = np.zeros(2)

    def _correct_sway(self, previous: float) -> float:
        """Bound the next transfer to keep the opposite sole loaded."""
        if self._loaded_reverse:
            # A one-handed load can leave one foot dragging and the
            # other clearing easily. Aim each sole at 25–30 mm. Couple
            # the corrections only when the opposite step goes very high.
            high = max(0.0, max(self._clearance, self._other_clearance - 0.026) - 0.030)
            boost = 0.55 * max(0.0, 0.025 - self._clearance)
            return float(np.clip(boost - 0.75 * high, -0.022, 0.012))
        if self._loaded_pivot and self._observed >= 2:
            # A one-handed carry often leaves the same sole grazing
            # the floor on every turn. Learn its extra transfer after
            # seeing a full pair, then bleed it off on high swings.
            boost = 0.52 * max(0.0, 0.028 - self._clearance)
            high = max(0.0, self._clearance - 0.031, self._other_clearance - 0.043)
            limit = 0.0 if self._other_clearance > 0.047 else 0.027
            return float(np.clip(0.86 * previous + boost - 0.76 * high, -0.011, limit))
        if self.carrying:
            # The first two turning steps can barely clear. Do not
            # compound that error into a hop when the next pair swings.
            boost = 0.36 * max(0.0, 0.026 - self._clearance)
            high = max(0.0, self._clearance - 0.035, self._other_clearance - 0.040)
            limit = 0.0 if self._other_clearance > 0.042 else 0.011
            return float(np.clip(0.44 * previous + boost - 0.62 * high, -0.011, limit))
        # The unloaded tracker responds more strongly to lateral shifts.
        limit = 0.0 if self._other_clearance > 0.050 else 0.006
        return float(np.clip(0.6 * previous + 0.24 * (0.027 - self._clearance), -0.008, limit))

    def observe_swing(self, stance: KeypointPoses) -> None:
        """Correct the next weight transfer using the lowest point on the moving sole."""
        index = math.floor((self.elapsed - self.stride.prepare) / self.stride.seconds)
        if index < 0:
            return
        if index != self._observed:
            # Adjust the next swing of the foot we just measured. It is
            # still beyond the tracker's 160 ms preview. An excessively
            # high first step needs less weight transfer on its next swing.
            if self._observed >= 0:
                side = (self.first + self._observed) % 2
                self._extra_sway[side] = self._correct_sway(self._extra_sway[side])
            self._other_clearance = self._clearance
            self._observed = index
            self._clearance = 0.0
        # The G1 ankle can rise 30 mm with both toes still dragging.
        # Project the four 5 mm sole spheres onto the flat floor using FK.
        foot = (self.first + index) % 2
        body = 2 + foot
        up = Rotation.from_quat(stance.orientations[body], scalar_first=True).as_matrix()[2]
        heel = -0.05 * up[0] - 0.025 * abs(up[1])
        toe = 0.12 * up[0] - 0.030 * abs(up[1])
        low = stance.positions[body, 2] - 0.030 * up[2] - 0.005 + min(heel, toe)
        self._clearance = max(self._clearance, float(low))
        if self._loaded_pivot and self._clearance > 0.035:
            # Brake the very next transfer before the weight changes
            # sides. Waiting another pair can take both feet off the floor.
            other = 1 - foot
            limit = max(-0.011, 0.72 * (0.035 - self._clearance))
            self._extra_sway[other] = min(self._extra_sway[other], limit)

    def window(
        self,
        anchor: GlobalReference,
        sparse: SparseReference,
        command: FloatArray,
        dt: float,
        offsets: Sequence[int],
    ) -> SparseReference:
        stride = self.stride
        # The loaded approach also accepts small simultaneous turns.
        intensity = 1.0
        if self.carrying:
            intensity = min(
                1.0, max(float(np.linalg.norm(command[:2])) / 0.13, abs(float(command[2])) / 0.20)
            )
        self.elapsed += dt
        times = self.elapsed + np.asarray(offsets, dtype=np.float64) / CONTROL_RATE
        while self.preview and self.preview[0].begin + stride.seconds <= self.elapsed:
            done = self.preview.pop(0)
            self.positions[done.foot] = done.position
            self.orientations[done.foot] = done.orientation

        while (begin := stride.prepare + self.next_step * stride.seconds) <= times.max():
            # A shorter first step ends below the projected body at touchdown.
            # Subsequent feet aim for the middle of the next support phase.
            landing = begin + (1.0 if self.next_step == 0 else 1.5) * stride.seconds
            centre, orientation = anchor._project(command, max(0.0, landing - self.elapsed))
            matrix = orientation.as_matrix()
            yaw = math.atan2(matrix[1, 0], matrix[0, 0])
            foot = (self.first + self.next_step) % 2
            side = 2 * foot - 1
            if self.carrying and (command[0] < -0.10 or abs(command[2]) > 0.15):
                # Picking up reanchors the root at the measured pelvis. In
                # reverse and in a pivot, keep the stance under the loaded
                # torso, which may be offset from that new pivot.
                centre[:2] += orientation.apply(anchor.local_positions[1])[:2]
            width, lift = stride.half_width, stride.lift
            if self._sidestep and not self.carrying:
                width, lift = self._lateral_step(foot, centre, yaw, command)
            target = centre + Rotation.from_euler("z", yaw).apply(
                [stride.ankle_x, side * width, 0.0]
            )
            target[2] = self.ANKLE_HEIGHT
            toe = Rotation.from_euler("z", yaw + side * 0.06).as_quat(scalar_first=True)
            self.preview.append(_Footstep(begin, foot, target, toe, lift * intensity))
            self.next_step += 1

        pos, quat = sparse.positions.copy(), sparse.orientations.copy()
        pos[:, 2:4], quat[:, 2:4] = self.positions, self.orientations
        for step in self.preview:
            phase = (times - step.begin) / stride.seconds
            u = np.clip((phase - stride.double_support / 2) / (1 - stride.double_support), 0, 1)
            # Shift horizontal progress without moving either endpoint
            # or changing the time of peak clearance.
            progress = u
            if stride.swing_advance:
                progress = u + stride.swing_advance * (4 * u * (1 - u)) ** 2
            alpha = minimum_jerk(progress)[:, None]
            i = step.foot + 2
            pos[:, i] += (step.position - pos[:, i]) * alpha
            pos[:, i, 2] += step.height * (4 * u * (1 - u)) ** 2.25
            start = Rotation.from_quat(quat[:, i], scalar_first=True)
            end = Rotation.from_quat(step.orientation, scalar_first=True)
            delta = Rotation.from_rotvec((start.inv() * end).as_rotvec() * alpha)
            ankle = start * delta
            if stride.rollover:
                # Pitch through the swing. Both endpoints stay flat.
                pitch = stride.rollover * (1 - 2 * u) * (4 * u * (1 - u)) ** 1.8
                ankle = ankle * Rotation.from_euler("y", pitch[:, None])
            quat[:, i] = ankle.as_quat(scalar_first=True)

        # Shift the weight over the support before lifting the other foot.
        cycle = (times - stride.prepare) / stride.seconds
        weight = (
            (1 - 2 * self.first)
            * stride.sway
            * intensity
            * np.sin(np.pi * (cycle + stride.lead))
            * minimum_jerk(times / 0.12)
        )
        if self.adapt_sway:
            # Positive sway unloads the right foot. Vary only the amplitude,
            # preserving the zero crossings and the current support timing.
            extra = np.where(weight >= 0, self._extra_sway[0], self._extra_sway[1])
            weight += extra * weight / stride.sway
        weight += command[1] * 0.08 * minimum_jerk(times / 0.30)
        matrix = anchor.rotation.as_matrix()
        heading = math.atan2(matrix[1, 0], matrix[0, 0]) + command[2] * (times - self.elapsed)
        if not self.carrying:
            # Steering can put an already committed foothold well inside
            # the nominal stance. Recentre between the feet, then bias
            # toward the support in proportion to this phase's transfer.
            lateral = np.column_stack((-np.sin(heading), np.cos(heading)))
            feet = np.sum((pos[:, 2:4, :2] - pos[:, 1:2, :2]) * lateral[:, None], axis=-1)
            error = np.where(
                weight > 0, feet[:, 1] - stride.half_width, feet[:, 0] + stride.half_width
            )
            transfer = np.minimum(1.0, np.abs(weight) / stride.sway)
            correction = 0.25 * feet.mean(axis=1) + 0.5 * transfer * error
            # Fade back to the calibrated pivot as translation stops.
            travel = min(1.0, float(np.linalg.norm(command[:2])) / 0.075)
            weight += travel * np.clip(correction, -0.052, 0.052) * minimum_jerk(times / 0.37)
        rise = stride.rise * intensity * np.sin(np.pi * cycle) ** 2
        shift = np.column_stack((-np.sin(heading) * weight, np.cos(heading) * weight, rise))
        pos[:, 1] += shift
        if not self.carrying:
            self._free_arms(pos, command, times, cycle, heading, dt)
        else:
            self.offset[0] = shift[0]
            self.offset[1:] = stride.wrist_share * shift[0]
        pos[:, 4:6] += shift[:, None] * stride.wrist_share
        return SparseReference("five_point", pos, quat)

    def _lateral_step(
        self, foot: int, centre: FloatArray, yaw: float, command: FloatArray
    ) -> tuple[float, float]:
        """Return the lateral reach and lift of this swing in metres."""
        stride = self.stride
        side = 2 * foot - 1
        fraction = float(np.clip((abs(command[1]) - abs(command[0])) / 0.12, 0.0, 1.0))
        if side * command[1] <= 0:
            # The trailing sole skims the ground as the feet come together.
            return stride.half_width, stride.lift + 0.014 * fraction

        # Give the leading foot room to brake, without lifting it as high.
        width = stride.half_width + 0.010 * fraction
        if self.next_step == 0:
            # A quick reversal can start more than half a step wider than
            # neutral. Bound the first landing from the planted foot so
            # that the next step can bring the feet back under the body.
            axis = side * np.array([-math.sin(yaw), math.cos(yaw), 0.0])
            support = self.positions[1 - foot]
            travel = stride.seconds * abs(command[1])
            if (self.positions[foot] - support) @ axis >= 2 * stride.half_width + travel / 2:
                span = width + stride.half_width + 1.5 * travel
                excess = (centre - support) @ axis + width - span
                width -= fraction * max(0.0, excess)
        return width, stride.lift - 0.030 * fraction

    def _free_arms(
        self,
        pos: FloatArray,
        command: FloatArray,
        times: FloatArray,
        cycle: FloatArray,
        heading: FloatArray,
        dt: float,
    ) -> None:
        """Straighten after the first step, preserving the operator's resting targets."""
        period = self.stride.seconds
        forward, side = command[:2]
        tall = np.zeros_like(times)
        if self._forward:
            # Come up gradually over one left/right cycle. Ease down
            # again on a turn into a sidestep without resetting either foot.
            goal = np.clip((forward - max(0.08, abs(side))) / 0.12, 0, 1)
            elapsed = np.maximum(0.0, times - max(period, self.elapsed - dt))
            change = goal - self._extension
            progress = self._extension + np.clip(
                change, -elapsed / (2 * period), elapsed / (2 * period)
            )
            self._extension = float(progress[0])
            tall = minimum_jerk(progress)

        # The right arm advances with the left foot. The G1's open
        # fingers need more clearance as they pass behind the hip.
        amplitude = (0.040 if forward > 0 else 0.018) + 0.025 * tall
        arm = amplitude * (forward / 0.20) * np.cos(np.pi * cycle) * (1 - 2 * self.first)
        arm *= minimum_jerk(times / (0.66 * period))
        front, left = np.cos(heading), np.sin(heading)
        rise = 0.030 * tall
        pos[:, 1, 2] += rise
        self.offset[0, 2] = rise[0]
        for wrist, sign in ((4, 1), (5, -1)):
            reach = -sign * arm - 0.015 * tall
            width = sign * tall * (0.015 + 0.55 * np.maximum(0.0, sign * arm))
            shift = np.column_stack(
                (front * reach - left * width, left * reach + front * width, -0.015 * tall)
            )
            pos[:, wrist] += shift
            self.offset[wrist - 3] = shift[0]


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
