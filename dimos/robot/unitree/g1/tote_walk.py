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

"""Contact-timed approach to the kitchen counter, in the apartment's task frame.

The reference moves both closed wrists as one rigid assembly. Only Holosoma
and the ordinary G1 actuators move the robot. The tote remains a free body.
"""

from dataclasses import dataclass
from typing import Literal, Self

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator
from scipy.interpolate import PchipInterpolator
from scipy.linalg import solve_banded
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    keypoint_arrays,
)
from dimos.robot.unitree.g1.motion_trajectory import (
    FivePointTrajectory,
    WorldTrajectory,
    minimum_jerk,
)

# One centreline pose per footfall (x, y in metres, heading in degrees).
# Step right first, round the north-east table corner, then approach head on.
# The last step closes the stance. This route is specific to the apartment.
_APPROACH = (
    (0.03, 0.16, 166),
    (0.08, 0.24, 154),
    (0.12, 0.42, 139),
    (0.12, 0.57, 128),
    (0.025, 0.77, 123),
    (-0.115, 0.96, 122),
    (-0.266, 1.16, 122),
    (-0.42, 1.37, 122),
    (-0.585, 1.58, 121),
    (-0.728, 1.78, 115),
    (-0.84, 1.96, 103),
)
_PREPARE_S = 1.5
_SETTLE_S = 1.25
_ANKLE_HEIGHT_M = 0.035
_STANCE_WIDTH_M = 0.205
_TORSO_RISE_M = 0.012
_MAX_PICKUP_REACH_M = 0.51
_HIP_CLEARANCE_M = 0.11


@dataclass(frozen=True)
class PlantedFeet:
    """Final ankle goals in the task frame, in the tracker's right/left order."""

    center: FloatArray
    heading: float
    width: float

    @property
    def forward(self) -> FloatArray:
        return np.array([np.cos(self.heading), np.sin(self.heading)])

    @property
    def left(self) -> FloatArray:
        return np.array([-np.sin(self.heading), np.cos(self.heading)])

    @property
    def targets(self) -> FloatArray:
        return self.center + np.array([[-1.0], [1.0]]) * self.left * self.width / 2

    def orientation(self, side: int) -> Rotation:
        return Rotation.from_euler("z", self.heading + side * np.deg2rad(6))

    def approach_distance(self, ankles: FloatArray) -> float:
        """Check the measured support before asking for the next pair of steps."""
        if (
            np.max(np.abs(ankles[:, 2] - _ANKLE_HEIGHT_M)) > 0.023
            or (ankles[1, :2] - ankles[0, :2]) @ self.left < 0.115
        ):
            raise ValueError("Align both feet flat and clear before pickup")
        distance = float(np.max(np.linalg.norm(self.targets - ankles[:, :2], axis=1)))
        if distance > 0.34:
            raise ValueError("Feet outside the pickup approach. Align before reaching")
        return distance

    def reference(
        self, start: KeypointPoses, goal: KeypointPoses, duration: float
    ) -> FivePointTrajectory:
        """Continue the landing without masking either foot or re-anchoring to slip."""
        motion = WorldTrajectory(start, goal.positions, goal.orientations, duration)
        if motion.peak_linear_speed > 0.25 or motion.peak_angular_speed > 1.0:
            raise ValueError("Planted reach exceeds the bounded wrist and torso move")
        body = motion.window(0, range(round(duration * CONTROL_RATE) + 1))
        pos, rot = body.positions.copy(), body.orientations.copy()
        pos[:, 2:4, :2] = self.targets
        pos[:, 2:4, 2] = _ANKLE_HEIGHT_M
        for foot, side in ((2, -1), (3, 1)):
            rot[:, foot] = self.orientation(side).as_quat(scalar_first=True)
        return FivePointTrajectory(pos, rot)


class PickupSteps(BaseModel):
    """Two or four unloaded steps to a table-relative stance during the reach.

    The wrist and torso endpoints stay those of the pickup. Both ankle goals
    are expressed about the final torso projection. The swing paths are
    disjoint in time, with quiet double support before and after the steps.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    # Torso target in the table frame, relative to the tote base. Orientation
    # follows the table heading. The approach replaces the relative torso shift.
    reach: FiniteFloat = Field(default=0.466, ge=0.43, le=_MAX_PICKUP_REACH_M)
    stance_width: FiniteFloat = Field(default=0.265, ge=0.20, le=0.30)
    heel_offset: FiniteFloat = Field(default=0.024, ge=0, le=0.06)
    sway: FiniteFloat = Field(default=0.036, ge=0.01, le=0.065)
    height: FiniteFloat = Field(default=0.105, ge=0.055, le=0.14)
    lead_foot: Literal["right", "left"] | None = None

    @property
    def max_reach(self) -> float:
        return _MAX_PICKUP_REACH_M

    @property
    def hip_clearance(self) -> float:
        return _HIP_CLEARANCE_M

    @property
    def max_depth(self) -> float:
        """Maximum rim centre depth from the physical lip, in metres."""
        return self.max_reach - self.hip_clearance

    def reach_at(self, depth: float) -> float:
        """Back the pelvis off for deeper items while keeping both wrists in range."""
        if not 0 <= depth <= self.max_depth + 1e-8:
            raise ValueError("No reaching stance clear of the support")
        return max(self.reach, depth + self.hip_clearance)

    def stance(self, goal: KeypointPoses) -> PlantedFeet:
        heading = float(
            Rotation.from_quat(goal.orientations[2], scalar_first=True).as_euler("xyz")[2]
        )
        forward = np.array([np.cos(heading), np.sin(heading)])
        center = goal.positions[2, :2] - self.heel_offset * forward
        return PlantedFeet(center, heading, self.stance_width)

    def reference(
        self, start: KeypointPoses, goal: KeypointPoses, duration: float
    ) -> FivePointTrajectory:
        base = WorldTrajectory(start, goal.positions, goal.orientations, duration)
        if duration < 2.6 or base.peak_linear_speed > 0.25 or base.peak_angular_speed > 1.0:
            raise ValueError("Pickup approach exceeds the bounded wrist and torso move")
        times = np.arange(round(duration * CONTROL_RATE) + 1) / CONTROL_RATE
        body = base.window(0, range(len(times)))
        pos = body.positions.copy()
        rot = body.orientations.copy()
        landing_stance = self.stance(goal)
        forward, left = landing_stance.forward, landing_stance.left
        ankles = start.positions[2:4]
        distance = landing_stance.approach_distance(ankles)
        # On a staggered approach, bring the trailing foot through first.
        # Near square, a grasp can choose which foot finishes the reach.
        stagger = (ankles[0, :2] - ankles[1, :2]) @ forward
        first = 2 if stagger <= 0 else 3
        if self.lead_foot is not None and abs(stagger) < 0.045:
            first = 2 if self.lead_foot == "right" else 3
        targets = landing_stance.targets
        # Never stretch a single swing to cover a long approach. A trailing
        # foot several centimetres behind the pelvis needs an extra pair.
        count = 4 if distance > 0.225 else 2
        step = 0.36 if count == 2 else 0.20
        begin = 0.155 if count == 2 else 0.09
        for index in range(count):
            foot = first if index % 2 == 0 else 5 - first
            side = -1 if foot == 2 else 1
            fraction = 1.0 if index >= count - 2 else (index + 1.5) / count
            xy = ankles[foot - 2, :2]
            landing = np.r_[xy + fraction * (targets[foot - 2] - xy), _ANKLE_HEIGHT_M]
            phase = (times / duration - begin - index * step) / step
            u = np.clip(phase, 0, 1)
            sway = -side * self.sway * (4 * u * (1 - u)) ** 3
            pos[:, :2, :2] += sway[:, None, None] * left
            pos[:, 4:6, :2] += 0.25 * sway[:, None, None] * left
            pos[:, :2, 2] += 0.009 * (4 * u * (1 - u))[:, None] ** 3
            swing = np.clip((phase - 0.22) / 0.68, 0, 1)
            height = (4 * swing * (1 - swing)) ** 3
            blend = minimum_jerk(swing)[:, None]
            pos[:, foot] += blend * (landing - pos[:, foot])
            pos[:, foot, 2] += self.height * height
            old = Rotation.from_quat(rot[:, foot], scalar_first=True)
            desired = landing_stance.orientation(side)
            change = Rotation.from_rotvec(blend * (old.inv() * desired).as_rotvec())
            rot[:, foot] = (old * change).as_quat(scalar_first=True)
        return FivePointTrajectory(pos, rot)


class SupportPreview(BaseModel):
    """Plan the horizontal weight transfer from alternating stance feet.

    A turn can start with two explicit landings, right then left.
    Values are x, y and yaw in metres and degrees in the apartment.
    The rest of the walk uses the same bounded approach route.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    initial_landings: tuple[tuple[FiniteFloat, FiniteFloat, FiniteFloat], ...] = Field(
        default=(), max_length=2
    )
    com_height: FiniteFloat = Field(default=0.76, ge=0.5, le=1.05)

    @field_validator("initial_landings")
    @classmethod
    def check_turn(
        cls, feet: tuple[tuple[float, float, float], ...]
    ) -> tuple[tuple[float, float, float], ...]:
        if not feet:
            return feet
        # The right ankle crosses into the aisle first. Both landings must
        # remain in the pickup turn and preserve a noncrossing stance.
        if len(feet) != 2 or any(
            not (-0.10 <= x <= 0.32 and 0.10 <= y <= 0.50 and 75 <= yaw <= 160)
            for x, y, yaw in feet
        ):
            raise ValueError("Provide right and left landing poses in the pickup turn")
        right, left = np.asarray(feet)
        yaw = np.deg2rad(0.5 * (right[2] + left[2]))
        delta = left[:2] - right[:2]
        width = delta @ [-np.sin(yaw), np.cos(yaw)]
        if width < 0.15 or np.linalg.norm(delta) > 0.38 or abs(right[2] - left[2]) > 45:
            raise ValueError("The opening landings must preserve a separated stance")
        return feet

    def center(
        self,
        phase: FloatArray,
        feet: FloatArray,
        double_support: float,
        smooth_s: float,
    ) -> FloatArray:
        """Offline constant-height inverted pendulum preview at the command rate.

        feet starts with the measured R,L positions, then has one landing
        per step. The centre of pressure moves during double support.
        Solve x - h/g * x'' = pressure on both axes with fixed endpoints.
        """
        count = len(feet) - 2
        knots = np.vstack((feet[:2].mean(0), feet[1:-1], feet[-2:].mean(0)))
        progress = phase + double_support / 2
        index = np.clip(np.floor(progress).astype(int), 0, count)
        weight = minimum_jerk((progress - index) / double_support)[:, None]
        pressure = knots[index] + weight * (knots[index + 1] - knots[index])
        n = len(phase)
        gain = self.com_height * CONTROL_RATE**2 / 9.81
        bands = np.full((3, n), -gain)
        bands[1] = 1.0 + 2.0 * gain
        bands[1, [0, -1]] = 1
        bands[0, 1] = bands[2, -2] = 0
        center = solve_banded((1, 1), bands, pressure)
        if smooth_s:
            center = gaussian_filter1d(center, smooth_s * CONTROL_RATE, axis=0, mode="nearest")
        # No initial/final velocity when handing off to or from a held target.
        taper = minimum_jerk(np.arange(n) / (0.6 * CONTROL_RATE))[:, None]
        center = knots[0] + taper * (center - knots[0])
        return np.asarray(knots[-1] + taper[::-1] * (center - knots[-1]), dtype=np.float64)


class ToteWalk(BaseModel):
    """Bounded gait and placement parameters for a small tote crossing.

    The foot and hand references share a phase clock. A larger anticipatory
    weight transfer is applied during the first two side steps. Only a
    fraction of the torso's lateral oscillation is passed on to the load.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    # One centreline pose at each touchdown, in metres and degrees. The
    # final two contacts are derived from the validated destination.
    approach: tuple[tuple[FiniteFloat, FiniteFloat, FiniteFloat], ...] = Field(
        default=_APPROACH, min_length=9, max_length=23
    )
    # The final stance belongs to this reference. A new counter location
    # changes the arrival, while the departure clears the same pickup edge.
    stance_xy_m: tuple[FiniteFloat, FiniteFloat] = (-0.91, 2.095)
    landing_reach_m: FiniteFloat = Field(default=0.465, ge=0.435, le=0.50)
    departure_steps: int = Field(default=2, ge=2)
    step_seconds: FiniteFloat = Field(default=0.50, ge=0.42, le=0.60)
    # Temporal standard deviation of a symmetric filter on the planned
    # centreline, heading and weight transfer. Zero replays the original plan.
    smoothing_seconds: FiniteFloat = Field(default=0, ge=0, le=0.16)
    preview: SupportPreview | None = None
    departure_swing_height: FiniteFloat = Field(default=0.145, ge=0.08, le=0.15)
    swing_height: FiniteFloat = Field(default=0.11, ge=0.08, le=0.15)
    double_support: FiniteFloat = Field(default=0.08, ge=0.06, le=0.22)
    # The support preview replaces this fixed sinusoidal sway. The wrists
    # follow a fraction of the offset from the same route in either case.
    sway: FiniteFloat = Field(default=0.025, ge=0.01, le=0.05)
    hand_sway_fraction: FiniteFloat = Field(default=0.55, ge=0, le=1)
    counter_rise: FiniteFloat = Field(default=0.14, ge=0.10, le=0.18)
    hover_clearance: FiniteFloat = Field(default=0.055, ge=0.035, le=0.10)
    torso_advance: FiniteFloat = Field(default=0.03, ge=0, le=0.07)
    torso_yaw_gain: FiniteFloat = Field(default=0, ge=0, le=1)
    torso_position_gain: FiniteFloat = Field(default=0, ge=0, le=1)
    # Predicted object drift (task-frame dx, dy) per metre of vertical descent.
    # None preserves the original straight down reference.
    descent_drift_per_m: tuple[FiniteFloat, FiniteFloat] | None = None

    descent_seconds: FiniteFloat = Field(default=2.0, ge=1.5, le=5.0)

    # Relieve the commanded downward pressure at touchdown, in metres.
    # This applies to the hands only. Release still requires measured support.
    touchdown_relief: FiniteFloat = Field(default=0, ge=0, le=0.03)

    # Task-frame wrist displacement in metres during the gripper opening
    # interval. Zero keeps the original fixed-hand release. The subsequent
    # retraction still ends 15 cm above the placed grasp.
    release_offset: tuple[FiniteFloat, FiniteFloat, FiniteFloat] = (0, 0, 0)

    @field_validator("release_offset")
    @classmethod
    def bounded_release(cls, value: tuple[float, float, float]) -> tuple[float, float, float]:
        if not 0 <= value[2] <= 0.09 or np.linalg.norm(value[:2]) > value[2] / 2:
            raise ValueError("Withdraw up to 9 cm while opening, with at most half that sideways")
        return value

    @field_validator("descent_drift_per_m")
    @classmethod
    def bounded_drift(cls, value: tuple[float, float] | None) -> tuple[float, float] | None:
        if value is not None and np.linalg.norm(value) > 1:
            raise ValueError("Predicted lateral drift cannot exceed the vertical travel")
        return value

    def descent_correction(self, error: FloatArray) -> FloatArray:
        """Aim the whole grasp at the predicted touchdown, using the last hover measurement.

        Error is destination minus observed tote in world metres. Do not extrapolate
        outside the qualified hover gate. Compensation never changes the goal.
        """
        if self.descent_drift_per_m is None:
            return np.zeros(2)
        drop = -error[2]
        if not (0 < drop <= self.hover_clearance + 0.025) or not np.isfinite(error).all():
            raise ValueError("Descent requires a measured hover above the counter")
        correction: FloatArray = error[:2] - drop * np.asarray(self.descent_drift_per_m)
        if np.linalg.norm(correction) > 0.08:
            raise ValueError("Predicted touchdown correction exceeds 8 cm")
        return correction

    @model_validator(mode="after")
    def check_approach(self) -> Self:
        # This family approaches from the table in the declared aisle.
        # It always starts and finishes with a right-foot swing.
        path = np.array([(0.0, 0.10, 180.0), *self.approach, (*self.stance_xy_m, 90.0)])
        delta = np.diff(path, axis=0)
        if (
            len(self.approach) % 2 == 0
            or self.departure_steps >= len(self.approach)
            or np.any(delta[:, 1] <= 0)
            or np.any(np.linalg.norm(delta[:, :2], axis=1) > 0.30)
            or np.any(np.abs(delta[:, 2]) > 30)
            or np.any(path[:, 0] < -1.10)
            or np.any(path[:, 0] > 0.25)
            or np.any(path[:, 2] < 65)
            or np.any(path[:, 2] > 195)
        ):
            raise ValueError("Invalid stance order, turn or step length for the crossing")
        return self

    @property
    def duration(self) -> float:
        seconds = _PREPARE_S + (len(self.approach) + 2) * self.step_seconds + _SETTLE_S
        return round(seconds * CONTROL_RATE) / CONTROL_RATE

    def stance_at(self, landing: FloatArray) -> FloatArray:
        """Stance at the -Y edge, measured back from the requested object centre."""
        return np.array([landing[0], landing[1] - self.landing_reach_m])

    def route(self, goal_xy: FloatArray) -> FloatArray:
        """Retarget the loaded turn without stretching the table departure.

        Blend the change in destination into the centreline after clearing
        the source. Keep zero endpoint speed and revalidate each stride.
        """
        if goal_xy.shape != (2,) or not np.isfinite(goal_xy).all():
            raise ValueError("Expected a finite landing stance")
        shift = goal_xy - self.stance_xy_m
        if np.linalg.norm(shift) > 0.45:
            raise ValueError("Landing beyond the evaluated loaded turn")
        route = np.array(self.approach)
        arrival = route[self.departure_steps - 1 :, :2]
        arrival += minimum_jerk(np.linspace(0, 1, len(arrival)))[:, None] * shift
        delta = np.diff(np.vstack((route[:, :2], goal_xy)), axis=0)
        if np.any(delta[:, 1] <= 0) or np.any(np.linalg.norm(delta, axis=1) > 0.30):
            raise ValueError("Survey would reverse or overextend a loaded stride")
        return route

    def reference(self, start: KeypointPoses, goal_xy: FloatArray) -> FivePointTrajectory:
        """Start from measured feet and last issued wrists/torso in native order.

        The measured stance is necessary after the pickup. The masked ankles
        in the previous three-point command can still be at the spawn pose.
        """
        pos, quat = keypoint_arrays(start.positions, start.orientations, (6,), "walk start")
        attitude = Rotation.from_quat(quat, scalar_first=True)
        heading = float(attitude[1].as_euler("xyz")[2] % (2 * np.pi))
        centre = pos[2:4, :2].mean(axis=0)
        if (
            goal_xy.shape != (2,)
            or np.linalg.norm(centre - [0.0, 0.10]) > 0.10
            or np.max(np.abs(pos[2:4, 2] - _ANKLE_HEIGHT_M)) > 0.02
            or abs(heading - np.pi) > 0.2
        ):
            raise ValueError("Walk requires the apartment pickup stance and right counter")
        route = np.array(
            [(*centre, np.rad2deg(heading)), *self.route(goal_xy), (*goal_xy, 91), (*goal_xy, 90)]
        )
        return _carry_reference(
            start,
            route,
            self,
            heading=heading,
            lift_m=0.065,
            arrival_rise_m=self.counter_rise,
            preview=self.preview,
        )


MAX_ARRIVAL_RISE_M = 0.08


class OpposingTables(BaseModel):
    """Retreat, pivot through a half turn and approach the opposite worktop.

    The caller provides a landing stance in the same frame as the measured
    ankles. Heading follows the source normal, independent of world axes.
    A positive lateral offset is to the left of the starting stance. The
    initial and final double support belong to the same phase clock.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    steps: int = Field(default=18, ge=12, le=28)
    straight_steps: int = Field(default=2, ge=0, le=5)
    lateral_m: FiniteFloat = Field(default=0, ge=-0.3, le=0.3)
    turn_first: FiniteFloat = Field(default=0, ge=0, le=0.7)
    preview_height_m: FiniteFloat | None = Field(default=None, ge=0.5, le=1.05)
    step_seconds: FiniteFloat = Field(default=0.52, ge=0.42, le=0.65)
    smoothing_seconds: FiniteFloat = Field(default=0.075, ge=0, le=0.16)
    departure_swing_height: FiniteFloat = Field(default=0.108, ge=0.06, le=0.15)
    swing_height: FiniteFloat = Field(default=0.09, ge=0.06, le=0.15)
    double_support: FiniteFloat = Field(default=0.14, ge=0.06, le=0.25)
    sway: FiniteFloat = Field(default=0.025, ge=0.01, le=0.075)
    sway_lead: FiniteFloat = Field(default=0, ge=-0.2, le=0.25)
    stance_width_m: FiniteFloat = Field(default=0.205, ge=0.17, le=0.27)
    hand_sway_fraction: FiniteFloat = Field(default=0.28, ge=0, le=1)
    lift_m: FiniteFloat = Field(default=0.01, ge=-0.03, le=0.08)
    arrival_rise_m: FiniteFloat = Field(default=0, ge=-0.04, le=MAX_ARRIVAL_RISE_M)
    carry_inset_m: FiniteFloat = Field(default=0, ge=0, le=0.09)
    lean_back_rad: FiniteFloat = Field(default=0, ge=0, le=0.15)

    @model_validator(mode="after")
    def check_turning_steps(self) -> Self:
        if self.steps - 1 - 2 * self.straight_steps < 9:
            raise ValueError("Too few steps for the half turn")
        return self

    @property
    def walking_seconds(self) -> float:
        """End of the final step, before the double-support hold."""
        return _PREPARE_S + self.steps * self.step_seconds

    @property
    def duration(self) -> float:
        seconds = self.walking_seconds + _SETTLE_S
        return round(seconds * CONTROL_RATE) / CONTROL_RATE

    def reference(self, start: KeypointPoses, goal_xy: FloatArray) -> FivePointTrajectory:
        """Turn clockwise starting with a right step and close the final stance."""
        pos, quat = keypoint_arrays(start.positions, start.orientations, (6,), "walk start")
        heading = float(Rotation.from_quat(quat[1], scalar_first=True).as_euler("xyz")[2])
        centre = pos[2:4, :2].mean(axis=0)
        forward = np.array([np.cos(heading), np.sin(heading)])
        left = np.array([-forward[1], forward[0]])
        n = self.steps - 1
        turning = n - 2 * self.straight_steps
        if (
            goal_xy.shape != (2,)
            or not np.isfinite(goal_xy).all()
            or np.max(np.abs(pos[2:4, 2] - _ANKLE_HEIGHT_M)) > 0.02
            or (pos[3, :2] - pos[2, :2]) @ left < 0.115
            or not 0.45 <= (centre - goal_xy) @ forward <= 1.6
            or abs((centre - goal_xy) @ left) > 0.50
            or turning < 9
        ):
            raise ValueError("Check both feet and the opposite landing stance before turning")
        index = np.minimum(np.arange(self.steps + 1), n)
        fraction = index / n
        travel = (1 - self.turn_first) * fraction + self.turn_first * fraction**3
        xy = centre + travel[:, None] * (goal_xy - centre)
        xy += (self.lateral_m * np.sin(np.pi * fraction) ** 2)[:, None] * left
        yaw = np.degrees(heading) - 180 * np.clip((index - self.straight_steps) / turning, 0, 1)
        route = np.column_stack((xy, yaw))
        if np.max(np.linalg.norm(np.diff(xy, axis=0), axis=1)) > 0.18:
            raise ValueError("Increase the step count for the distance between worktops")
        walk = _carry_reference(
            start,
            route,
            self,
            heading=heading,
            lift_m=self.lift_m,
            arrival_rise_m=self.arrival_rise_m,
            preview=SupportPreview(com_height=self.preview_height_m)
            if self.preview_height_m
            else None,
        )
        if not (self.carry_inset_m or self.lean_back_rad):
            return walk
        # Bring the rigid load toward the chest while turning. Ease back
        # out to the supplied terminal reference for closed-loop set-down.
        positions = walk.positions.copy()
        turns = walk.orientations.copy()
        torso = Rotation.from_quat(turns[:, 1], scalar_first=True)
        yaw = torso.as_euler("xyz")[:, 2]
        direction = np.column_stack([np.cos(yaw), np.sin(yaw)])
        t = np.arange(len(positions)) / CONTROL_RATE
        blend = minimum_jerk(t / 1.2) * minimum_jerk((walk.duration - t) / 1.1)
        positions[:, 4:6, :2] -= self.carry_inset_m * blend[:, None, None] * direction[:, None]
        if self.lean_back_rad:
            tilt = Rotation.from_euler("y", -self.lean_back_rad * blend[:, None])
            for i in (0, 1):
                attitude = Rotation.from_quat(turns[:, i], scalar_first=True)
                turns[:, i] = (attitude * tilt).as_quat(scalar_first=True)
        return FivePointTrajectory(positions, turns)


def _carry_reference(
    start: KeypointPoses,
    route: FloatArray,
    gait: ToteWalk | OpposingTables,
    *,
    heading: float,
    lift_m: float,
    arrival_rise_m: float,
    preview: SupportPreview | None = None,
) -> FivePointTrajectory:
    """Track one route with the torso, two wrists and alternating planted feet."""
    pos, quat = start.positions, start.orientations
    attitude = Rotation.from_quat(quat, scalar_first=True)
    centre = route[0, :2]
    steps = len(route) - 1
    route = route.copy()
    route[:, 2] = np.deg2rad(route[:, 2])
    path = PchipInterpolator(np.arange(steps + 1), route)
    time = np.arange(round(gait.duration * CONTROL_RATE) + 1) / CONTROL_RATE
    phase_clock = (time - _PREPARE_S) / gait.step_seconds
    phase = np.clip(phase_clock, 0, steps)
    poses = np.repeat(pos[None], len(time), axis=0)
    rotations = np.repeat(quat[None], len(time), axis=0)

    width = gait.stance_width_m if isinstance(gait, OpposingTables) else _STANCE_WIDTH_M
    contacts = [pos[2, :2], pos[3, :2]]
    for i in range(steps):
        foot = 2 + i % 2  # right, then left
        side = -1 if foot == 2 else 1
        lead = 0.25 if i < 2 else 0.5
        x, y, yaw = path(min(i + 1 + lead, steps))
        landing = np.array(
            [
                x - np.sin(yaw) * side * width / 2,
                y + np.cos(yaw) * side * width / 2,
                _ANKLE_HEIGHT_M,
            ]
        )
        heading_at_contact = yaw + side * np.deg2rad(6)
        if preview and i < len(preview.initial_landings):
            x, y, degrees = preview.initial_landings[i]
            landing = np.array([x, y, _ANKLE_HEIGHT_M])
            heading_at_contact = np.deg2rad(degrees)
        if (preview or isinstance(gait, OpposingTables)) and np.linalg.norm(
            landing[:2] - contacts[-2]
        ) > 0.60:
            raise ValueError("A planned ankle transfer exceeds the aisle stride bound")
        contacts.append(landing[:2])
        toe_out = Rotation.from_euler("z", heading_at_contact)
        swing = np.clip((phase - i - gait.double_support / 2) / (1 - gait.double_support), 0, 1)
        alpha = minimum_jerk(swing)[:, None]
        poses[:, foot] += alpha * (landing - poses[:, foot])
        height = gait.departure_swing_height if i < 2 else gait.swing_height
        # A cubic zero at each end gives zero height, velocity and
        # acceleration at both contacts. No filtering across stance.
        arc = (
            (4 * swing * (1 - swing)) ** 3 if gait.smoothing_seconds else np.sin(np.pi * swing) ** 2
        )
        poses[:, foot, 2] += height * arc
        old = Rotation.from_quat(rotations[:, foot], scalar_first=True)
        delta = Rotation.from_rotvec(alpha * (old.inv() * toe_out).as_rotvec())
        rotations[:, foot] = (old * delta).as_quat(scalar_first=True)

    root = path(phase)
    departure = 1 - minimum_jerk((phase - 1) / 2)
    lead = gait.sway_lead if isinstance(gait, OpposingTables) else 0.0
    weight_phase = np.clip(phase_clock + 0.16 * departure + lead, 0, steps)
    sway = (gait.sway + 0.024 * departure) * np.sin(np.pi * weight_phase)
    lateral = np.column_stack((-np.sin(root[:, 2]), np.cos(root[:, 2]))) * sway[:, None]
    rise = minimum_jerk(time / _PREPARE_S)
    bob = _TORSO_RISE_M * (rise + np.sin(np.pi * phase) ** 2)
    if gait.smoothing_seconds:
        # Offline and zero-phase. Smooth the shared rigid transform,
        # never each wrist or a stream of delayed actuator commands.
        # The constant leads at both ends are longer than the kernel.
        path_samples = np.column_stack((root, lateral, bob - _TORSO_RISE_M * rise))
        smooth = gaussian_filter1d(
            path_samples, gait.smoothing_seconds * CONTROL_RATE, axis=0, mode="nearest"
        )
        root, lateral, bob = smooth[:, :3], smooth[:, 3:5], smooth[:, 5] + _TORSO_RISE_M * rise
    if preview:
        lateral = (
            preview.center(
                phase_clock, np.array(contacts), gait.double_support, gait.smoothing_seconds
            )
            - root[:, :2]
        )
    root[:, :2] += lateral
    turn = Rotation.from_euler("z", root[:, 2:3] - heading)
    shift = np.column_stack((root[:, :2] - centre, bob))
    pivot = pos[1]
    if isinstance(gait, OpposingTables):
        # The source torso may be several centimetres off the ankle midpoint
        # after a sidestep. Carry the grip as a rigid pair and converge on the
        # destination stance instead of repeating that lean at the far bench.
        blend = minimum_jerk((phase - (steps - 8)) / 4)
        shift[:, :2] -= blend[:, None] * (pivot[:2] - centre)
    for body in (0, 1, 4, 5):
        poses[:, body] = pivot + shift + turn.apply(pos[body] - pivot)
        rotations[:, body] = (turn * attitude[body]).as_quat(scalar_first=True)
    # Clear the table, then raise the load before its leading edge reaches
    # the counter. Both wrists undergo exactly the same world transform.
    poses[:, 4:6, :2] -= (1 - gait.hand_sway_fraction) * lateral[:, None, :]
    lift = (lift_m - _TORSO_RISE_M) * rise + arrival_rise_m * minimum_jerk(
        (phase - (steps - 8)) / 4
    )
    poses[:, 4:6, 2] += lift[:, None]
    return FivePointTrajectory(poses, rotations)
