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

"""Feedback walk between the two surveyed edges in the apartment.

This binding knows the clear turning bay in the kitchen. The G1 task still
owns the velocity limits, footholds, grippers, feedback age and stop path.
A walk can request alignment or report arrival. It never picks or releases.
"""

from dataclasses import dataclass
from enum import StrEnum
from math import atan2, cos, hypot, pi, sin

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_workspace import (
    AISLE_TURN_Y,
    COUNTER,
    TABLE,
    Measurement,
    Station,
)
from dimos.robot.unitree.g1.motion_reference import FloatArray


class WalkPhase(StrEnum):
    ALIGNED = "in_reach"
    BACK = "back_away"
    STOP = "clear_edge"
    TURN = "turn"
    FACE = "face_destination"
    WALK = "walk"
    ARRIVE = "settle"


@dataclass
class AisleWalk:
    """Track a bound destination. All geometry is in the apartment frame."""

    goal: Station
    started: float
    phase: WalkPhase = WalkPhase.BACK
    since: float = 0.0
    stable_since: float | None = None
    braking_time: float = 0.0
    shift_lane: bool = False

    def blocked(self, sample: Measurement, root: FloatArray) -> str | None:
        """Both edges and the turning bay must stay clear throughout the walk."""
        x, y = root[:2]
        gx = self.goal.root[0]
        if not (
            -1.64 < x < -0.98 and -1.64 < gx < -0.98 and 0.47 < y < 2.10 and abs(gx - x) < 0.27
        ):
            return "Outside the surveyed lane between the tins and counter"
        if sample.neighbors is None:
            return "Waiting for surrounding objects"
        for item in sample.neighbors:
            px, py, _ = item.position
            radius = item.radius_m
            if (
                TABLE.y[1] + 0.09 - radius < py < COUNTER.y[0] - 0.09 + radius
                and min(x, gx) - 0.35 - radius < px < max(x, gx) + 0.35 + radius
            ):
                return f"Clear {item.name.replace('_', ' ')} from the aisle"
        return None

    def departure(self, sample: Measurement, root: FloatArray, quat: FloatArray) -> str | None:
        y = root[1]
        if not (0.50 <= y <= 0.89 if self.goal.counter else 1.63 <= y <= 2.06):
            return "Start at the opposite edge of the aisle"
        if abs(self.goal.turn(quat)) < pi - 0.22:
            return "Face the current worktop before backing away"
        return self.blocked(sample, root)

    def advance(
        self,
        now: float,
        reference: GlobalReference,
        sample: Measurement,
        position: FloatArray,
        orientation: FloatArray,
    ) -> FloatArray | None:
        """One body-frame request, zero while settling, None when ready to verify."""
        if now - self.started > 42:
            raise ValueError(f"Walk timed out during {self.phase.value.replace('_', ' ')}")
        frame = sample.frame
        root = frame.rotation.apply(position) + frame.origin
        pose = frame.rotation * Rotation.from_quat(orientation, scalar_first=True)
        if abs(root[2] - self.goal.root[2]) > 0.11 or pose.as_matrix()[2, 2] < 0.92:
            raise ValueError("Lost upright stance in the aisle")
        if issue := self.blocked(sample, root):
            raise ValueError(issue)
        p = frame.rotation.apply(reference.position) + frame.origin
        matrix = (frame.rotation * reference.rotation).as_matrix()
        heading = atan2(matrix[1, 0], matrix[0, 0])
        delta = self.goal.heading - heading
        turn = atan2(sin(delta), cos(delta))
        measured = self.goal.turn(pose.as_quat(scalar_first=True))
        if hypot(p[0] - root[0], p[1] - root[1]) > 0.17 or cos(measured - turn) < cos(0.39):
            raise ValueError("Robot fell behind the walking reference")
        sign = 1 if self.goal.counter else -1
        speed = 0.14 if self.goal.counter else 0.20
        rate = 0.25
        elapsed = now - self.since
        if self.phase is WalkPhase.BACK:
            remaining = sign * (AISLE_TURN_Y - p[1])
            if remaining > speed * 0.01:
                if self.goal.counter:
                    # Ease out over the last loaded backstep. Leave enough
                    # speed to cross the stop band between samples.
                    speed = min(speed, max(0.050, remaining / 0.72))
                return np.array([-speed, 0.0, 0.0])
            self.phase = WalkPhase.STOP
        elif self.phase is WalkPhase.STOP:
            if elapsed < 0.34 or abs(root[1] - AISLE_TURN_Y) > 0.09:
                return np.zeros(3)
            self.phase = WalkPhase.TURN
        elif self.phase is WalkPhase.TURN:
            if abs(root[1] - AISLE_TURN_Y) > 0.20:
                raise ValueError("Left the turning bay")
            # Always through the reviewed side of the bay, even across +/- pi.
            if turn < -0.10 or turn > 0.02 * rate:
                return np.array([0.0, 0.0, rate])
            self.phase = WalkPhase.FACE
        elif self.phase is WalkPhase.FACE:
            if elapsed < 0.40 or abs(measured) > 0.15:
                return np.zeros(3)
            self.phase = WalkPhase.WALK
        elif self.phase is WalkPhase.WALK:
            remaining = sign * (self.goal.root[1] - p[1])
            if remaining > speed * 0.01:
                if self.braking_time:
                    # Ease out of the stride before the last weight transfer.
                    # Keep a finite crawl to reach the goal and stop there.
                    speed = min(speed, max(0.037, remaining / self.braking_time))
                side = 0.0
                if self.goal.counter and self.shift_lane:
                    # Spread the change over the approach, including braking.
                    # Facing north, body left points towards decreasing x.
                    error = p[0] - self.goal.root[0]
                    side = float(np.clip(error * speed / max(0.03, remaining), -0.023, 0.023))
                elif not self.goal.counter:
                    side = float(np.clip(self.goal.root[0] - p[0], -0.033, 0.033))
                return np.array([speed, side, 0.0])
            self.phase = WalkPhase.ARRIVE
        elif self.phase is WalkPhase.ARRIVE:
            if elapsed >= (0.50 if self.goal.counter else 1.6):
                return None
            return np.zeros(3)
        self.since = now
        return np.zeros(3)
