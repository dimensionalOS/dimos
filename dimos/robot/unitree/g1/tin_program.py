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

"""Single-hand reference programs for upright cylinders at the long kitchen edge."""

from dataclasses import dataclass, replace
from math import hypot
from typing import Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE, Measurement, Station
from dimos.robot.unitree.g1.manipulation import (
    ObjectObservation,
    PoseProgram,
    PoseStage,
    ReferenceUpdate,
)

EDGE = Station(np.array([-1.30, 0.714, 0.77]), -np.pi / 2)
AWAY = Station(EDGE.root + np.array([0.0, 0.32, 0.0]), EDGE.heading)
DIAMETER = 0.067
HEIGHT = 0.112
MIN_SLIDE = 0.055
PAD = (0.163, 0.0, 0.0)
# At rest the tracker stops 2–5 cm short of the torso reference. Centre
# the achieved stance in the measured wrist-entry band (0.698–0.753 m).
APPROACH = replace(EDGE, root=EDGE.root - [0.0, 0.012, 0.0])


@dataclass(frozen=True)
class Tin:
    name: str
    label: str
    hand: Literal[0, 1]  # left, right wrist order
    x: float

    @property
    def direction(self) -> int:
        return 1 if self.hand == 0 else -1

    def apart(self, measurement: Measurement) -> bool:
        x, y, _ = measurement.observation.object_position
        return self.direction * (x - self.x) >= MIN_SLIDE and abs(y - 0.17) <= 0.05

    def in_strip(self, measurement: Measurement) -> bool:
        # A partial stroke can leave the tin outside its home position.
        # A new operator request still needs the entire swept volume clear.
        x, y, _ = measurement.observation.object_position
        return -0.015 <= self.direction * (x - self.x) < MIN_SLIDE and abs(y - 0.17) <= 0.019

    def blocked(self, measurement: Measurement) -> str | None:
        x, y, _ = measurement.observation.object_position
        if not self.in_strip(measurement):
            return "Outside the starting strip. Choose another tin"
        if measurement.neighbors is None:
            return "Waiting for all movable objects"
        # Include the entry gap between the tins, the slide, and the low part
        # of the hand. A body within this swept volume blocks the whole move.
        for other in measurement.neighbors:
            ox, oy, oz = other.position
            along = self.direction * (ox - x)
            gap = hypot(
                max(0.0, -0.088 - along, along - 0.205),
                max(0.0, y - 0.08 - oy, oy - y - 0.20),
                max(0.0, 0.70 - oz, oz - 1.10),
            )
            if gap <= other.radius_m:
                return f"Path blocked by {other.name.replace('_', ' ')}"
        return None

    def slide(self, neutral: KeypointPoses, position: tuple[float, float, float]) -> PoseProgram:
        # Fixed table frame for both choices. Reusing the measured leaning
        # posture after the first push accumulates centimetres of hand drift.
        rotation = Rotation.from_euler("z", EDGE.heading)
        indices = [4, 5, 1]
        poses = rotation.apply(neutral.positions[indices]) + EDGE.root + [0.0, 0.02, 0.0]
        quats = (
            rotation * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)
        ).as_quat(scalar_first=True)
        rest = KeypointPoses(poses.copy(), quats.copy())
        # The measured stance settles closer to the table than the torso
        # target after leaning over it. Withdraw before the next selection.
        rest.positions[:, 1] += 0.02
        stages: list[PoseStage] = []

        def add(name: str, duration: float) -> None:
            stages.append(PoseStage(name, KeypointPoses(poses.copy(), quats.copy()), duration, 0))

        hand = self.hand
        other = 1 - hand
        poses[other, 2] = 0.94
        poses[other, 1] += 0.019
        poses[hand, 2] = 1.06
        poses[hand, 1] += 0.006
        add("raise", 3.0)
        # Target a closed Dex pad 16.3 cm forward of the wrist link. Bias
        # entry toward the chosen tin to clear its neighbour. Push below its
        # centre of mass to avoid pitching it over.
        wrist = Rotation.from_euler("ZY", [-90, 38], degrees=True)
        quats[hand] = wrist.as_quat(scalar_first=True)
        gap = 0.075 if hand == 0 else 0.083
        pad = np.asarray(position) + np.array([-self.direction * gap, -0.021, -0.038])
        poses[hand] = pad - wrist.apply(PAD)
        poses[hand, 2] += 0.155
        poses[2, 1] -= 0.162
        poses[other, 1] -= 0.10
        quats[2] = Rotation.from_euler("ZY", [-90, 6], degrees=True).as_quat(scalar_first=True)
        add("reach", 4.0)
        poses[hand, 2] -= 0.155
        add("lower", 1.9)
        poses[hand, 0] += self.direction * 0.171
        poses[hand, 2] -= 0.018
        poses[[other, 2], 0] += self.direction * 0.06
        add("slide", 2.5)
        poses[hand, 0] -= self.direction * 0.083
        add("unload", 1.0)
        poses[hand, 2] += 0.155
        add("retract", 1.75)
        stages.append(PoseStage("return", stages[0].target, 3.8, 0))
        stages.append(PoseStage("align", rest, 3.0, 1))
        return _Slide(tuple(stages), hand)


class _Slide(PoseProgram):
    """Correct tool depth once, in the gap before the lateral stroke."""

    def __init__(self, stages: tuple[PoseStage, ...], hand: int) -> None:
        super().__init__(stages, settle_seconds=0.38)
        self.hand = hand
        self.depth_offset = 0.0

    def _align(
        self, now: float, wrists: KeypointPoses, observation: ObjectObservation | None
    ) -> ReferenceUpdate | None:
        if observation is None or not 0 <= now - observation.time <= MAX_AGE:
            raise ValueError("Slide requires a fresh tin position")
        rot = Rotation.from_quat(wrists.orientations[self.hand], scalar_first=True)
        pad = wrists.positions[self.hand] + rot.apply(PAD)
        # +Y points toward the operator. Approaching too deep can catch
        # the palm. A shallow stroke can pass in front of the cylinder.
        error = float(pad[1] - observation.object_position[1])
        if not np.isfinite(error) or abs(error) > 0.05:
            raise ValueError("Finger outside the slide corridor")
        if abs(error) <= 0.016:
            return None
        if observation.robot_force is None or observation.robot_force > 0.2:
            raise ValueError("Cannot adjust depth after contact")
        # Aim just short of the centre line. The measured pad rises as
        # the arm extends. Lower it during extension, then ease out the
        # height correction through the slide. Geometry-specific to Dex1.
        self.depth_offset = float(np.clip(0.009 - error, -0.019, 0.030))
        pose = self.stages[self.index].target
        pos = pose.positions.copy()
        pos[self.hand, 1] += self.depth_offset
        pos[self.hand, 2] += 0.75 * min(self.depth_offset, 0.0)
        duration = 0.65
        self.reference_end = now + duration
        return ReferenceUpdate(KeypointPoses(pos, pose.orientations), duration, correction=True)

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        if (
            self.phase == "lower"
            and now >= self.reference_end + self.settle_seconds
            and not self.depth_offset
        ):
            self._check_tick(now, observed_wrists)
            correction = self._align(now, observed_wrists, observation)
            if correction is not None:
                return correction
        update = super().step(now, observed_wrists, settled=settled, observation=observation)
        if (
            update is None
            or not self.depth_offset
            or self.phase not in ("slide", "unload", "retract")
        ):
            return update
        pos = update.target.positions.copy()
        pos[self.hand, 1] += self.depth_offset
        if self.phase == "slide":
            pos[self.hand, 2] += 0.28 * min(self.depth_offset, 0.0)
        return replace(update, target=KeypointPoses(pos, update.target.orientations))


# Facing south, apartment +X is the operator's left.
RIGHT = Tin("tin_1", "Right tin", 1, -1.39)
LEFT = Tin("tin_2", "Left tin", 0, -1.21)
TINS = {tin.name: tin for tin in (RIGHT, LEFT)}
