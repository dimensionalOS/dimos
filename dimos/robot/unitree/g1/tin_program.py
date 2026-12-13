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

"""Object-relative cylinder pickups and the sorting table slide program."""

from dataclasses import dataclass, replace
from math import hypot
from typing import Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.manipulation.grasping.cylinder import cylinder_grasp
from dimos.robot.unitree.g1.kitchen_workspace import (
    AISLE_TURN_Y,
    COUNTER,
    MAX_AGE,
    TABLE,
    Measurement,
    Station,
)
from dimos.robot.unitree.g1.manipulation import (
    ObjectObservation,
    PoseProgram,
    PoseStage,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.tote_walk import PickupSteps, PlantedFeet

EDGE = Station(np.array([-1.30, 0.714, 0.77]), -np.pi / 2)
AWAY = Station(EDGE.root + np.array([0.0, 0.32, 0.0]), EDGE.heading)
DIAMETER = 0.067
HEIGHT = 0.112
OPENING = 0.091
JAW_MARGIN = (OPENING - DIAMETER) / 2
MIN_SLIDE = 0.055
PAD = (0.163, 0.0, 0.0)
PINCH = (0.158, 0.0, 0.0)
# Nominal centre of a supported cylinder in the loaded wrist frame.
CARRY_PIVOT = (0.180, 0.0, -0.015)
# Stop short of the rim, then measure the final open-jaw approach.
RIM_CLEARANCE = 0.036
PLACEMENT_TOLERANCE = 0.025
# At rest the tracker stops 2–5 cm short of the torso reference. Centre
# the achieved stance in the measured wrist-entry band (0.698–0.753 m).
APPROACH = replace(EDGE, root=EDGE.root - [0.0, 0.012, 0.0])


def _pinch_depth(rotation: Rotation, x: float, z: float) -> float:
    """Distance from wrist to the upright can's axis in the finger plane."""
    axis = rotation.inv().apply([0.0, 0.0, 1.0])
    if axis[2] < 0.4:
        raise ValueError("Wrist too steep for the upright pinch")
    return float(x - z * axis[0] / axis[2])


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
        if not self.in_strip(measurement):
            return "Outside the starting strip. Choose another tin"
        return self.sweep_reason(measurement, measurement.observation.object_position)

    def sweep_reason(
        self, measurement: Measurement, start: tuple[float, float, float]
    ) -> str | None:
        x, y, _ = start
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

    def _entry(
        self, neutral: KeypointPoses, station: Station = EDGE
    ) -> tuple[KeypointPoses, KeypointPoses]:
        # Return to the same stance on each stroke. Starting the next
        # reach from the leaning posture accumulates centimetres of drift.
        rotation = Rotation.from_euler("z", station.heading)
        indices = [4, 5, 1]
        poses = (
            rotation.apply(neutral.positions[indices]) + station.root - rotation.apply([0.02, 0, 0])
        )
        quats = (
            rotation * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)
        ).as_quat(scalar_first=True)
        rest = KeypointPoses(poses - rotation.apply([0.02, 0, 0]), quats.copy())
        other = 1 - self.hand
        poses[other, 2] = 1.10 if station.counter else 0.94
        poses[other] -= rotation.apply([0.019, 0, 0])
        poses[self.hand, 2] = 1.20 if station.counter else 1.06
        poses[self.hand] -= rotation.apply([0.006, 0, 0])
        return KeypointPoses(poses, quats), rest

    @property
    def held(self) -> str:
        return f"holding_{self.name}"

    @property
    def destinations(self) -> dict[str, str]:
        return {"outward": f"{self.name}_out", "original_spot": f"{self.name}_home"}

    def placements(self, position: tuple[float, float, float]) -> dict[str, FloatArray]:
        side = np.asarray(position) + np.array([self.direction * 0.080, 0, 0])
        targets = self.destinations
        return {targets["outward"]: side, targets["original_spot"]: np.asarray(position)}

    def landing_offset(self, z: float, *, sideways: bool = False) -> FloatArray:
        """Expected displacement along the counter normal during descent.

        The measured arm arc depends on the loaded wrist. Account for it
        both when offering a patch and when centring above that same point.
        The flat right-hand grasp follows a different arc.
        """
        forward = 0.0
        if z > COUNTER.height:
            if self.hand == LEFT.hand:
                forward = 0.040
            elif not sideways:
                forward = 0.024
        return np.array([0.0, forward])

    def transfer(
        self,
        neutral: KeypointPoses,
        position: tuple[float, float, float],
        grasp: "TinGrasp | None" = None,
    ) -> "TinTransfer":
        """Build the whole reach relative to the selected support and object."""
        grasp = grasp or TinGrasp(self, EDGE, False, 0.0)
        station = grasp.station
        raised, rest = self._entry(neutral, station)
        poses, quats = raised.positions.copy(), raised.orientations.copy()
        hand, other = self.hand, 1 - self.hand
        stages = [PoseStage("raise", raised, 4.5 if station.counter or grasp.sideways else 3.0, 1)]

        def add(phase: str, duration: float, opened: bool) -> None:
            stages.append(
                PoseStage(phase, KeypointPoses(poses.copy(), quats.copy()), duration, float(opened))
            )

        # The fingertips span 91 mm open around the 67 mm can. Approach
        # along the top with the lateral finger axis across the cylinder.
        # These are measured reference offsets for the asymmetric tracker
        # response of each arm. The physical alignment is checked below.
        facing = Rotation.from_euler("z", station.heading)
        lean = 0.19 if hand else 0.162
        pitch = 54.0
        offset = (0.016, 0.016, 0.050) if hand else (0.031, -0.019, 0.015)
        approach = (-0.005, 0.005, 0.124) if hand else (0.001, -0.026, 0.119)
        lift = 0.089
        if station.counter:
            # At shoulder height approach at a shallower angle to keep the
            # palm off the rim. Finish the step before lowering the jaws.
            lean = 0.19
            pitch = 36.0 if hand else 44.0
            offset = (-0.017, 0.021, 0.080) if hand else (0.005, -0.030, 0.086)
            approach = (0.0, 0.0, 0.166 if hand else 0.190)
            lift = 0.148
        if grasp.sideways:
            pitch = 45.0 if station.counter else (59.0 if hand else 56.0)
            if station.counter:
                offset = (-0.026, 0.021, 0.080)
                approach = (0.0, 0.0, 0.180)
                lift = 0.131
            else:
                offset = (0.010, 0.014, 0.024) if hand else (0.014, -0.018, 0.005)
                approach = (0.0, 0.0, 0.142)
                lift = 0.108 if hand else 0.148
        wrist = facing * Rotation.from_euler("ZY", [grasp.yaw, np.deg2rad(pitch)])
        if grasp.sideways and station.counter:
            wrist = wrist * Rotation.from_euler("z", -6, degrees=True)
        poses[hand] = np.asarray(position) + facing.apply(offset) - wrist.apply(PINCH)
        quats[hand] = wrist.as_quat(scalar_first=True)
        poses[other] += facing.apply([0.10, 0, 0])
        poses[2] += facing.apply([lean, 0, 0])
        quats[2] = (facing * Rotation.from_euler("y", 10, degrees=True)).as_quat(scalar_first=True)
        above = facing.apply(approach)
        poses[hand] += above
        add("reach", 5.0 if station.counter or grasp.sideways else 4.0, True)
        poses[hand] -= above
        add("lower", 2.4, True)
        add("close", 1.8, False)
        # Counter pitch of the left hand under load. Rotate about the
        # contact rather than swinging the arm about the wrist.
        loaded = (
            wrist
            if hand or station.counter or grasp.sideways
            else Rotation.from_euler("x", -4, degrees=True) * wrist
        )
        pivot = 0.8 * (wrist.apply(PINCH) - loaded.apply(PINCH))
        if station.counter and grasp.sideways:
            # At shoulder height the arm extends under load. Keep the pinch
            # over the support and compensate the long axis tipping down.
            loaded = wrist * Rotation.from_euler("y", -5, degrees=True)
            contact = (0.18, 0.0, 0.0)
            pivot = wrist.apply(contact) - loaded.apply(contact) - facing.apply([0.034, 0, 0])
        poses[hand] += pivot + np.array([0.0, 0.0, lift])
        quats[hand] = loaded.as_quat(scalar_first=True)
        add("lift", 2.6 if station.counter or grasp.sideways else 2.2, False)
        # The operator chooses the horizontal motion after verifying lift.
        add("move", 2.2, False)
        poses[hand] -= pivot + np.array([0.0, 0.0, lift])
        quats[hand] = wrist.as_quat(scalar_first=True)
        add("place", 2.4, False)
        add("release", 1.5, True)
        poses[hand, 2] += 0.127
        add("retract", 2.7, True)
        stages.extend(
            (
                PoseStage("return", raised, 5.0 if station.counter else 3.8, 1),
                PoseStage("align", rest, 4.5 if station.counter else 3.0, 1),
            )
        )
        return TinTransfer(tuple(stages), self, position, grasp)

    def slide(self, neutral: KeypointPoses, position: tuple[float, float, float]) -> PoseProgram:
        raised, rest = self._entry(neutral)
        poses, quats = raised.positions.copy(), raised.orientations.copy()
        hand, other = self.hand, 1 - self.hand
        stages = [PoseStage("raise", raised, 3.0, 0)]

        def add(name: str, duration: float) -> None:
            stages.append(PoseStage(name, KeypointPoses(poses.copy(), quats.copy()), duration, 0))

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


@dataclass(frozen=True)
class TinGrasp:
    """A specific hand, stance and tool yaw for one measured contact pair."""

    tin: Tin
    station: Station
    sideways: bool
    yaw: float  # signed jaw rotation relative to the facing direction

    @classmethod
    def resolve(cls, tin: Tin, sample: Measurement, robot: FloatArray) -> "TinGrasp":
        obs = sample.observation
        point = obs.object_position
        if COUNTER.contains(point):
            surface = COUNTER
        elif TABLE.contains(point):
            surface = TABLE
        else:
            raise ValueError("Outside a clear table or counter patch")
        if obs.object_orientation is None:
            raise ValueError("Inspect the cylinder axis before picking")
        axis = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[:, 2]
        counter = surface is COUNTER
        heading = np.pi / 2 if counter else -np.pi / 2
        proposal = cylinder_grasp(
            point,
            (float(axis[0]), float(axis[1]), float(axis[2])),
            diameter=DIAMETER,
            height=HEIGHT,
            support_z=surface.height,
            heading=heading,
            aperture=OPENING,
            margin=0.009,
        )
        tool = proposal.pose.orientation.to_rotation_matrix()
        rotation = Rotation.from_euler("z", heading)
        along = rotation.inv().apply(tool[:, 0])
        yaw = float(np.arctan2(along[1], along[0]))
        sideways = bool(abs(axis[2]) < 0.5)
        if axis[2] < -0.5:
            raise ValueError("Inverted tin. Inspect the rim first")
        if sideways and abs(yaw) > np.deg2rad(12):
            raise ValueError("Sideways tin across the reach. No clear wrist angle from this edge")
        # Either wrist can reach the same target from a different stance.
        # Minimise walking, never choose the hand from the object ID.
        if sideways and max(sample.speed, sample.spin * DIAMETER / 2) > 0.005:
            raise ValueError("Wait for the rolling tin to slow before picking")
        # At the high counter only the right wrist has clearance. A tin
        # rolling inward crosses the palm during the descent. Reserve one
        # open-jaw margin over the roughly 14 s from raise to first contact.
        if counter and sideways and rotation.inv().apply(sample.velocity)[1] * 14 > JAW_MARGIN:
            raise ValueError("Wait for the tin to stop rolling toward the palm")
        choices: list[TinGrasp] = []
        blocked = "No clear standing room at this edge"
        for hand in (0, 1):
            if counter and sideways and hand == 0:
                # The left palm clips a low cylinder on the high support.
                continue
            bound = tin if hand == tin.hand else replace(tin, hand=hand)
            root = np.asarray(point) - rotation.apply([0.544, 0.09 * bound.direction, 0.0])
            root[2] = EDGE.root[2]
            if not (0.63 <= root[1] <= 0.84 if not counter else 1.77 <= root[1] <= 1.98):
                blocked = f"Too deep on the {surface.name.lower()} for a clear approach"
                continue
            if not -2.13 < root[0] < -0.22:
                continue
            grasp = cls(bound, Station(root, heading, counter), sideways, yaw)
            if obstacle := grasp.obstacle(sample, point):
                blocked = obstacle
                continue
            choices.append(grasp)
        if not choices:
            raise ValueError(blocked)
        return min(choices, key=lambda g: float(np.linalg.norm(g.station.root[:2] - robot[:2])))

    def obstacle(self, sample: Measurement, point: tuple[float, float, float]) -> str | None:
        """Conservative sweep of the open jaws and palm down to the pinch."""
        if sample.neighbors is None:
            return "Waiting for all movable objects"
        frame = Rotation.from_euler("z", self.station.heading + self.yaw).inv()
        for other in sample.neighbors:
            forward, side, up = frame.apply(np.subtract(other.position, point))
            # The near side includes the palm. The opposite side ends at
            # the fingertip. Open fingers span 91 mm inside, 130 mm outside.
            gap = hypot(
                max(0.0, -0.17 - forward, forward - 0.05),
                max(0.0, abs(side) - 0.075),
                max(0.0, -0.045 - up, up - 0.32),
            )
            if gap <= other.radius_m:
                return f"Path blocked by {other.name.replace('_', ' ')}"
        return None

    @property
    def method(self) -> str:
        side = "Left" if self.tin.hand == 0 else "Right"
        orientation = "sideways" if self.sideways else "upright"
        return f"{side} hand · {orientation} cylinder · pinch and verify lift"


class TinTransfer(PoseProgram):
    """Monitor a single-handed grip through stationary placement or operator travel."""

    def __init__(
        self,
        stages: tuple[PoseStage, ...],
        tin: Tin,
        position: tuple[float, float, float],
        grasp: TinGrasp | None = None,
    ) -> None:
        super().__init__(stages, settle_seconds=0.42)
        self.tin = tin
        self.grasp = grasp or TinGrasp(tin, EDGE, False, 0.0)
        self.pickup = position
        self.carried = False
        self._rise = 0.0
        self._adjustments = 0
        self._level = Rotation.identity()
        self._trim = np.zeros(3)
        self._fold = 0.0
        self._turn_fold = 0.0
        self._setback: FloatArray | None = None
        self.destination: FloatArray | None = None
        self._bias = np.zeros(3)
        self._support_since: float | None = None
        self._held_since: float | None = None
        self._lowering = 0.0
        self._final_depth: float | None = None
        self._reach_correction: Literal["raise", "centre", "settle"] | None = None
        self._rim: Literal["approach", "recheck"] | None = None
        self._adjusted_entry = False
        self._centered = False
        self._last_capture: float | None = None
        self._first_capture: float | None = None
        # A late step during descent can move the wrist by more than
        # the finger clearance. Finish the step above the rim and retain it.
        # At the counter the loaded reach is near shoulder height. With
        # the right hand, aim the feet 26 mm farther forward to finish
        # the step before the open fingers descend past the rim.
        high_right = (
            self.grasp.station.counter and self.tin.hand == RIGHT.hand and not self.grasp.sideways
        )
        # A small stagger after a turn can flip the last weight transfer.
        # Finish on the left foot so the left pads reach past the rim.
        low_left = (
            not self.grasp.station.counter
            and self.tin.hand == LEFT.hand
            and not self.grasp.sideways
        )
        self._approach = PickupSteps(
            heel_offset=0.022 if high_right else 0.048,
            height=0.104,
            lead_foot="right" if low_left else None,
        )
        self._stance = self._approach.stance(next(s.target for s in stages if s.name == "reach"))

    @property
    def opening(self) -> float:
        # Simulated Dex1 joint travel at the 67 mm cylinder is +10.2 mm.
        # A near-contact reference limits stored travel at the driver's
        # velocity limit. A full-close command takes over a second to undo.
        pinch = 0.668
        if self.carried and self.phase in ("lift", "place", "release"):
            # Build a small grip margin as the load rises. Release starts
            # from that same opening. Stationary pickups keep their calibration.
            pinch -= 0.009 * min(1.0, self._rise / 0.10)
        if self.phase not in ("close", "release") or self._centered:
            return 1.0 if super().opening else pinch
        # The velocity limiter alone still strikes the rim. Ease into
        # the last millimetres of contact and out of them on release.
        elapsed = max(
            0.0, self._previous_time - self.reference_end + self.stages[self.index].duration
        )
        if self.phase == "close":
            return pinch + (1 - pinch) * float(max(0.0, 1 - elapsed / 1.64) ** 2.4)
        return pinch + (1 - pinch) * min(1.0, elapsed / 1.3) ** 2

    @property
    def openings(self) -> tuple[float, float]:
        return (1.0, self.opening) if self.tin.hand else (self.opening, 1.0)

    @property
    def _right_table_pinch(self) -> bool:
        return (
            self.tin.hand == RIGHT.hand
            and not self.grasp.station.counter
            and not self.grasp.sideways
        )

    @property
    def entry_shift(self) -> FloatArray:
        return self._bias[:2].copy()

    def _level_error(self, axis: FloatArray) -> FloatArray:
        # Project onto the intended plane without constraining yaw or
        # rotation around the cylinder. Axis direction is arbitrary on its side.
        error = np.array([axis[1], -axis[0], 0.0])
        return -axis[2] * error if self.grasp.sideways else error

    def _carry_pose(
        self, pos: FloatArray, quat: FloatArray, trim: FloatArray, y: float, lifted: float
    ) -> None:
        """Level around the grasp and bring a table pickup in for walking."""
        hand = self.tin.hand
        wrist = Rotation.from_quat(quat[hand], scalar_first=True)
        correction = Rotation.from_rotvec(trim - self._trim)
        if not (self.grasp.sideways or self.grasp.station.counter):
            # Keep the load inboard during the turn. At full extension,
            # sway and delayed feedback walk the can off the finger pads.
            # Recover the reach over the last 38 cm before the counter.
            u = float(np.clip((COUNTER.y[0] - 0.42 - y) / 0.38, 0.0, 1.0))
            fold = lifted * u * u * (3 - 2 * u)
            change = fold - self._fold
            self._fold = fold
            if hand == LEFT.hand:
                pos[hand, :2] -= np.array([0.067, 0.034]) * change
            else:
                # Turning the forearm all the way at the table pins the
                # trailing foot. Back out with the elbow tucked, then turn
                # the forearm as the feet reach the clear part of the aisle.
                phase = float(np.clip((y - (AISLE_TURN_Y - 0.30)) / 0.30, 0.0, 1.0))
                turning = fold * phase * phase * (3 - 2 * phase)
                pivot = turning - self._turn_fold
                self._turn_fold = turning
                leaving = change - pivot
                pos[hand, 0] -= 0.041 * leaving + 0.012 * pivot
                correction = correction * Rotation.from_euler(
                    "z", 10 * leaving + 46 * pivot, degrees=True
                )
            # Swing the wrist about the centre of the pinched cylinder.
            # Rotating about the wrist sweeps the load across the finger pads.
            radius = wrist.apply(CARRY_PIVOT)
            pos[hand] += radius - correction.apply(radius)
        quat[hand] = (correction * wrist).as_quat(scalar_first=True)
        self._trim = trim

    def drive(
        self, anchor: GlobalReference, sample: Measurement, command: FloatArray, dt: float
    ) -> FloatArray:
        """Transport the current pinch with the walking anchor, keeping the tin upright."""
        obs = sample.observation
        assert obs.object_orientation is not None
        rotation = sample.frame.rotation * anchor.rotation
        # The higher counter needs clearance before approaching its lip.
        above_table = 0.13
        # The right forearm turns in to back out. Its lower elbow needs
        # more height as it unfolds, but excess lift pitches the wrist
        # at the counter. These are wrist targets, not object heights.
        extra = 0.255 if self.tin.hand == RIGHT.hand else 0.13
        origin = sample.frame.rotation.apply(anchor.position) + sample.frame.origin
        if self._right_table_pinch:
            # Turning the elbow sweeps the tin towards the counter even
            # with stationary feet. Keep it low through that turn. Raise
            # during the approach, finishing before the rim reaches the lip.
            progress = (origin[1] - (AISLE_TURN_Y + 0.05)) / 0.59
        else:
            progress = (obs.object_position[1] - 1.05) / 0.65
        height = above_table + extra * float(np.clip(progress, 0, 1))
        if self.grasp.station.counter:
            # Already at the high worktop. Do not add the table-to-counter rise again.
            height = 0.045
        # The tracker can settle higher after a sidestep than after the
        # pickup. Trim excess hover over the low table while stationary,
        # leaving room for the operator to drive away with the same grasp.
        if not command.any() and TABLE.contains(obs.object_position) and obs.clearance > 0.18:
            correction = np.clip((obs.clearance - 0.19) * 1.8, 0.0, 0.04)
            height = min(height, max(0.09, self._rise - correction * dt))
        rise = float(np.clip(height - self._rise, -0.12 * dt, 0.12 * dt))
        self._rise += rise
        # Correct the measured cylinder axis, leaving yaw free. Integrate in
        # the moving anchor frame so the correction follows a change of heading.
        up = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[:, 2]
        error = rotation.inv().apply(self._level_error(up))
        if not command.any() and np.linalg.norm(error) < 0.035:
            error[:] = 0
        trim = np.clip(self._trim + np.clip(2.4 * error, -0.22, 0.22) * dt, -0.24, 0.24)
        hand = self.tin.hand
        indices = [4, 5, 1]
        pos, quat = anchor.local_positions[indices], anchor.local_orientations[indices]
        pos[hand] += rotation.inv().apply([0, 0, rise])
        if self.tin.hand == LEFT.hand:
            # At the higher surface the left elbow needs a longer reach
            # during the lift to avoid swinging outward on descent.
            reach = max(0.0, self._rise - above_table) - max(0.0, self._rise - rise - above_table)
            pos[hand, 0] += 0.05 * reach / extra
        # Ease out of the pickup lean as the load rises. The shallow
        # left grasp needs a small setback and 3 degrees of forward lean.
        fraction = (
            min(self._rise, above_table) - min(self._rise - rise, above_table)
        ) / above_table
        if not (self.grasp.sideways or self.grasp.station.counter):
            # A second pickup can leave the wrist farther forward than
            # the first. Measure once relative to the torso, then ease
            # out the excess with the pickup lean. Preserve shorter
            # reaches and keep the correction in the walking frame.
            if self._setback is None:
                heading = Rotation.from_euler("z", rotation.as_euler("xyz")[2])
                local = heading.inv() * rotation
                reach = local.apply(pos[hand] - pos[2])[0]
                reach_limit = 0.301 if hand == RIGHT.hand else 0.342
                excess = np.clip(reach - reach_limit, 0.0, 0.05)
                self._setback = local.inv().apply([excess, 0, 0])
            pos[hand] -= self._setback * fraction
        pitch = 7 if hand == LEFT.hand else 10
        torso = Rotation.from_quat(quat[2], scalar_first=True)
        quat[2] = (torso * Rotation.from_euler("y", -pitch * fraction, degrees=True)).as_quat(
            scalar_first=True
        )
        if hand == LEFT.hand:
            pos[2] += torso.apply([-0.015 * fraction, 0, 0])
        self._carry_pose(pos, quat, trim, origin[1], min(self._rise / above_table, 1.0))
        anchor.set_three_point(pos, quat)
        velocity = command.copy()
        limit = 0.06 if self._rise < 0.09 else 0.14
        velocity[:2] *= limit / max(limit, float(np.linalg.norm(command[:2])))
        velocity[2] = np.clip(velocity[2], -0.25, 0.25)
        # Limit the walking anchor at the two facing worktops. Keep turns,
        # sideways travel and backing out available right up to either lip.
        yaw = Rotation.from_euler("z", rotation.as_euler("xyz")[2])
        planar = yaw.apply([*velocity[:2], 0])
        if -2.40 < origin[0] < -0.06 and 0.42 < origin[1] < 2.25:
            inward = np.clip(
                planar[1], min(0, (0.56 - origin[1]) / 0.18), max(0, (2.03 - origin[1]) / 0.18)
            )
            if planar[1] != inward:
                planar[1] = inward
                velocity[:2] = yaw.inv().apply(planar)[:2]
        return velocity

    @property
    def place_here(self) -> bool:
        # A horizontal pickup can follow a rolling tin several centimetres
        # on the counter. Never take it back to its stale initial position.
        return self.carried or (self.grasp.sideways and self.grasp.station.counter)

    def land(self, previous: KeypointPoses, neutral: KeypointPoses, goal: FloatArray) -> Station:
        """Plan descent and return the local stance for withdrawal or interrupted recovery."""
        if not self.place_here or not self.waiting or self.destination is not None:
            raise ValueError("No suspended tin to place")
        indices = [4, 5, 1]
        hold = KeypointPoses(previous.positions[indices], previous.orientations[indices])
        heading = Rotation.from_quat(hold.orientations[2], scalar_first=True).as_euler("xyz")[2]
        yaw = Rotation.from_euler("z", heading)
        root = hold.positions[2].copy()
        root[2] = EDGE.root[2]
        # Clear the high lip with both hands still raised. At a deep
        # approach either open gripper can catch as it swings down.
        if goal[2] > COUNTER.height:
            retreat_m = 0.14 if self.tin.hand == LEFT.hand else 0.115
            root -= yaw.apply([retreat_m, 0, 0])
        if not self.carried:
            root = self.grasp.station.root
        rest = KeypointPoses(
            root + yaw.apply(neutral.positions[indices]),
            (yaw * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)).as_quat(
                scalar_first=True
            ),
        )
        retreat = rest.positions.copy()
        retreat[:, 2] = hold.positions[:, 2]
        retreat[self.tin.hand, 2] = max(1.09, goal[2] + 0.36)
        self.stages = (
            *self.stages[: self.index + 1],
            PoseStage("place", hold, 0.15, 0),
            PoseStage("release", hold, 1.5, 1),
            PoseStage("retract", hold, 2.2, 1),
            PoseStage("return", KeypointPoses(retreat, rest.orientations), 4.0, 1),
            PoseStage("align", rest, 4.9, 1),
        )
        self._bias[:] = 0
        self.destination = goal.copy()
        self.waiting = False
        if not self.carried:
            return self.grasp.station
        return Station(root, float(heading), bool(goal[2] > COUNTER.height))

    @property
    def _left_counter_landing(self) -> bool:
        return bool(
            self.carried
            and self.tin.hand == LEFT.hand
            and not self.grasp.sideways
            and self.destination is not None
            and self.destination[2] > COUNTER.height
        )

    def _descend(self, now: float, obs: ObjectObservation) -> ReferenceUpdate | None:
        assert self.destination is not None
        delta = np.asarray(obs.object_position) - self.destination
        if np.linalg.norm(delta[:2]) > 0.065:
            raise ValueError("Tin no longer above the selected landing")
        if obs.support_force >= 0.4:
            return None
        if self._adjustments >= 24 or self._bias[2] < -0.32:
            raise ValueError("Unable to reach sustained support. Holding the tin")
        # Close most of the measured gap, then ease through the final
        # millimetres. Never open on elapsed time or commanded height.
        self._adjustments += 1
        shift = np.zeros(3)
        high = self.destination[2] > COUNTER.height
        high_right = (
            high and self.tin.hand == RIGHT.hand and self.carried and not self.grasp.sideways
        )
        # The right wrist pitches at shoulder height. Dampen lateral
        # corrections while levelling, then descend vertically for the last
        # 35 mm. Sweeping sideways at contact can rock the rim.
        # At a deep left reach the tin can arrive over the marker while
        # still several centimetres up. The last part of the arm's arc
        # drifts left and forward. Brake before that arc loads the rim.
        deep_left = (
            self._left_counter_landing
            and obs.clearance < 0.048
            and delta[1] > -0.25 * obs.clearance
        )
        tilt = 0.0
        if obs.clearance > (0.035 if high_right else 0.008):
            arc = self.tin.landing_offset(self.destination[2], sideways=self.grasp.sideways)
            if self._left_counter_landing and not deep_left:
                # The full 40 mm forecast is for the preview at carrying height.
                # With only 10 mm left to fall, continuing to pull back can
                # take a short reach outside the patch just as the rim lands.
                arc[1] = min(arc[1], 0.60 * obs.clearance)
            shift[:2] = -(0.6 if high_right else 1.0) * np.clip(delta[:2] + arc, -0.014, 0.014)
            if deep_left:
                # The last 4 cm of descent added about 12 mm of lateral
                # drift. Leave the final 8 mm free of horizontal commands.
                shift[0] = np.clip(0.012 - delta[0], -0.009, 0.009)
                # Drawing the bent arm back also moves the can left. Use the
                # extra pullback only to cancel measured drift on both axes.
                drift = max(0.0, min(delta[0], delta[1]))
                shift[1] = max(shift[1], -0.007 - drift)
            elif self._left_counter_landing:
                shift[1] = min(0.009, shift[1])
            assert obs.object_orientation is not None
            up = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[:, 2]
            error = self._level_error(up)
            tilt = float(np.linalg.norm(error))
            adjustment = np.clip(error * (0.95 if high_right else 0.8), -0.065, 0.065)
            self._level = Rotation.from_rotvec(adjustment) * self._level
        if high_right:
            step = 0.026 if tilt < 0.04 else 0.015
            # Brake before the elbow swings through the last hand span.
            # Near the surface a long descent can drive the far rim into
            # the counter before the support force is measured again.
            if obs.clearance < 0.106:
                step = min(step, 0.012)
            if obs.clearance <= 0.035:
                step = 0.007
            if tilt > 0.08:
                # The pitch can grow past the 8° stop within a single
                # descent. Level in place and remeasure before moving on.
                shift[:] = 0.0
            else:
                shift[2] = -min(step, max(0.0015, obs.clearance * 0.48 + 0.0007))
        elif deep_left:
            shift[2] = -min(0.014, max(0.0015, obs.clearance * 0.4 + 0.0007))
        elif self.tin.hand == LEFT.hand and high and obs.clearance < 0.048:
            shift[2] = -max(0.0015, obs.clearance * 0.56 + 0.0007)
        else:
            shift[2] = -min(0.033, max(0.002, obs.clearance * 1.18 + 0.0015))
        if not high:
            # At the table the shoulder arc can take the tin outside the
            # landing tolerance in one descent. Centre it while still
            # airborne. Do not drag a supported rim to correct an error.
            if obs.clearance > 0.010 and np.linalg.norm(delta[:2]) > 0.015:
                shift[2] = 0.0
            else:
                shift[2] = max(-0.025, shift[2])
        if self._left_counter_landing and obs.clearance < 0.018:
            # Avoid sweeping the rim as it makes contact. Keep correcting
            # a deep reach if the last 8 mm of drift could miss the patch.
            if np.linalg.norm(delta[:2]) <= PLACEMENT_TOLERANCE - 0.008:
                shift[:2] = 0.0
            shift[2] = max(shift[2], -0.003)
        self._bias += shift
        duration = max(0.45, float(np.linalg.norm(shift)) * 16)
        return self._update(now, duration, correction=True)

    def choose(self, target: str) -> None:
        if not self.waiting or self.phase != "lift" or self.destination is not None:
            raise ValueError("No verified tin grasp to resume")
        goal = self.tin.placements(self.pickup).get(target)
        if goal is None:
            raise ValueError("Destination belongs to a different tin")
        self.destination = goal.copy()
        self.waiting = False

    def _clear_to_adjust(self, reading: ObjectObservation) -> bool:
        """The tin is stationary on its support and clear of the robot."""
        return (
            reading.robot_force is not None
            and 0 <= reading.robot_force < 0.15
            and self._on_pickup_spot(reading)
        )

    def _on_pickup_spot(self, reading: ObjectObservation) -> bool:
        return bool(
            1 <= reading.support_force <= 2.7
            and abs(reading.clearance) <= 0.003
            and np.linalg.norm(np.asarray(reading.object_position) - self.pickup) <= 0.003
        )

    def _align(
        self, now: float, wrists: KeypointPoses, reading: ObjectObservation
    ) -> ReferenceUpdate | None:
        hand = self.tin.hand
        rotation = Rotation.from_quat(wrists.orientations[hand], scalar_first=True)
        pad = wrists.positions[hand] + rotation.apply(PINCH)
        if self.grasp.station.counter or self.grasp.sideways:
            drift = np.subtract(reading.object_position, self.pickup)
            if (
                self.grasp.sideways
                and self.grasp.station.counter
                and Rotation.from_euler("z", self.grasp.station.heading).inv().apply(drift)[1]
                > JAW_MARGIN
            ):
                raise ValueError("Tin rolled toward the palm. Stop before descending")
            self._bias[:2] = drift[:2]
            if self.grasp.sideways and self._first_capture is not None:
                # A shallow roll can move a full jaw margin during descent.
                # Predict only the time to close, and bound the lead to 12 mm.
                elapsed = reading.time - self._first_capture
                if elapsed > 1:
                    velocity = drift[:2] / elapsed
                    self._bias[:2] += velocity * min(
                        3.2, JAW_MARGIN / max(1e-6, float(np.linalg.norm(velocity)))
                    )
            forward, side, height = (
                Rotation.from_euler("z", self.grasp.station.heading).inv().apply(pad - self.pickup)
            )
            if abs(forward) > 0.07 or abs(side) > 0.05 or not 0.075 <= height <= 0.21:
                raise ValueError(
                    f"Wrist outside the entry band ({side * 1000:.0f} mm sideways, {height * 1000:.0f} mm high)"
                )
            if self.grasp.station.counter and not self.grasp.sideways:
                # The last step changes the achieved reach by several cm.
                # Remove that error before sweeping the palm over the rim.
                nominal = (0.009, 0.009, 0.143) if hand else (-0.007, -0.023, 0.144)
                residual = np.subtract(nominal, (forward, side, height))
                correction = np.clip(residual, -0.030, 0.030) * (0.90 if hand else 0.72)
                self._bias += Rotation.from_euler("z", self.grasp.station.heading).apply(correction)
            return None
        x, y, z = pad - self.pickup
        # The right palm can touch the near rim during descent even
        # before the pad crosses the far side of the entry band.
        far_edge = -0.018 if hand == RIGHT.hand else -0.028
        outside = abs(x) > 0.018 or not far_edge <= y <= 0.028
        if (
            hand == LEFT.hand
            and self._reach_correction == "centre"
            and JAW_MARGIN < x <= 0.027
            and abs(y) <= 0.028
            and 0.103 <= z <= 0.155
            and self._clear_to_adjust(reading)
        ):
            # The last step can carry the wrist right across the rim.
            # Settle once above it, staying within the open finger margin.
            self._reach_correction = "settle"
            return self._trim_reach(now, np.array([-min(JAW_MARGIN, 0.6 * x), 0.0, 0.0]), 0.90)
        if (
            outside
            and self._reach_correction is None
            and self._clear_to_adjust(reading)
            and abs(y) <= 0.035
        ):
            if hand == LEFT.hand and -0.042 <= x < -0.018 and 0.103 <= z <= HEIGHT:
                # A late weight transfer can take the left wrist inboard
                # and low. Sweeping sideways here overshoots across the
                # rim. Raise vertically and remeasure with planted feet.
                self._reach_correction = "raise"
                return self._trim_reach(now, np.array([0.0, 0.0, 0.016]), 0.90)
            if abs(x) <= 0.036 and 0.110 <= z <= 0.155:
                # A return from walking can miss on either side. Move only
                # above a stationary tin and recheck the original band.
                nominal_xy = (0.008, -0.008) if hand == RIGHT.hand else (0.0, 0.008)
                trim = np.subtract(nominal_xy, (x, y))
                # The planted left wrist overshoots the lateral correction.
                trim *= min(1.0 if hand == RIGHT.hand else 0.65, 0.022 / np.linalg.norm(trim))
                if hand == RIGHT.hand:
                    self._bias[:2] = trim
                self._reach_correction = "centre"
                return self._trim_reach(now, np.array([*trim, 0.0]), 0.96)
        if abs(x) > 0.018:
            raise ValueError(
                f"Wrist outside the entry band by the rim ({x * 1000:.0f} mm sideways)"
            )
        if not far_edge <= y <= 0.028 or not 0.098 <= z <= 0.16:
            raise ValueError(
                f"Wrist outside the entry band by the rim ({y * 1000:.0f} mm depth, {z * 1000:.0f} mm high)"
            )
        if self._reach_correction == "raise":
            # If the step also moved the palm forward, remove that excess
            # before approaching the rim. Remeasure there before closure.
            self._bias[1] = np.clip(0.8 * (-y - 0.004), 0.0, JAW_MARGIN)
        return None

    def _trim_reach(self, now: float, shift: FloatArray, duration: float) -> ReferenceUpdate:
        target = self.stages[self.index].target
        pos = target.positions.copy()
        pos[self.tin.hand] += shift
        self.reference_end = now + duration
        return ReferenceUpdate(
            KeypointPoses(pos, target.orientations), duration, correction=True, walk=self._stance
        )

    def _update(self, now: float, duration: float, *, correction: bool = False) -> ReferenceUpdate:
        walk: PlantedFeet | PickupSteps | None = None
        if self.carried:
            walk = None
        elif self.phase == "reach":
            walk = self._approach
        elif self.phase not in ("raise", "return", "align"):
            walk = self._stance
        self.reference_end = now + duration
        return ReferenceUpdate(self._target(), duration, correction=correction, walk=walk)

    def _target(self) -> KeypointPoses:
        base = self.stages[self.index].target
        if self.phase not in ("lower", "close", "lift", "move", "place", "release", "retract"):
            return base
        hand = self.tin.hand
        pos = base.positions.copy()
        pos[hand] += self._bias
        if self.place_here and self.destination is not None:
            # Apply the measured final descent through release. Otherwise
            # the fingers unload a sideways can while it is barely resting.
            if self.phase in ("place", "release"):
                pos[hand, 2] -= self._lowering
            if self.phase == "retract":
                if self._left_counter_landing:
                    # Keep the centred jaws over the upright cylinder until
                    # the pads clear the rim. Draw back only in "return".
                    pos[hand, 2] += 0.145
                elif self.destination[2] > COUNTER.height:
                    axis = Rotation.from_quat(base.orientations[hand], scalar_first=True)
                    if hand == LEFT.hand:
                        pos[hand] -= axis.apply([0.12, 0.080, 0])
                        pos[hand, 2] += 0.04
                    else:
                        pos[hand] -= axis.apply([0.156, 0, 0])
                else:
                    pos[hand, 2] += 0.16
            quat = base.orientations.copy()
            wrist = Rotation.from_quat(quat[hand], scalar_first=True)
            if self.destination[2] > COUNTER.height and not self.grasp.sideways:
                # Rotate either wrist about the pinch through descent and
                # release. Pitching about the wrist can sweep the rim beyond
                # the 25 mm patch even on a purely vertical final approach.
                radius = wrist.apply(CARRY_PIVOT)
                pos[hand] += radius - self._level.apply(radius)
            quat[hand] = (self._level * wrist).as_quat(scalar_first=True)
            return KeypointPoses(pos, quat)
        if self.destination is not None and self.phase in ("move", "place", "release", "retract"):
            outward = self.destination[0] != self.pickup[0]
            if outward:
                # The achieved displacement is smaller than the wrist
                # reference. Share the reach with the shoulders.
                shift = self.tin.direction * 0.085
                pos[hand, 0] += shift
                pos[[1 - hand, 2], 0] += shift * 0.38
            if self.phase != "move":
                # The left wrist relaxes onto the rim when opening at
                # home. Approach that support from 8 mm above instead.
                height = (0.005 if outward else 0.003) if hand else (0.0 if outward else 0.008)
                pos[hand, 2] += height - self._lowering
                if self.phase == "release" and not outward and self._right_table_pinch:
                    # Once the table supports the can, unload along the tool
                    # axis as the jaws open. Holding the deep return pose
                    # lets the palm settle onto the rim before retraction.
                    wrist = Rotation.from_quat(base.orientations[hand], scalar_first=True)
                    pos[hand] -= wrist.apply([JAW_MARGIN / 2, 0, 0])
        return KeypointPoses(pos, base.orientations)

    def _open_trim(
        self,
        pose: KeypointPoses,
        wrist: int,
        reading: ObjectObservation,
        *,
        min_offset: float = 0.006,
    ) -> FloatArray | None:
        """Recenter the open jaws horizontally by at most one finger margin."""
        if (
            reading.robot_force is None
            or not 0 <= reading.robot_force <= 3
            or reading.finger_forces[self.tin.hand] > 0.2
        ):
            return None
        axis = Rotation.from_quat(pose.orientations[wrist], scalar_first=True).as_matrix()[:, 1]
        offset = float((np.asarray(reading.object_position) - pose.positions[wrist]) @ axis)
        if not min_offset < abs(offset) <= 0.020:
            return None
        return np.asarray(axis[:2] * np.clip(offset, -JAW_MARGIN, JAW_MARGIN), dtype=np.float64)

    def release_shift(self, actual: KeypointPoses, reading: ObjectObservation) -> FloatArray | None:
        """Clear the rim with open fingers before a recovery lift."""
        if self.carried and self.phase in ("release", "retract") and not self.grasp.sideways:
            return self._open_trim(actual, 4 + self.tin.hand, reading)
        if (
            self.phase != "lower"
            or not self._right_table_pinch
            or reading.robot_force is None
            or reading.robot_force <= 0.2
        ):
            return None
        shift = self._open_trim(actual, 4 + self.tin.hand, reading)
        if shift is None:
            return None
        # The table faces south. Leave half an open-jaw margin for the
        # palm as the planted pickup switches to an upper-body reference.
        shift[1] += JAW_MARGIN / 2
        return shift

    def _approach_rim(
        self, now: float, wrists: KeypointPoses, reading: ObjectObservation
    ) -> ReferenceUpdate:
        """Correct the last part of the descent from a measured open hand.

        The planted torso tracks differently after a walk. At the table
        pitch the nominal pad centre alone leaves too little room for the
        palm. Aim the upright cylinder between the pads and below the rim,
        then recheck the actual finger plane before closing.
        """
        hand = self.tin.hand
        rotation = Rotation.from_quat(wrists.orientations[hand], scalar_first=True)
        desired = rotation.apply([0.184, 0.0, -0.016])
        correction = np.subtract(reading.object_position, wrists.positions[hand]) - desired
        correction[2] += RIM_CLEARANCE
        in_range = np.linalg.norm(correction[:2]) <= 0.030 and abs(correction[2]) <= 0.030
        if not in_range or not self._clear_to_adjust(reading):
            # One finger can just brush the rim after a walk. Centre the
            # open jaws horizontally once, keeping the hover height. The
            # next measurement must be clear before any further descent.
            if (
                in_range
                and self._rim == "approach"
                and reading.robot_force is not None
                and 0.15 <= reading.robot_force <= 0.8
                and self._on_pickup_spot(reading)
            ):
                shift = self._open_trim(wrists, hand, reading, min_offset=0.011)
                if shift is not None:
                    self._bias[:2] += shift
                    self._rim = "recheck"
                    return self._update(now, 0.8, correction=True)
            raise ValueError(
                "Cannot centre open hand above the rim. Check support and line up again"
            )
        self._bias += np.clip(0.8 * correction, [-0.013, -0.012, -0.012], [0.013, 0.018, 0.015])
        self._bias[2] -= RIM_CLEARANCE
        self._rim = None
        return self._update(now, 1.3, correction=True)

    def _check_entry(
        self, now: float, wrists: KeypointPoses, reading: ObjectObservation
    ) -> ReferenceUpdate | None:
        hand = self.tin.hand
        rotation = Rotation.from_quat(wrists.orientations[hand], scalar_first=True)
        delta = np.asarray(reading.object_position) - wrists.positions[hand]
        x, side, z = rotation.inv().apply(delta)
        if self._right_table_pinch:
            # At the wrist pitch used for the table, a can centered between
            # the fingers can still be resting on the tips. Project its axis
            # into the finger plane and reserve room for slip during travel.
            depth = _pinch_depth(rotation, x, z)
            # One open finger may graze the rim after a walk. Centre it
            # just as on release, only over a supported, unmoved cylinder.
            # The next settled reading must pass the original entry checks.
            if (
                not self._adjusted_entry
                and 0.011 < abs(side) <= 0.020
                and 0.170 <= x <= 0.198
                and 0.145 <= depth <= 0.164
                and 1 <= reading.support_force <= 2.7
                and abs(reading.clearance) <= 0.003
                and np.linalg.norm(np.subtract(reading.object_position, self.pickup)) <= 0.004
            ):
                shift = self._open_trim(wrists, hand, reading)
                if shift is not None:
                    self._bias[:2] += shift
                    self._adjusted_entry = True
                    return self._update(now, 0.8, correction=True)
            # Keep the projected axis within 6 mm of the nominal pinch
            # on either side. Too deep a grip can put the palm on the rim
            # as the fingers close or as the load returns to the table.
            # A shallow but otherwise valid first reading can still lose
            # 30 mm of pad in a delayed turn. Include it in the same single
            # open-hand correction if the supported tin is untouched.
            shallow = (
                not self._adjusted_entry
                and depth > PINCH[0]
                and 0.170 <= x <= 0.198
                and abs(side) < 0.010
                and self._clear_to_adjust(reading)
            )
            if shallow or not 0.152 <= depth <= 0.164:
                if (
                    self._adjusted_entry
                    or not 0.145 <= depth <= 0.196
                    or not 0.170 <= x <= 0.198
                    or abs(side) > 0.011
                    or reading.robot_force is None
                    or not 0 <= reading.robot_force < 0.15
                    or not 1 <= reading.support_force <= 2.7
                    or abs(reading.clearance) > 0.003
                ):
                    edge = "palm" if depth < 0.152 else "fingertip edge"
                    raise ValueError(f"Tin at {edge} ({depth * 1000:.0f} mm). Line up again")
                # Reserve an extra 6 mm of pad for a turn. In the loaded
                # turn the cylinder works outwards along the finger. A palm
                # correction still aims at the nominal centre.
                target = (0.152, 0.0, 0.0) if depth > PINCH[0] else PINCH
                shift = delta - rotation.apply(target)
                self._bias[:2] += shift[:2] * min(
                    1.0, 0.025 / max(1e-6, float(np.linalg.norm(shift[:2])))
                )
                self._adjusted_entry = True
                return self._update(now, 0.96, correction=True)
        if (
            self.grasp.station.counter
            and not self.grasp.sideways
            and (
                abs(side) > (0.003 if hand == RIGHT.hand else 0.008)
                or not 0.174 <= x <= (0.188 if hand == RIGHT.hand else 0.195)
            )
        ):
            if (
                not self._adjusted_entry
                and abs(side) <= 0.017
                and 0.166 <= x <= 0.211
                and reading.robot_force is not None
                and 0 <= reading.robot_force <= 0.8
                and self._on_pickup_spot(reading)
            ):
                # A single open-jaw centring move. Keep the same feet and
                # remeasure before closing. A displaced object needs a new pick.
                depth = 0.180 if hand == RIGHT.hand else 0.186
                shift = rotation.apply([x - depth, side, 0.0])
                self._bias += shift * min(0.85, 0.019 / np.linalg.norm(shift))
                self._adjusted_entry = True
                return self._update(now, 0.9, correction=True)
        if self.grasp.sideways:
            assert reading.object_orientation is not None
            axis = Rotation.from_quat(reading.object_orientation, scalar_first=True).as_matrix()[
                :, 2
            ]
            normal = rotation.as_matrix()[:, 1]
            if abs(float(normal @ axis)) > 0.17 or abs(side) > 0.010 or not 0.150 <= x <= 0.189:
                raise ValueError(
                    f"Sideways pinch off centre by {side * 1000:.0f} mm at {x * 1000:.0f} mm reach"
                )
            return None
        if abs(side) > 0.011 or not 0.170 <= x <= 0.198:
            raise ValueError(f"Pinch off centre by {side * 1000:.0f} mm at {x * 1000:.0f} mm reach")

        if self.grasp.station.counter or hand != LEFT.hand:
            return None
        # A pitched wrist can be within 10 mm of the target in the table
        # frame and still hold the can on the tips. Check both frames.
        depth = _pinch_depth(rotation, x, z)
        across, short, height = rotation.apply(PINCH) - delta
        if short <= 0.018 and depth <= 0.160:
            # After lifting to clear the rim, one pad can still be close
            # enough to push the can into the table as the jaws close.
            # Centre once with open fingers, then recheck the full pinch.
            if (
                self._reach_correction == "raise"
                and not self._adjusted_entry
                and self._clear_to_adjust(reading)
            ):
                shift = self._open_trim(wrists, hand, reading)
                if shift is not None:
                    # Leave room for the wrist to draw back as it settles.
                    # At this pitch 5 mm of lost reach costs nearly 1 cm of pad.
                    self._bias[:2] += shift
                    self._bias[1] -= 0.005
                    self._adjusted_entry = True
                    return self._update(now, 0.8, correction=True)
            return None
        if (
            self._adjusted_entry
            or not -0.006 < short <= 0.029
            or depth > 0.196
            or np.linalg.norm(np.subtract(reading.object_position, self.pickup)) > 0.004
            or abs(across) > 0.012
            or reading.robot_force is None
            or not 0 <= reading.robot_force < 0.15
            or not 1.0 <= reading.support_force <= 2.7
            or abs(reading.clearance) > 0.003
        ):
            raise ValueError(
                f"Left grip at {depth * 1000:.0f} mm depth, {short * 1000:.0f} mm short. "
                "Cannot centre before closing"
            )
        # The pitched left wrist puts the rim under the palm if we advance
        # at constant height. Lift the open hand as we centre the pad,
        # then remeasure before closing. Limit forward travel to 21 mm.
        lift = np.clip(0.032 - height, 0.0, 0.008)
        self._bias += (-across, max(-0.021, -0.004 - short), lift)
        self._adjusted_entry = True
        return self._update(now, 0.96, correction=True)

    def _monitor(self, now: float, reading: ObjectObservation) -> None:
        if not 0 <= now - reading.time <= MAX_AGE:
            raise ValueError("Tin measurements have expired")
        if self._last_capture is not None:
            gap = reading.time - self._last_capture
            if gap < -1e-6:
                raise ValueError("Tin observation clock moved backwards")
            if gap > 0.04 + 1e-6:
                self._held_since = self._support_since = None
        if self._first_capture is None:
            self._first_capture = reading.time
        self._last_capture = reading.time
        # Require a margin before unloading the table. The interrupted
        # left pickup decayed from 4.9 to 3.1 N while still supported.
        minimum = 6.0 if self.phase == "close" else 3.0
        pinched = reading.finger_forces[self.tin.hand] >= minimum
        if self.phase in ("lift", "move") or (
            self.phase == "place" and reading.support_force < 0.4
        ):
            if not pinched:
                raise ValueError("Opposing tin contacts lost. Holding the last pose")
        if self.phase == "move" and (reading.support_force > 0.4 or reading.clearance < 0.018):
            raise ValueError("Tin lost clearance during transport")
        if self.waiting and (reading.support_force > 0.4 or reading.clearance < 0.018):
            raise ValueError("Tin lost clearance during the hold")
        self._held_since = (
            (self._held_since if self._held_since is not None else reading.time)
            if self.phase == "close" and pinched
            else None
        )
        supported = (
            self.phase == "place"
            and reading.support_force >= 0.4
            and abs(reading.clearance) <= 0.003
        )
        self._support_since = (
            (self._support_since if self._support_since is not None else reading.time)
            if supported
            else None
        )

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        self._check_tick(now, observed_wrists)
        if observation is None:
            raise ValueError("Missing selected tin observation")
        self._monitor(now, observation)
        if (
            self.done
            or self.waiting
            or (self.index >= 0 and now < self.reference_end + self.settle_seconds)
        ):
            return None
        if self.phase == "reach":
            # The last foot transfer can keep moving the wrist above
            # the rim. Give it a bounded settling window without
            # changing the entry band or pausing contact checks.
            if (
                not self.grasp.station.counter
                and not self.grasp.sideways
                and not settled
                and now < self.reference_end + self.settle_seconds + 0.32
            ):
                return None
            correction = self._align(now, observed_wrists, observation)
            if correction is not None:
                return correction
        elif self.phase == "lower":
            if self._rim:
                return self._approach_rim(now, observed_wrists, observation)
            correction = self._check_entry(now, observed_wrists, observation)
            if correction is not None:
                return correction
        elif self.phase == "close":
            if self._held_since is None:
                raise ValueError("Weak tin grip before lift. Need 6 N on both fingers")
            if observation.time - self._held_since < 0.15:
                # A 50 Hz control tick may skip a capture. Gather a fresh
                # window at rest without closing further or starting lift.
                if now >= self.reference_end + self.settle_seconds + 0.6:
                    raise ValueError("Cannot verify 150 ms of continuous pinch before lift")
                return None
        elif self.phase == "lift" and self.destination is None:
            if observation.clearance < 0.025 or observation.support_force > 0.4:
                raise ValueError("Pinch did not lift the tin 25 mm clear of the table")
            self.waiting = True
            return None
        elif self.phase == "move":
            # Use achieved lift before descending. The loaded arm can
            # track substantially lower after a deep approach.
            assert self.destination is not None
            outward = self.destination[0] != self.pickup[0]
            if outward or self._right_table_pinch:
                # Slow the final descent above the support. A deep right
                # reach can strike the table even when returning in place.
                # The left wrist tracks lower under load.
                if self.tin.hand == LEFT.hand:
                    self._final_depth = 0.005 - float(
                        np.clip(0.078 - observation.clearance, 0, 0.024)
                    )
                    self._lowering = self._final_depth - 0.022
                else:
                    self._final_depth = 0.0
                    self._lowering = -0.017
        elif self.phase == "place":
            assert self.destination is not None
            if self.place_here and (update := self._descend(now, observation)):
                return update
            delta = np.asarray(observation.object_position) - self.destination
            if np.linalg.norm(delta[:2]) > PLACEMENT_TOLERANCE:
                raise ValueError("Tin missed the selected spot. Holding the grasp")
            if self._final_depth is not None:
                depth, self._final_depth = self._final_depth, None
                if observation.support_force < 0.15 and observation.clearance > 0.001:
                    self._lowering = depth
                    self._support_since = None
                    return self._update(now, 2.7, correction=True)
            if (
                not self.carried
                and 0.1 < observation.support_force < 0.8
                and abs(observation.clearance) <= 0.003
                and self._lowering < 0.007
            ):
                # A tilted rim may just graze the surface while the fingers
                # still carry most of the weight. Ease the load onto the table.
                self._lowering = min(0.008, self._lowering + 0.003)
                self._support_since = None
                return self._update(now, 0.65, correction=True)
            if self._support_since is None or observation.time - self._support_since < 0.12:
                # Close a residual gap progressively while maintaining the
                # pinch. Never open in the air or extend the reach endlessly.
                if (
                    observation.support_force < 0.15
                    and (
                        0.001 < observation.clearance <= 0.016
                        or (now > self.reference_end + 0.65 and 0 < observation.clearance <= 0.001)
                    )
                    and self._lowering < 0.009
                ):
                    self._lowering = min(
                        0.009, self._lowering + min(0.006, observation.clearance + 0.0015)
                    )
                    return self._update(now, 0.8, correction=True)
                if now > self.reference_end + 1.5:
                    raise ValueError("No sustained table support. Holding the grasp")
                return None
        elif self.phase == "release":
            if observation.robot_force is None or observation.support_force < 1:
                raise ValueError("Tin has not separated onto the table")
            # A relaxed wrist can leave just a few millimetres between the
            # rim and one pad, even at zero contact force. Centre once with
            # fully open fingers before lifting at the high counter.
            touching = observation.robot_force > 0.2
            if not self._centered and (touching or self._left_counter_landing):
                trim = self._open_trim(observed_wrists, self.tin.hand, observation)
                if trim is not None:
                    self._bias[:2] += trim
                    self._centered = True
                    return self._update(now, 0.8, correction=True)
            if touching:
                raise ValueError("Open fingers still touching the tin")
        self.index += 1
        if self.done:
            return None
        if self.phase == "lower" and not self.grasp.sideways and not self.grasp.station.counter:
            self._rim = "approach"
            self._bias[2] += RIM_CLEARANCE
            return self._update(now, 1.72)
        return self._update(now, self.stages[self.index].duration)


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
RIGHT = Tin("tin_1", "Tin 1", 1, -1.39)
LEFT = Tin("tin_2", "Tin 2", 0, -1.21)
TINS = {tin.name: tin for tin in (RIGHT, LEFT)}
