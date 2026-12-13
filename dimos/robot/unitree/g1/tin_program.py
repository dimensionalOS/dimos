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

from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE, Measurement, Station
from dimos.robot.unitree.g1.manipulation import (
    ObjectObservation,
    PoseProgram,
    PoseStage,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.tote_execution import TASK_COUNTER, TASK_OBJECT
from dimos.robot.unitree.g1.tote_walk import PickupSteps, PlantedFeet

EDGE = Station(np.array([-1.30, 0.714, 0.77]), -np.pi / 2)
AWAY = Station(EDGE.root + np.array([0.0, 0.32, 0.0]), EDGE.heading)
DIAMETER = 0.067
HEIGHT = 0.112
MIN_SLIDE = 0.055
PAD = (0.163, 0.0, 0.0)
PINCH = (0.158, 0.0, 0.0)
PLACEMENT_TOLERANCE = 0.025
# At rest the tracker stops 2–5 cm short of the torso reference. Centre
# the achieved stance in the measured wrist-entry band (0.698–0.753 m).
APPROACH = replace(EDGE, root=EDGE.root - [0.0, 0.012, 0.0])


@dataclass(frozen=True)
class TinSurface:
    """Reviewed flat parts of the apartment. Bounds exclude the sink and edges."""

    name: str
    x: tuple[float, float]
    y: tuple[float, float]
    height: float

    def contains(self, point: tuple[float, float, float]) -> bool:
        x, y, _ = point
        return self.x[0] <= x <= self.x[1] and self.y[0] <= y <= self.y[1]


# Keep a full tin radius, landing tolerance and additional margin from the lip.
TABLE = TinSurface("Sorting table", (-2.20, -0.26), (-0.44, 0.34), float(TASK_OBJECT[2]))
COUNTER = TinSurface("Kitchen counter", (-1.64, -0.18), (2.33, 2.85), float(TASK_COUNTER[2]))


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

    def _entry(self, neutral: KeypointPoses) -> tuple[KeypointPoses, KeypointPoses]:
        # Return to a fixed table frame on each stroke. Starting the next
        # reach from the leaning posture accumulates centimetres of drift.
        rotation = Rotation.from_euler("z", EDGE.heading)
        indices = [4, 5, 1]
        poses = rotation.apply(neutral.positions[indices]) + EDGE.root + [0.0, 0.02, 0.0]
        quats = (
            rotation * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)
        ).as_quat(scalar_first=True)
        rest = KeypointPoses(poses + np.array([0.0, 0.02, 0.0]), quats.copy())
        other = 1 - self.hand
        poses[other, 2] = 0.94
        poses[other, 1] += 0.019
        poses[self.hand, 2] = 1.06
        poses[self.hand, 1] += 0.006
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

    def landing_offset(self, z: float) -> FloatArray:
        # The left grip settles 4 cm farther onto the counter as the arm
        # lowers. Include that displacement in the offered point up front.
        return np.array([0.0, 0.04 if self.hand == 0 and z > COUNTER.height else 0.0])

    def pickup_reason(self, measurement: Measurement) -> str | None:
        x, y, _ = measurement.observation.object_position
        if abs(x - self.x) > 0.012 or abs(y - 0.17) > 0.012:
            return "Outside the measured pinch area"
        return self.blocked(measurement)

    def transfer(
        self, neutral: KeypointPoses, position: tuple[float, float, float]
    ) -> "TinTransfer":
        """Plan in the same measured table frame as the slide."""
        raised, rest = self._entry(neutral)
        poses, quats = raised.positions.copy(), raised.orientations.copy()
        hand, other = self.hand, 1 - self.hand
        stages = [PoseStage("raise", raised, 3.0, 1)]

        def add(phase: str, duration: float, opened: bool) -> None:
            stages.append(
                PoseStage(phase, KeypointPoses(poses.copy(), quats.copy()), duration, float(opened))
            )

        # The fingertips span 91 mm open around the 67 mm can. Approach
        # along the top with the lateral finger axis across the cylinder.
        # These are measured reference offsets for the asymmetric tracker
        # response of each arm. The physical alignment is checked below.
        wrist = Rotation.from_euler("ZY", [-90, 54], degrees=True)
        offset = (0.016, -0.016, 0.050) if hand else (-0.019, -0.031, 0.015)
        poses[hand] = np.asarray(position) + offset - wrist.apply(PINCH)
        quats[hand] = wrist.as_quat(scalar_first=True)
        poses[other, 1] -= 0.10
        poses[2, 1] -= 0.19 if hand else 0.162
        quats[2] = Rotation.from_euler("ZY", [-90, 10], degrees=True).as_quat(scalar_first=True)
        above = np.array([0.005, 0.005, 0.124] if hand else [-0.026, -0.001, 0.119])
        poses[hand] += above
        add("reach", 4.0, True)
        poses[hand] -= above
        add("lower", 2.4, True)
        add("close", 1.8, False)
        # Counter pitch of the left hand under load. Rotate about the
        # contact rather than swinging the arm about the wrist.
        loaded = wrist if hand else Rotation.from_euler("x", -4, degrees=True) * wrist
        pivot = 0.8 * (wrist.apply(PINCH) - loaded.apply(PINCH))
        poses[hand] += pivot + np.array([0.0, 0.0, 0.089])
        quats[hand] = loaded.as_quat(scalar_first=True)
        add("lift", 2.2, False)
        # The operator chooses the horizontal motion after verifying lift.
        add("move", 2.2, False)
        poses[hand] -= pivot + np.array([0.0, 0.0, 0.089])
        quats[hand] = wrist.as_quat(scalar_first=True)
        add("place", 2.4, False)
        add("release", 1.5, True)
        poses[hand, 2] += 0.127
        add("retract", 2.7, True)
        stages.extend((PoseStage("return", raised, 3.8, 1), PoseStage("align", rest, 3.0, 1)))
        return TinTransfer(tuple(stages), self, position)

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


class TinTransfer(PoseProgram):
    """Monitor a single-handed grip through stationary placement or operator travel."""

    def __init__(
        self, stages: tuple[PoseStage, ...], tin: Tin, position: tuple[float, float, float]
    ) -> None:
        super().__init__(stages, settle_seconds=0.42)
        self.tin = tin
        self.pickup = position
        self.carried = False
        self._rise = 0.0
        self._adjustments = 0
        self._level = Rotation.identity()
        self._trim = np.zeros(3)
        self.destination: FloatArray | None = None
        self._bias = np.zeros(3)
        self._support_since: float | None = None
        self._held_since: float | None = None
        self._lowering = 0.0
        self._final_depth: float | None = None
        self._adjusted_reach = False
        self._adjusted_entry = False
        self._centered = False
        self._last_capture: float | None = None
        # A late step during descent can move the wrist by more than
        # the finger clearance. Finish the step above the rim and retain it.
        self._approach = PickupSteps(heel_offset=0.048, height=0.104)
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

    def drive(
        self, anchor: GlobalReference, sample: Measurement, command: FloatArray, dt: float
    ) -> FloatArray:
        """Transport the current pinch with the walking anchor, keeping the tin upright."""
        obs = sample.observation
        assert obs.object_orientation is not None
        rotation = sample.frame.rotation * anchor.rotation
        # The higher counter needs clearance before approaching its lip.
        above_table = 0.13
        extra = 0.28 if self.tin.hand else 0.13
        height = above_table + extra * float(np.clip((obs.object_position[1] - 1.05) / 0.65, 0, 1))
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
        error = rotation.inv().apply([up[1], -up[0], 0])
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
        pitch = 7 if hand == LEFT.hand else 10
        torso = Rotation.from_quat(quat[2], scalar_first=True)
        quat[2] = (torso * Rotation.from_euler("y", -pitch * fraction, degrees=True)).as_quat(
            scalar_first=True
        )
        if hand == LEFT.hand:
            pos[2] += torso.apply([-0.015 * fraction, 0, 0])
        wrist = Rotation.from_quat(quat[hand], scalar_first=True)
        quat[hand] = (Rotation.from_rotvec(trim - self._trim) * wrist).as_quat(scalar_first=True)
        self._trim = trim
        anchor.set_three_point(pos, quat)
        velocity = command.copy()
        limit = 0.06 if self._rise < 0.09 else 0.14
        velocity[:2] *= limit / max(limit, float(np.linalg.norm(command[:2])))
        velocity[2] = np.clip(velocity[2], -0.20, 0.20)
        # Limit the walking anchor at the two facing worktops. Keep turns,
        # sideways travel and backing out available right up to either lip.
        origin = sample.frame.rotation.apply(anchor.position) + sample.frame.origin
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

    def land(self, previous: KeypointPoses, neutral: KeypointPoses, goal: FloatArray) -> None:
        """Plan a fresh descent from the walking wrists, with no return to the pickup."""
        if not self.carried or not self.waiting or self.destination is not None:
            raise ValueError("No suspended tin to place")
        indices = [4, 5, 1]
        hold = KeypointPoses(previous.positions[indices], previous.orientations[indices])
        heading = Rotation.from_quat(hold.orientations[2], scalar_first=True).as_euler("xyz")[2]
        yaw = Rotation.from_euler("z", heading)
        root = hold.positions[2].copy()
        root[2] = EDGE.root[2]
        # Draw back from the high lip before lowering the extended left
        # hand. At the approach stance the open fingers meet the counter.
        if self.tin.hand == LEFT.hand and goal[2] > COUNTER.height:
            root -= yaw.apply([0.14, 0, 0])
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
        if obs.clearance > 0.008:
            shift[:2] = -np.clip(
                delta[:2] + self.tin.landing_offset(self.destination[2]), -0.014, 0.014
            )
            assert obs.object_orientation is not None
            up = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[:, 2]
            tilt = np.clip(np.array([up[1], -up[0], 0]) * 0.8, -0.065, 0.065)
            self._level = Rotation.from_rotvec(tilt) * self._level
        if (
            self.tin.hand == LEFT.hand
            and self.destination[2] > COUNTER.height
            and obs.clearance < 0.048
        ):
            shift[2] = -max(0.0015, obs.clearance * 0.56 + 0.0007)
        else:
            shift[2] = -min(0.033, max(0.002, obs.clearance * 1.18 + 0.0015))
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

    def _align(
        self, now: float, wrists: KeypointPoses, reading: ObjectObservation
    ) -> ReferenceUpdate | None:
        hand = self.tin.hand
        rotation = Rotation.from_quat(wrists.orientations[hand], scalar_first=True)
        pad = wrists.positions[hand] + rotation.apply(PINCH)
        x, y, z = pad - self.pickup
        # After a previous pickup the feet can finish closer to the table.
        # The left pad then lands short and to the right of the rim. Trim
        # the approach before entry, bounded by the open finger margin.
        if hand == LEFT.hand and -0.018 <= x < -0.010 and -0.010 <= y <= 0:
            # At the initial stance the left palm descends into the near
            # rim unless the measured approach is pulled back before entry.
            self._bias[1] = 0.023
        elif hand == LEFT.hand and -0.029 <= x < -0.010 and 0.010 < y <= 0.028:
            self._bias[:2] = (min(0.012, 0.32 * (0.007 - x)), max(-0.012, -0.75 * (y - 0.009)))
        elif (
            hand == LEFT.hand
            and not self._adjusted_reach
            and (x < -0.018 or y > 0.028)
            and -0.036 <= x <= 0.018
            and -0.010 <= y <= 0.035
            and 0.110 <= z <= 0.155
            and reading.robot_force is not None
            and 0 <= reading.robot_force < 0.15
            and 1 <= reading.support_force <= 2.7
            and abs(reading.clearance) <= 0.003
            and np.linalg.norm(np.asarray(reading.object_position) - self.pickup) <= 0.003
        ):
            # One horizontal trim above the rim. Keep both feet planted and
            # fingers open, then remeasure against the original entry band.
            trim = np.array([-x, 0.008 - y])
            trim *= min(0.75, 0.022 / np.linalg.norm(trim))
            target = self.stages[self.index].target
            pos = target.positions.copy()
            pos[hand, :2] += trim
            self._adjusted_reach = True
            duration = 0.96
            self.reference_end = now + duration
            return ReferenceUpdate(
                KeypointPoses(pos, target.orientations),
                duration,
                correction=True,
                walk=self._stance,
            )
        elif abs(x) > 0.018:
            raise ValueError(
                f"Wrist outside the entry band by the rim ({x * 1000:.0f} mm sideways)"
            )
        if abs(y) > 0.028 or not 0.098 <= z <= 0.16:
            raise ValueError(
                f"Wrist outside the entry band by the rim ({y * 1000:.0f} mm depth, {z * 1000:.0f} mm high)"
            )
        return None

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
        if self.carried:
            if self.phase == "retract":
                if self.destination is not None and self.destination[2] > COUNTER.height:
                    # At shoulder height a vertical raise alone swings the
                    # open fingers sideways. Withdraw along the tool axis.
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
        return KeypointPoses(pos, base.orientations)

    def _check_entry(
        self, now: float, wrists: KeypointPoses, reading: ObjectObservation
    ) -> ReferenceUpdate | None:
        hand = self.tin.hand
        rotation = Rotation.from_quat(wrists.orientations[hand], scalar_first=True)
        delta = np.asarray(reading.object_position) - wrists.positions[hand]
        x, side, _ = rotation.inv().apply(delta)
        if abs(side) > 0.011 or not 0.170 <= x <= 0.198:
            raise ValueError(f"Pinch off centre by {side * 1000:.0f} mm at {x * 1000:.0f} mm reach")

        # A shallow left grip can tip the tin under load even when the
        # centre lies between the fingers. Measure depth perpendicular to
        # the table edge. The right arm's response differs.
        across, short, _ = rotation.apply(PINCH) - delta
        if hand != LEFT.hand or short <= 0.018:
            return None
        if (
            self._adjusted_entry
            or short > 0.029
            or abs(across) > 0.012
            or reading.robot_force is None
            or not 0 <= reading.robot_force < 0.15
            or not 1.0 <= reading.support_force <= 2.7
            or abs(reading.clearance) > 0.003
        ):
            raise ValueError(f"Left grip {short * 1000:.0f} mm short. Cannot centre before closing")
        # Keep the feet planted and fingers open for one horizontal trim.
        # The next settled reading must pass both geometry tests again.
        self._bias[:2] += (-0.65 * across, 0.008 - short)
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
            correction = self._align(now, observed_wrists, observation)
            if correction is not None:
                return correction
        elif self.phase == "lower":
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
            if self.destination[0] != self.pickup[0]:
                # Break the outward descent above the support to limit
                # touchdown speed. The left wrist tracks lower under load.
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
            if self.carried and (update := self._descend(now, observation)):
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
            if observation.robot_force > 0.2:
                # The wrist may relax onto one side of the upright cylinder
                # after opening. Centre the open fingers before withdrawing.
                hand = self.tin.hand
                axis = Rotation.from_quat(
                    observed_wrists.orientations[hand], scalar_first=True
                ).as_matrix()[:, 1]
                offset = float(
                    (np.asarray(observation.object_position) - observed_wrists.positions[hand])
                    @ axis
                )
                if (
                    self._centered
                    or observation.finger_forces[hand] > 0.2
                    or observation.robot_force > 3
                    or not 0.006 < abs(offset) <= 0.020
                ):
                    raise ValueError("Open fingers still touching the tin")
                self._bias[:2] += axis[:2] * np.clip(offset, -0.012, 0.012)
                self._centered = True
                return self._update(now, 0.8, correction=True)
        self.index += 1
        if self.done:
            return None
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
RIGHT = Tin("tin_1", "Right tin", 1, -1.39)
LEFT = Tin("tin_2", "Left tin", 0, -1.21)
TINS = {tin.name: tin for tin in (RIGHT, LEFT)}
