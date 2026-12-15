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

"""One-handed clearing of the two measured tins at the long kitchen table edge.

The Global tracker owns all motion. Its finite reference clock does not judge
the result. This binding separately requires fresh contact, displacement,
settled support, an undisturbed neighbour and cleared hands.
"""

from dataclasses import dataclass, replace
from pathlib import Path
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_walk import AisleWalk, WalkPhase
from dimos.robot.unitree.g1.kitchen_workspace import (
    COUNTER,
    MAX_AGE,
    MAX_SAMPLE_GAP,
    TABLE,
    HoldState,
    Measurement,
    Separation,
    Station,
)
from dimos.robot.unitree.g1.manipulation import (
    PoseProgram,
    PoseStage,
    ProgramExecution,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.tin_program import (
    AWAY,
    DIAMETER,
    EDGE,
    HEIGHT,
    LEFT,
    MIN_SLIDE,
    PLACEMENT_TOLERANCE,
    RIGHT,
    TINS,
    Tin,
    TinGrasp,
    TinTransfer,
)
from dimos.robot.unitree.g1.tote_execution import TASK_OBJECT
from dimos.robot.unitree.g1.tote_walk import PickupSteps
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult, Possession

_APPROACH_DEPTH = (-0.039, 0.016)
_APPROACH_HEADING = 0.083


def _tilted(m: Measurement, degrees: float, sideways: bool = False) -> bool:
    q = m.observation.object_orientation
    if q is None:
        return True
    z = Rotation.from_quat(q, scalar_first=True).as_matrix()[2, 2]
    return bool(
        abs(z) > np.sin(np.deg2rad(degrees)) if sideways else z < np.cos(np.deg2rad(degrees))
    )


def _supported(m: Measurement) -> bool:
    obs = m.observation
    return (
        1.0 <= obs.support_force <= 2.7 and m.speed < 0.02 and m.spin < 0.22 and m.robot_force < 0.2
    )


def _resting(m: Measurement) -> bool:
    return abs(m.observation.clearance) < 0.005 and _supported(m) and not _tilted(m, 3)


def _on_floor(m: Measurement) -> bool:
    # Clearance is the *lowest* point relative to the table, including tilt.
    # An object on its side is supported by the floor at apartment z=0.
    return abs(m.observation.clearance + float(TASK_OBJECT[2])) < 0.005


def _drop_site(m: Measurement) -> str | None:
    """Identify support geometry separately from eligibility for a new grasp."""
    if _on_floor(m):
        return "floor"
    obs = m.observation
    if obs.object_position[1] > 1.65:
        # A tin can roll outside the reviewed landing patch. There the
        # measurement still reports height relative to the sorting table.
        gap = obs.clearance
        if not COUNTER.contains(obs.object_position):
            gap -= COUNTER.height - TABLE.height
        if abs(gap) < 0.005:
            return "counter"
        # A detached cylinder can settle below the counter lip (e.g. in
        # the sink). It cannot be picked there, but it no longer occupies
        # the hand. As for a floor drop, require continuous world support
        # and separation before freeing the other work area.
        if (
            not COUNTER.contains(obs.object_position)
            and obs.object_position[1] >= COUNTER.y[0]
            and gap < -0.005
        ):
            return "lower surface outside the work area"
    if TABLE.contains(obs.object_position) and abs(obs.clearance) < 0.005 and _tilted(m, 80):
        return "table"
    return None


def _clear_of_stance(m: Measurement) -> bool:
    # Cover the full approach and back-away corridor, including lateral
    # entry error. A dropped object in the footpath must still block a step.
    x, y, _ = m.observation.object_position
    return abs(x - float(EDGE.root[0])) > 0.80 or y < 0.0 or y > 1.65


def _detached(m: Measurement) -> bool:
    """A distant cylinder can roll slowly while the local grasp is clear."""
    if m.robot_force > 0:
        return False
    if _clear_of_stance(m) and _tilted(m, 80):
        # Bound both centre and rim speeds. A cylinder rolling at 14 mm/s
        # already exceeds the angular limit for an upright placement.
        return (
            1.0 <= m.observation.support_force <= 2.7 and max(m.speed, m.spin * DIAMETER / 2) < 0.02
        )
    return _supported(m)


def _slide_reason(m: Measurement) -> str | None:
    if _on_floor(m):
        return "On the floor, out of reach"
    if _drop_site(m):
        return "Sliding requires an upright tin in the sorting strip"
    return None


def _obstacle(m: Measurement, point: FloatArray, *, start: FloatArray | None = None) -> str | None:
    if m.neighbors is None:
        return "Waiting for the surrounding objects"
    for body in m.neighbors:
        nearest = point[:2]
        if start is not None:
            segment = point[:2] - start
            length2 = float(segment @ segment)
            if length2 > 0:
                along = float((np.asarray(body.position[:2]) - start) @ segment) / length2
                nearest = start + np.clip(along, 0.0, 1.0) * segment
        if np.linalg.norm(nearest - body.position[:2]) < body.radius_m + 0.096:
            return f"Move clear of {body.name.replace('_', ' ')}"
    return None


@dataclass(frozen=True)
class _Landing:
    target: str
    surface: str
    point: FloatArray
    reason: str | None


def _landings(
    m: Measurement,
    tin: Tin,
    sideways: bool = False,
    preview: FloatArray | None = None,
    *,
    adjust: bool = False,
) -> tuple[_Landing, ...]:
    """The centre comes first. Each choice names an exact point on the observed surface."""
    x, y, _ = m.observation.object_position
    surface = COUNTER if y > 1.4 else TABLE
    # Name the actual patch. A delayed click cannot mean a new destination.
    z = surface.height + (DIAMETER if sideways else HEIGHT) / 2
    dx, dy = tin.landing_offset(z, sideways=sideways)
    # Pelvis sway can cross a 20 mm grid boundary between preview and
    # confirmation. Keep that exact world point inside a 16 mm radius,
    # within the placement tolerance. Recheck support and clutter below.
    centre = np.asarray([x + dx, y + dy, z])
    if preview is not None and np.linalg.norm(centre - preview) <= 0.016:
        centre = preview
    ix, iy = round(centre[0] * 50), round(centre[1] * 50)
    point = np.array([ix / 50, iy / 50, z])
    key = f"{tin.name}/here/{ix}/{iy}"
    reason = None
    if not surface.contains(m.observation.object_position) or not surface.contains(
        (point[0], point[1], z)
    ):
        reason = f"Move the tin over the {surface.name.lower()}"
    elif m.speed > 0.065 or m.spin > 0.5 or _tilted(m, 6, sideways):
        reason = "Let the tin settle before placing"
    elif not 0.012 <= m.observation.clearance <= 0.21:
        reason = "Waiting for carrying height"
    else:
        reason = _obstacle(m, point)
    default = _Landing(key, surface.name, point, reason)
    if not adjust or sideways or surface is not COUNTER or reason or m.observation.clearance < 0.05:
        return (default,)

    # Move along the counter edge only. The arm needs the original
    # clearance over the lip and 5 mm of margin inside the descent gate.
    start = np.asarray(m.observation.object_position)[:2]
    choices = [default]
    for column in (ix + 2, ix - 2):
        spot = np.array([column / 50, iy / 50, z])
        blocked = None
        if not surface.contains((spot[0], spot[1], z)):
            blocked = "Too close to the counter edge"
        elif np.linalg.norm(spot[:2] - start) > 0.060:
            blocked = "Move the tin closer to this spot"
        else:
            blocked = _obstacle(m, spot, start=start)
        # A previous centre must not become a side choice after driving.
        choices.append(_Landing(f"{key}/to/{column}", surface.name, spot, blocked))
    return tuple(choices)


def _counter_walk(grasp: TinGrasp, sample: Measurement, now: float) -> AisleWalk:
    """Bind the hand lane once, using the same geometry for preview and departure."""
    tin = grasp.tin
    # The left arm approaches the lip lower. Its braking step settles
    # farther behind the walking anchor. Allow for that lost reach, then
    # check the measured patch at rest before making any placement offer.
    reach = 0.390 if tin.hand == RIGHT.hand else 0.378
    root = grasp.station.root.copy()
    root[1] = COUNTER.y[0] + 0.044 - reach
    goal = Station(root, np.pi / 2, counter=True)
    # The high right reach needs a shorter braking distance. Stopping
    # at full speed can walk the cylinder off the pads after arrival.
    brake = 1.25 if tin.hand == LEFT.hand else 0.78
    if _obstacle(sample, _counter_patch(tin, goal)):
        # Room for one extra hand width on the outside of this lane.
        # Move the stance, never sweep a held object across the other one.
        shift = np.array([-tin.direction * 0.09, 0.0, 0.0])
        alternate = Station(root + shift, goal.heading, counter=True)
        patch = _counter_patch(tin, alternate)
        if COUNTER.contains((patch[0], patch[1], patch[2]), margin=0.04) and not _obstacle(
            sample, patch
        ):
            return AisleWalk(alternate, now, braking_time=brake, shift_lane=True)
    return AisleWalk(goal, now, braking_time=brake)


def _counter_patch(tin: Tin, destination: Station) -> FloatArray:
    """Preview the hand's side of the counter. Verify the actual patch on arrival."""
    # The half-turn mirrors the grasp across the starting lane. Reserve a
    # hand's width to either side, leaving room for the second cylinder.
    x = destination.root[0] - tin.direction * 0.10
    return np.array([x, COUNTER.y[0] + 0.07, COUNTER.height + HEIGHT / 2])


def _alignment(
    root: FloatArray, quat: FloatArray, station: Station = EDGE, *, margin: float = 0.0
) -> str | None:
    _, angle = station.errors(root, quat)
    forward, lateral, _ = Rotation.from_euler("z", station.heading).inv().apply(root - station.root)
    offset = abs(lateral)
    if angle > _APPROACH_HEADING:
        return f"Line up at the tins first. Heading error {np.degrees(angle):.1f}°"
    if offset > 0.037:
        return f"Line up at the tins first. Sideways offset {offset * 100:.1f} cm"
    lower, upper = _APPROACH_DEPTH[0] + margin, _APPROACH_DEPTH[1] - margin
    if not lower <= forward <= upper:
        depth = float(np.clip(forward, lower, upper) - forward)
        direction = "far from" if depth > 0 else "close to"
        miss = f"{abs(depth) * 1000:.1f}" if abs(depth) >= 0.0001 else "<0.1"
        return f"Line up at the tins first. {miss} mm too {direction} the edge"
    return None


def _approach_reason(grasp: TinGrasp, root: FloatArray, quat: FloatArray) -> str | None:
    station = grasp.station
    distance, angle = station.errors(root, quat)
    surface = COUNTER if station.counter else TABLE
    if not (1.39 <= root[1] <= 2.03 if station.counter else 0.63 <= root[1] <= 1.31):
        return f"Drive to the {surface.name.lower()} first"
    if distance > 0.55:
        return f"Move closer to the {surface.name.lower()} marker"
    if angle > 0.81:
        return station.guidance(quat)
    return None


class _LineUp(PoseProgram):
    """Correct a small stance miss once, with both hands clear of the table."""

    def __init__(self, stages: tuple[PoseStage, ...], station: Station) -> None:
        super().__init__(stages, settle_seconds=0.85)
        self.station = station
        self._corrected = False
        self._stepped = False
        self.approach = PickupSteps(heel_offset=0.017, height=0.102)

    def correct(self, now: float, pose: KeypointPoses) -> ReferenceUpdate | None:
        if self.phase != "align" or now < self.reference_end + self.settle_seconds:
            return None
        root, quat = pose.positions[0], pose.orientations[0]
        if self.station.alignment(root, quat):
            return None
        goal = self.stages[-1].target
        if np.max(np.linalg.norm(pose.positions[4:6] - goal.positions[:2], axis=1)) > 0.11:
            return None
        # A torso inside the pickup band can still be standing on one
        # toe. With the wrists folded, let the trailing foot catch up
        # before the arm raise shifts the weight onto the other foot.
        if not self.station.counter and not self._stepped:
            try:
                distance = self.approach.stance(goal).approach_distance(pose.positions[2:4])
            except ValueError:
                # The last step may still be landing. Check once more at
                # rest. A persistent miss must fail the action at completion.
                self.settle_seconds = 1.4
                return None
            if distance > 0.035:
                self._stepped = True
                self.reference_end = now + 3.0
                return ReferenceUpdate(goal, 3.0, correction=True, walk=self.approach)
        # At the boundary, a fraction of a millimetre of residual sway
        # can invalidate Pick between two consecutive receipts. Aim inside
        # the band. The final placement and pickup checks stay unchanged.
        if not _alignment(root, quat, self.station, margin=0.002):
            return None
        if self._corrected:
            # The last weight transfer can still be in progress. Hold the
            # same target for one final check, bounded from its end time.
            # A persistent miss must fail the original entry checks.
            self.settle_seconds = 1.4
            return None
        # The sparse tracker can settle just short of the stance. Repeating
        # the nominal wrist/torso target leaves the same error indefinitely.
        # Move the folded pose toward the centre of the depth band. Keep
        # the original entry checks and never command the reach here.
        yaw = Rotation.from_euler("z", self.station.heading)
        forward, lateral, _ = yaw.inv().apply(self.station.root - root)
        if abs(self.station.turn(quat)) > _APPROACH_HEADING:
            return None
        delta = np.array([forward + sum(_APPROACH_DEPTH) / 2, lateral, 0.0])
        delta *= min(0.8, 0.026 / max(float(np.linalg.norm(delta)), 1e-6))
        self._corrected = True
        self.reference_end = now + 1.3
        target = KeypointPoses(goal.positions + yaw.apply(delta), goal.orientations)
        return ReferenceUpdate(target, 1.3, correction=True)


class TinActions:
    """Bind the two hands to observed tins, with one active physical outcome."""

    def __init__(self) -> None:
        self.digest = digest(Path(__file__).with_name("tin_program.py"))
        self.revision = uuid.uuid4().hex
        self.latest: dict[str, Measurement] = {}
        self.capture: dict[str, float] = {}
        self.invalid: dict[str, str] = {}
        self.settled: dict[str, float] = {}
        self._separation = Separation()
        self.execution: ProgramExecution | None = None
        self.current: ActionResult | None = None
        self.state = "ready"
        self.selected: Tin | None = None
        self.initial: dict[str, Measurement] = {}
        self.touched = False
        self.problem: str | None = None
        self.station = EDGE
        self.possession: Possession | None = None
        self.commanded_finger_m: float | None = None
        self.measured_finger_m: float | None = None
        self._selection: dict[str, TinGrasp] = {}
        self._preview: FloatArray | None = None
        self.walk: AisleWalk | None = None
        self._arrived_patch: str | None = None
        self._shifted_lane = False

    def _evidence(
        self,
        state: HoldState,
        detail: str,
    ) -> Possession:
        assert self.selected and self.current
        tin = self.selected
        if self.transfer:
            method = self.transfer.grasp.method
        else:
            # Release and reset keeps the method recorded at pickup.
            assert self.current.action.verb == "recover" and self.possession
            method = self.possession.method
        return self.latest[tin.name].evidence(
            self.current,
            self.possession,
            state,
            detail,
            hand=tin.hand,
            method=method,
            commanded_finger_m=self.commanded_finger_m,
            measured_finger_m=self.measured_finger_m,
        )

    @property
    def _reset_tin(self) -> Tin | None:
        if self.state != "interrupted" or self.selected is None:
            return None
        if self.transfer or (self.current and self.current.action.verb == "recover"):
            return self.selected
        return None

    def _withdrawal_obstacle(self, tin: Tin, m: Measurement) -> str | None:
        # Recheck the open jaws in the landing frame, including on a second
        # recovery attempt. The original grasp can face the opposite way.
        transfer = self.transfer
        if transfer and (not transfer.carried or transfer.destination is None):
            return transfer.grasp.obstacle(m, m.observation.object_position)
        if transfer and transfer.phase in ("retract", "return", "align"):
            # Only a light contact on the open pad can be unloaded. A new
            # pinch or contact elsewhere needs to be diagnosed separately.
            if m.robot_force > m.pad_loads[tin.hand]:
                return f"{tin.label} touching the robot outside the selected fingers"
            if m.observation.finger_forces[tin.hand] > 0.2 or m.robot_force > 3:
                return f"{tin.label} still loaded between the fingers. Withdrawal blocked"
            if m.robot_force > 0 and _tilted(m, 4):
                return f"{tin.label} tilted past 4° against the hand. Withdrawal blocked"
        grasp = TinGrasp(tin, self.station, False, 0.0)
        return grasp.obstacle(m, m.observation.object_position)

    def _under_grip(self, name: str, m: Measurement) -> bool:
        tin = self._reset_tin
        if tin is None or tin.name != name or (self.execution and self.execution.running):
            return False
        return (
            abs(m.observation.clearance) < 0.003
            and 1 <= m.observation.support_force <= 6
            and m.robot_force - m.pad_loads[tin.hand] <= 0.2
            and m.speed < 0.02
            and m.spin < 0.22
            and not _tilted(m, 4)
            and not self._withdrawal_obstacle(tin, m)
        )

    def observe(self, message: KitchenObject, now: float, wall: float) -> None:
        name, stamp = message.snapshot.entity, message.snapshot.ts
        if name not in TINS or stamp <= self.capture.get(name, -float("inf")):
            return
        gap = stamp - self.capture.get(name, stamp)
        self.capture[name] = stamp
        if gap > MAX_SAMPLE_GAP:
            self.settled.pop(name, None)
        try:
            age = wall - stamp
            if not -0.005 <= age <= MAX_AGE:
                raise ValueError("Tin capture clock is stale or ahead of the host")
            m = Measurement.cylinder(
                message, now - max(0.0, age), name, diameter=DIAMETER, height=HEIGHT
            )
            previous = self.latest.get(name)
            site = _drop_site(m)
            if previous is not None and site != _drop_site(previous):
                self.settled.pop(name, None)
            self.latest[name] = m
            self.invalid.pop(name, None)
            # Never count time in a supported pinch towards a detached drop.
            settled = _detached(m) if site else _resting(m)
            # A stopped pinch on the current counter can be opened in
            # place once the load settles. It is not a detached object.
            if not site or (site == "counter" and self.station.counter):
                settled = settled or self._under_grip(name, m)
            if settled:
                self.settled.setdefault(name, stamp)
            else:
                self.settled.pop(name, None)
            if self.execution and self.execution.running:
                if gap > MAX_AGE:
                    raise ValueError("Observation gap during the interaction")
                self._watch(name, m)
            elif self.state == "interrupted" and self.selected and self.selected.name == name:
                # Retire the grasp without issuing motion or changing its outcome.
                if not site and TABLE.contains(m.observation.object_position) and _resting(m):
                    site = "table"
                # An upright cylinder can land back on the table. Supported
                # contact inside a failed pinch is also stable, so measure
                # separation independently before retiring the grasp.
                if self._separation.observe(
                    stamp, gap, detached=bool(site) and _detached(m)
                ) and self._settled(name):
                    self.state = "ready"
                    self.revision = uuid.uuid4().hex
                    if self.possession and self.possession.state == "unconfirmed":
                        result = "dropped" if site == "floor" or _tilted(m, 3) else "resting"
                        detail = f"{self.possession.detail}. {self.selected.label} {result} on the {site}"
                        self.possession = self.possession.model_copy(
                            update={"state": "lost", "detail": detail}
                        )
                    self.selected = None
        except ValueError as exc:
            self.invalidate(name, str(exc))

    def invalidate(self, name: str, reason: str) -> None:
        """A missing or invalid observation breaks all continuous contact evidence."""
        if (
            name not in self.invalid
            and name in self.latest
            and not (self.execution and self.execution.running)
        ):
            self.revision = uuid.uuid4().hex
        if self.selected and self.selected.name == name:
            self._separation = Separation()
        self.settled.pop(name, None)
        if self.execution and self.execution.running:
            if (
                self.problem is None
                and self.possession
                and self.possession.state == "held"
                and self.transfer
            ):
                # Freeze the first failing observation before another capture
                # can replace it between the stream callback and control tick.
                self.possession = self._evidence("unconfirmed", reason)
            self.problem = self.problem or reason
        else:
            self.invalid[name] = reason

    def _watch(self, name: str, m: Measurement) -> None:
        start = self.initial[name]
        if (
            np.linalg.norm(start.frame.origin - m.frame.origin) > 1e-5
            or (start.frame.rotation.inv() * m.frame.rotation).magnitude() > 1e-5
        ):
            raise ValueError("Work frame changed during the interaction")
        active = self.selected is not None and name == self.selected.name
        transfer = self.transfer if active else None
        if not active and (site := _drop_site(start)):
            # Local clutter must stay put. A slow roll on another surface
            # doesn't move through this reach. Still monitor contact and support.
            clear = _clear_of_stance(m)
            if site == "table":
                at = np.asarray(m.observation.object_position)
                clear = bool(np.linalg.norm(at - start.observation.object_position) <= 0.004)
            if not (site == _drop_site(m) and _detached(m) and clear):
                raise ValueError(f"{TINS[name].label} no longer clear of the work area")
            return
        limit = 15 if transfer and transfer.carried and transfer.waiting else 8
        sideways = bool(transfer and transfer.grasp.sideways)
        if _tilted(m, limit, sideways):
            raise ValueError(f"{TINS[name].label} tipped past {limit}°")
        if transfer and transfer.phase == "lower" and _tilted(m, 3, sideways):
            raise ValueError(f"{TINS[name].label} tilted during entry")
        if not transfer and abs(m.observation.clearance) > 0.01:
            raise ValueError(f"{TINS[name].label} left the work surface")
        delta = np.asarray(m.observation.object_position) - start.observation.object_position
        if self.selected is None or not active:
            if m.robot_force > 0.2 or np.linalg.norm(delta) > 0.004:
                raise ValueError(f"Unexpected contact or motion at the {TINS[name].label.lower()}")
            return
        hand = self.selected.hand
        if m.robot_force - m.pad_loads[hand] > 0.2:
            raise ValueError("Tin contact outside the selected fingers")
        if self.current and self.current.action.verb == "recover":
            assert self.execution
            phase = self.execution.program.phase
            if blocked := self._withdrawal_obstacle(self.selected, m):
                raise ValueError(blocked)
            if phase == "prepare" and m.observation.support_force < 1:
                raise ValueError("Support changed before releasing the tin")
            if phase == "unload":
                if (
                    m.observation.finger_forces[hand] > 0.2
                    or m.robot_force > 3
                    or not 1 <= m.observation.support_force <= 6
                    or abs(m.observation.clearance) > 0.003
                    or np.linalg.norm(delta) > 0.004
                    or _tilted(m, 4)
                ):
                    raise ValueError("Cannot clear the open hand without moving the tin")
            elif m.robot_force > 0.2 and phase not in ("prepare", "release"):
                raise ValueError("Fingers still touching the tin during withdrawal")
            if np.linalg.norm(delta) > 0.015:
                raise ValueError("Tin shifted during recovery")
            return
        if m.pad_loads[hand] > 0.2:
            phases = (
                ("lower", "close", "lift", "move", "place", "release")
                if transfer
                else ("lower", "slide", "unload")
            )
            if not self.execution or self.execution.program.phase not in phases:
                if transfer and transfer.phase in ("retract", "return", "align"):
                    raise ValueError(
                        f"{self.selected.label} released. Finger contact during withdrawal"
                    )
                motion = "grasp" if transfer else "slide"
                raise ValueError(f"Unexpected finger contact outside the {motion}")
            self.touched = True
        if not self.touched:
            if sideways and transfer:
                # The first pad can start the cylinder moving just before
                # force crosses the contact threshold. Once the jaws start
                # closing, bound displacement from the actual entry point.
                if transfer.phase == "close":
                    if np.linalg.norm(delta[:2] - transfer.entry_shift) > 0.015:
                        raise ValueError("Cylinder rolled out of the open jaws")
                elif max(m.speed, m.spin * DIAMETER / 2) > 0.005 or np.linalg.norm(delta) > 0.065:
                    raise ValueError("Rolling cylinder left the tracked approach")
                if blocked := transfer.grasp.obstacle(m, m.observation.object_position):
                    raise ValueError(blocked)
            elif np.linalg.norm(delta) > 0.006:
                raise ValueError("Tin moved before finger contact")
        if transfer:
            if m.observation.support_force > 12:
                raise ValueError(
                    f"Support load {m.observation.support_force:.1f} N exceeded 12 N during {transfer.phase}"
                )
            if transfer.carried or (transfer.place_here and transfer.destination is not None):
                if transfer.waiting:
                    grip = m.observation.finger_forces[hand]
                    support = m.observation.support_force
                    if grip < 3:
                        raise ValueError(f"Grasp interrupted. Opposing grip {grip:.2f} N below 3 N")
                    if support > 0.4:
                        raise ValueError(
                            f"Grasp interrupted. Unexpected surface contact {support:.2f} N"
                        )
                if transfer.destination is not None:
                    if obstacle := _obstacle(m, transfer.destination):
                        raise ValueError(obstacle)
                    offset = (
                        np.asarray(m.observation.object_position)[:2] - transfer.destination[:2]
                    )
                    if np.linalg.norm(offset) > 0.065:
                        raise ValueError("Tin left the landing area")
                return
            if transfer.grasp.station.counter or sideways:
                if np.linalg.norm(delta[:2]) > 0.11 or not -0.004 <= delta[2] <= 0.17:
                    raise ValueError("Tin left the measured lift volume")
            elif (
                not -0.035 <= self.selected.direction * delta[0] <= 0.135
                or abs(delta[1]) > 0.045
                or not -0.004 <= delta[2] <= 0.125
            ):
                raise ValueError("Tin left the measured lift volume")
            if blocked := transfer.grasp.obstacle(m, transfer.pickup):
                raise ValueError(blocked)
        elif abs(delta[1]) > 0.05 or not -0.008 <= self.selected.direction * delta[0] <= 0.16:
            raise ValueError("Tin left the slide corridor")

    @property
    def transfer(self) -> TinTransfer | None:
        if self.execution and isinstance(self.execution.program, TinTransfer):
            return self.execution.program
        return None

    @property
    def carry(self) -> TinTransfer | None:
        transfer = self.transfer
        if (
            transfer
            and transfer.waiting
            and self.execution
            and self.execution.running
            and self.state == transfer.tin.held
        ):
            return transfer
        return None

    @property
    def drive_reason(self) -> str | None:
        if self.walk:
            return "Stop the walk before taking over"
        transfer = self.transfer
        if not (transfer and self.execution and self.execution.running):
            return None
        if transfer.waiting:
            return None
        if transfer.carried:
            return "Finish placing the tin before walking"
        if transfer.phase in ("close", "lift", "move", "place", "release"):
            return "Finish the tin transfer before walking"
        return None

    def fresh(self, now: float) -> Measurement:
        if self.execution and self.execution.running and self.problem:
            raise ValueError(self.problem)
        if self.invalid:
            raise ValueError(next(iter(self.invalid.values())))
        if len(self.latest) != 2:
            raise ValueError("Waiting for both tins")
        if any(not 0 <= now - m.observation.time <= MAX_AGE for m in self.latest.values()):
            raise ValueError("Tin measurements have expired")
        a, b = self.latest.values()
        if (
            np.linalg.norm(a.frame.origin - b.frame.origin) > 1e-5
            or (a.frame.rotation.inv() * b.frame.rotation).magnitude() > 1e-5
        ):
            raise ValueError("Tin measurements disagree about the work frame")
        return self.latest[self.selected.name if self.selected else RIGHT.name]

    def _settled(self, name: str) -> bool:
        return name in self.settled and self.capture[name] - self.settled[name] >= 0.45

    def _stable(self) -> bool:
        return all(self._settled(name) for name in TINS)

    def on_table(self, tin: Tin, now: float) -> bool:
        """A measured support relation, independent of reach and the requested skill."""
        sample = self.latest.get(tin.name)
        return (
            sample is not None
            and not self.invalid
            and 0 <= now - sample.observation.time <= MAX_AGE
            and self._settled(tin.name)
            and TABLE.contains(sample.observation.object_position)
            and abs(sample.observation.clearance) < 0.005
            and _supported(sample)
        )

    def upright_on_table(self, tin: Tin, now: float) -> bool:
        return self.on_table(tin, now) and not _tilted(self.latest[tin.name], 3)

    def context(
        self,
        now: float,
        root: FloatArray,
        quat: FloatArray,
        reason: str | None,
        *,
        aisle: bool = False,
    ) -> ActionContext:
        held = (
            self.transfer
            if self.transfer and self.transfer.waiting and self.state == self.transfer.tin.held
            else None
        )
        robot = orientation = None
        aligned = back = legacy = None
        choices: dict[str, TinGrasp] = {}
        try:
            frame = self.fresh(now).frame
            robot = frame.rotation.apply(root) + frame.origin
            turn = frame.rotation * Rotation.from_quat(quat, scalar_first=True)
            orientation = turn.as_quat(scalar_first=True)
            distance, angle = EDGE.errors(robot, orientation)
            for name, measurement in self.latest.items():
                if _on_floor(measurement) and not _clear_of_stance(measurement):
                    reason = reason or f"{TINS[name].label} on the floor in the approach path"
            reset = self._reset_tin
            if reset:
                sample = self.latest[reset.name]
                reason = reason or self._withdrawal_obstacle(reset, sample)
                outside = sample.robot_force - sample.pad_loads[reset.hand]
                if outside > 0.2:
                    reason = reason or (
                        f"{reset.label} has {outside:.1f} N contact outside the selected fingers. "
                        "Withdrawal blocked"
                    )
            if held:
                reading = self.latest[held.tin.name].observation
                if (
                    reading.finger_forces[held.tin.hand] < 3
                    or reading.clearance < 0.018
                    or reading.support_force > 0.4
                ):
                    reason = reason or "A suspended tin with opposing finger contact is required"
            elif not self._stable():
                if self.state == "interrupted":
                    for name, measurement in self.latest.items():
                        if site := _drop_site(measurement):
                            if not self._settled(name):
                                reason = reason or (
                                    f"Waiting for {TINS[name].label} to settle clear of the hand on the {site}"
                                )
                            continue
                        limit = 4 if reset and name == reset.name else 3
                        if _tilted(measurement, limit):
                            reason = reason or (
                                f"{TINS[name].label} tilted past {limit}°. "
                                "Cannot withdraw safely. Reset the simulation"
                            )
                            break
                reason = (
                    reason or "Wait for both tins to stand still, supported and clear of the hands"
                )
            # The fixed slide strip and the object-relative pinch have different
            # approach envelopes. A reach moves the pelvis toward its own station.
            leaning = held is not None or self._reset_tin is not None
            if abs(robot[2] - 0.77) > 0.10 or turn.as_matrix()[2, 2] < 0.94:
                reason = reason or "An upright stance is required"
            if leaning and not (held and held.carried):
                delta = (
                    Rotation.from_euler("z", self.station.heading)
                    .inv()
                    .apply(robot - self.station.root)
                )
                if (
                    abs(delta[1]) > 0.15
                    or not -0.06 <= delta[0] <= 0.224
                    or abs(self.station.turn(orientation)) > 0.32
                ):
                    reason = reason or "Moved outside the grasp area"
            if not leaning and angle <= 0.32 and robot[1] < 0.63:
                retreat = (EDGE.root[1] - robot[1]) * 100
                reason = (
                    reason or f"Too close to the table. Back up about {retreat:.0f} cm to line up"
                )
            if abs(robot[0] - EDGE.root[0]) > 0.43 or not 0.63 <= robot[1] <= 1.31 or angle > 0.81:
                legacy = f"Use the long edge. {EDGE.guidance(orientation)}"
            aligned = _alignment(robot, orientation)
            if distance > 0.19 or angle > 0.2:
                back = "Line up before stepping back"
        except ValueError as error:
            reason = reason or str(error)
        running = self.current and self.current.state == "running"
        offers: list[ActionOffer] = []
        state = self.state
        if held and self._arrived_patch:
            state = f"{state}_at_counter"

        def offer(
            verb: str,
            target: str,
            label: str,
            name: str,
            point: FloatArray | Station,
            blocked: str | None = None,
            *,
            requires: str | tuple[str, ...] = "ready",
            produces: str = "ready",
            method: str | None = None,
            via: Action | None = None,
            region: str | None = None,
        ) -> None:
            footprint = None
            if isinstance(point, Station):
                footprint = point.footprint
                point = point.floor
            allowed = (requires,) if isinstance(requires, str) else requires
            unavailable = reason or blocked
            if (
                verb == "place"
                and self.possession
                and self.possession.state in ("lost", "unconfirmed")
                and requires == TINS[self.possession.pickup.action.target].held
                and self.state != requires
            ):
                unavailable = self.possession.detail
            if running:
                unavailable = "An action is running"
            elif not unavailable and state not in allowed:
                if self.state == "interrupted":
                    unavailable = "Reset the stance first"
                elif held:
                    unavailable = "Set down the held tin first"
                else:
                    unavailable = "Pick up the matching tin first"
            offers.append(
                ActionOffer(
                    verb=verb,
                    target=target,
                    label=label,
                    object_name=name,
                    position=(float(point[0]), float(point[1]), float(point[2])),
                    distance_m=float(np.linalg.norm(robot[:2] - point[:2]))
                    if robot is not None
                    else None,
                    requires=allowed,
                    region=region,
                    footprint=footprint,
                    produces=produces,
                    method=method,
                    via=via,
                    reason=unavailable,
                )
            )

        if self.state == "interrupted":
            offer(
                "recover",
                "tins",
                "Release and reset" if self._reset_tin else "Reset stance",
                COUNTER.name if self.station.counter else TABLE.name,
                self.station,
                requires="interrupted",
            )
        for tin in TINS.values():
            obj = self.latest.get(tin.name)
            if obj:
                offer(
                    "slide",
                    tin.name,
                    "Slide right" if tin.hand else "Slide left",
                    tin.label,
                    np.asarray(obj.observation.object_position),
                    _slide_reason(obj) or legacy or tin.blocked(obj) or aligned,
                    method="Push sideways, withdraw and check both objects",
                )
        for tin in TINS.values():
            obj = self.latest.get(tin.name)
            if obj is None:
                continue
            plan = None
            blocked = approach_reason = None
            via = None
            visit = aisle and self.upright_on_table(tin, now)
            returning = False
            if robot is not None and orientation is not None and not held and not running:
                try:
                    if _on_floor(obj):
                        raise ValueError("On the floor, out of reach")
                    plan = TinGrasp.resolve(tin, obj, robot)
                    choices[tin.name] = plan
                    approach_reason = _approach_reason(plan, robot, orientation)
                    blocked = approach_reason or _alignment(robot, orientation, plan.station)
                    if visit and approach_reason and robot[1] > 1.63:
                        returning = True
                        approach_reason = AisleWalk(plan.station, now).departure(
                            obj, robot, orientation
                        )
                    # A recipe may repeat from a different worktop. Even if
                    # the first pickup is already in reach, declare its visit
                    # so every later return can be reviewed before running.
                    if (blocked or visit) and not approach_reason:
                        via = Action(verb="approach", target=tin.name)
                except ValueError as exc:
                    blocked = str(exc)
            offer(
                "pick",
                tin.name,
                "Pick up",
                tin.label,
                np.asarray(obj.observation.object_position),
                blocked,
                produces=tin.held,
                method=plan.method if plan else "Pinch across the cylinder and verify lift",
                via=via,
            )
            if plan and (
                visit or blocked or not np.allclose(plan.station.root, EDGE.root, atol=0.005)
            ):
                offer(
                    "approach",
                    tin.name,
                    "Walk back" if returning else "Line up",
                    tin.label,
                    plan.station,
                    approach_reason or ("Already in reach" if not (blocked or visit) else None),
                    requires=("ready", "at_counter") if visit else "ready",
                    method=(
                        "Cross the aisle and line up for this tin"
                        if returning
                        else "Check reach and line up only if needed"
                        if visit
                        else plan.method
                    ),
                )
            # Driving retires the pickup-relative offers. Keep the accepted
            # destination fixed in the recording throughout a descent.
            grasp = self.transfer
            if grasp and grasp.tin.name == tin.name and self.state == tin.held:
                tin = grasp.tin
            # Keep the counter a surface role while authoring. Cross only
            # from the matching table grasp. The selected patch is measured
            # and pinned on arrival, before Place can become available.
            transporting = held if held and held.tin.name == tin.name else None
            arrived = self._arrived_patch if transporting else None
            if visit or (
                aisle
                and transporting
                and not (transporting.grasp.sideways or transporting.grasp.station.counter)
            ):
                target = f"{tin.name}/counter"
                post = f"{tin.held}_at_counter"
                source = transporting.grasp if transporting else plan
                if source and robot is not None and orientation is not None and not arrived:
                    crossing = _counter_walk(source, obj, now)
                    if transporting and not running and self._shifted_lane != crossing.shift_lane:
                        # Reconfirm if another delivery changed the approach
                        # between reviewing the destination and setting off.
                        self._shifted_lane = crossing.shift_lane
                        self.revision = uuid.uuid4().hex
                    destination = crossing.goal
                    patch = _counter_patch(source.tin, destination)
                    obstacle = _obstacle(obj, patch)
                    if transporting and not obstacle:
                        obstacle = crossing.departure(obj, robot, orientation)
                    offer(
                        "navigate",
                        target,
                        "Walk to",
                        COUNTER.name,
                        destination,
                        obstacle,
                        requires=tin.held,
                        produces=post,
                        method="Back away, turn in the aisle and verify a clear landing over the counter",
                    )
                    offer(
                        "place",
                        target,
                        "Place on",
                        COUNTER.name,
                        patch,
                        "Walk to the counter with this tin first",
                        requires=post,
                        produces="at_counter",
                        via=Action(verb="navigate", target=target),
                        method="Lower onto the clear patch confirmed on arrival",
                    )
            if grasp and grasp.place_here and tin is grasp.tin and self.state == tin.held:
                landings = _landings(
                    obj,
                    tin,
                    grasp.grasp.sideways,
                    self._preview,
                    adjust=not (arrived or running or reason),
                )
                centre = landings[0]
                if not running and not reason and not centre.reason and not arrived:
                    self._preview = centre.point
                for spot in landings:
                    key, goal, blocked = spot.target, spot.point, spot.reason
                    if arrived and arrived != key:
                        blocked = (
                            "The tin moved away from the confirmed patch. Drive to select another"
                        )
                    if running and self.current and grasp.destination is not None:
                        key, goal = self.current.action.target, grasp.destination
                    offer(
                        "place",
                        f"{tin.name}/counter" if arrived else key,
                        "Place here",
                        spot.surface,
                        goal,
                        blocked,
                        requires=state if arrived else tin.held,
                        region=f"{tin.name}/here" if len(landings) > 1 else None,
                        produces="at_counter" if arrived else "ready",
                        method="Lower onto the selected spot and verify support before releasing",
                    )
                continue
            start = (
                grasp.pickup
                if grasp and tin is grasp.tin and self.state == tin.held
                else obj.observation.object_position
            )
            candidate = (
                grasp.grasp if grasp and tin is grasp.tin and self.state == tin.held else plan
            )
            # Preview the same hand-relative destination that would be
            # used after pickup, including when the tins traded places.
            if candidate:
                tin = candidate.tin
            blocked = candidate.obstacle(obj, start) if candidate else tin.sweep_reason(obj, start)
            for key, goal in tin.placements(start).items():
                if key.endswith("_out"):
                    if candidate and (candidate.station.counter or candidate.sideways):
                        continue
                    blocked = tin.sweep_reason(obj, start)
                    if not TABLE.contains((goal[0], goal[1], goal[2])):
                        blocked = "Outward spot is beyond the clear tabletop"
                elif candidate:
                    blocked = candidate.obstacle(obj, start)
                name = (
                    ("Right spot" if tin.hand else "Left spot")
                    if key.endswith("_out")
                    else "Pick-up spot"
                )
                offer(
                    "place",
                    key,
                    "Place back"
                    if candidate and (candidate.station.counter or candidate.sideways)
                    else "Place",
                    name,
                    goal,
                    blocked,
                    requires=tin.held,
                    method="Lower, release and verify support",
                )
        cleared = None
        if (
            not (running or reason)
            and self.state == "ready"
            and all(_resting(m) for m in self.latest.values())
            and not any(tin.in_strip(self.latest[tin.name]) for tin in TINS.values())
        ):
            status = (
                "Tins apart"
                if all(tin.apart(self.latest[tin.name]) for tin in TINS.values())
                else "Tins outside the starting strip"
            )
            cleared = status + (". Walk to another side of the table" if back else ". Back away")
        offer("approach", "tins", "Line up at tins", "Tins", EDGE, legacy or cleared)
        offer("step_back", "tins", "Back away", "Sorting table", AWAY, legacy or back)
        if held:
            # Keep region samples together and in spatial order, even
            # when a neighbour becomes blocked under the pointer.
            offers.sort(
                key=lambda item: (bool(item.reason) and not item.region, item.verb == "navigate")
            )
        elif not running and aligned:
            offers.sort(key=lambda item: item.verb not in ("approach", "recover"))
        elif (
            not running
            and self.state == "ready"
            and not any(o.verb == "slide" and not o.reason for o in offers)
        ):
            offers.sort(key=lambda item: item.verb != "step_back")
        if not held and not running and robot is not None:
            # Invalidate a confirmed selection if its hand, pose, or support
            # changed materially. Ignore small sensor noise between polls.
            if choices.keys() != self._selection.keys() or any(
                choice.tin.hand != self._selection[key].tin.hand
                or choice.sideways != self._selection[key].sideways
                or abs(choice.yaw - self._selection[key].yaw) > 0.04
                or np.linalg.norm(choice.station.root - self._selection[key].station.root) > 0.008
                for key, choice in choices.items()
            ):
                self.revision = uuid.uuid4().hex
                self._selection = choices
        detail = reason or cleared or "Slide a tin or pick it up with one hand"
        if legacy and not reason:
            # At the counter an unavailable pickup must not send the
            # operator across the room to line up for the tabletop slide.
            available = next((o for o in offers if not o.reason), None)
            if available:
                detail = available.method or available.label
            else:
                nearest = min(
                    (o for o in offers if o.verb == "pick"),
                    key=lambda o: o.distance_m if o.distance_m is not None else float("inf"),
                    default=None,
                )
                detail = (nearest.reason if nearest else None) or legacy
        if self.state == "interrupted" and self.current:
            detail = reason or self.current.detail
            if self.possession and self.possession.state == "unconfirmed":
                detail = reason or self.possession.detail
        if running or held:
            detail = self._detail()
        if self.walk and self.current:
            detail = self.current.detail
        elif held and held.place_here:
            hint = next(
                (o.reason for o in offers if o.verb == "place" and state in o.requires), None
            )
            if hint:
                detail = f"{held.tin.label} held · {hint}"
        possession = self.possession
        if possession and possession.state == "held" and self.transfer:
            if self.problem or now - self.latest[self.transfer.tin.name].observation.time > MAX_AGE:
                possession = self._evidence(
                    "unconfirmed", self.problem or "Tin measurements expired"
                )
            else:
                possession = self._evidence("held", self._detail())
        elif possession and self.current and self.current.id == possession.pickup.id and not reason:
            detail = possession.detail
        return ActionContext(
            revision=self.revision,
            frame_id="apartment",
            source="simulator_truth",
            candidate_name="Tabletop tins",
            candidate_sha256=self.digest,
            state=state,
            drive_reason=self.drive_reason,
            age_s=max(
                (max(0.0, now - m.observation.time) for m in self.latest.values()), default=None
            ),
            detail=detail,
            offers=tuple(offers),
            current=self.current,
            possession=possession,
        )

    def plan_walk(self, action: Action, actual: KeypointPoses, now: float) -> AisleWalk | None:
        """Resolve only explicit travel. A normal Pick never walks across the room."""
        if action.verb == "navigate":
            held = self.carry
            if (
                not held
                or action.target != f"{held.tin.name}/counter"
                or held.grasp.sideways
                or held.grasp.station.counter
            ):
                raise ValueError("A verified upright table pickup is required")
            name = held.tin.name
            walk = _counter_walk(held.grasp, self.latest[name], now)
            if issue := _obstacle(self.latest[name], _counter_patch(held.tin, walk.goal)):
                raise ValueError(issue)
        elif action.verb == "approach" and action.target in self._selection:
            name = action.target
            if not self.upright_on_table(TINS[name], now):
                return None
            # Stop over the last half-step. Cutting a full stride at the
            # table can leave one foot unsettled under the next reach.
            walk = AisleWalk(self._selection[name].station, now, braking_time=0.38)
        else:
            return None
        pose = self.fresh(now).frame.task(actual)
        root, quat = pose.positions[0], pose.orientations[0]
        if not walk.goal.counter:
            if _alignment(root, quat, walk.goal) is None:
                walk.phase = WalkPhase.ALIGNED
                return walk
            if root[1] <= 1.63:
                return None
        if issue := walk.departure(self.latest[name], root, quat):
            raise ValueError(issue)
        return walk

    def start_walk(self, action: Action, walk: AisleWalk) -> ActionResult:
        # A loaded crossing still belongs to the running grasp. An empty
        # return must detach the completed placement, or changing to the
        # line-up reference can re-evaluate that old result without a pose.
        if self.execution and not self.execution.running:
            self.execution = None
        aligned = walk.phase is WalkPhase.ALIGNED
        self.walk = None if aligned else walk
        self._arrived_patch = None
        self.current = ActionResult(
            id=uuid.uuid4().hex,
            action=action,
            state="succeeded" if aligned else "running",
            phase=walk.phase.value,
            detail="Already in reach" if aligned else "Backing away from the worktop",
        )
        self.revision = uuid.uuid4().hex
        return self.current

    def stop_walk(self, reason: str, *, failed: bool = False) -> ActionResult:
        assert self.current
        self.walk = None
        self.revision = uuid.uuid4().hex
        self.current = self.current.model_copy(
            update={
                "state": "failed" if failed else "cancelled",
                "detail": reason,
            }
        )
        return self.current

    def manual_drive(self) -> None:
        if self._arrived_patch:
            self._arrived_patch = None
            self._preview = None
            self.revision = uuid.uuid4().hex

    def walk_command(
        self, now: float, reference: GlobalReference, root: FloatArray, quat: FloatArray
    ) -> FloatArray | None:
        """Keep the original pickup alive. None hands this same visit to local alignment."""
        walk = self.walk
        receipt = self.current
        assert walk and receipt
        self.fresh(now)
        if walk.goal.counter:
            if not (held := self.carry) or self.problem:
                raise ValueError(self.problem or "Lost the table grasp")
            sample = self.latest[held.tin.name]
            if issue := _obstacle(sample, _counter_patch(held.tin, walk.goal)):
                raise ValueError(issue)
        else:
            name = receipt.action.target
            if not self.upright_on_table(TINS[name], now):
                raise ValueError("The destination tin left the selection")
            sample = self.latest[name]
        command = walk.advance(now, reference, sample, root, quat)
        if command is not None:
            if receipt.phase != walk.phase.value:
                destination = COUNTER.name if walk.goal.counter else TABLE.name
                self.current = receipt.model_copy(
                    update={
                        "phase": walk.phase.value,
                        "detail": f"{destination} · {walk.phase.value.replace('_', ' ').capitalize()}",
                    }
                )
            return command

        if not walk.goal.counter:
            approach = self._selection[receipt.action.target]
            position = sample.frame.rotation.apply(root) + sample.frame.origin
            orientation = (
                sample.frame.rotation * Rotation.from_quat(quat, scalar_first=True)
            ).as_quat(scalar_first=True)
            if reason := _approach_reason(approach, position, orientation):
                raise ValueError(reason)
            self.walk = None
            return None
        held = self.carry
        assert held
        (landing,) = _landings(sample, held.tin)
        # At a reversal even a swinging load can spend 100 ms below the
        # placement thresholds. Verify one continuous quiet window using
        # capture time, so polling a single good solve cannot confirm arrival.
        captured = sample.observation.time
        if (
            landing.reason
            or landing.surface != COUNTER.name
            or sample.speed > 0.05
            or sample.spin > 0.35
        ):
            walk.stable_since = None
        elif walk.stable_since is None:
            walk.stable_since = captured
        if walk.stable_since is None or captured - walk.stable_since < 0.24:
            if now - walk.since >= 4.0:
                raise ValueError(landing.reason or "The tin has not settled over the counter")
            return np.zeros(3)
        self._preview = landing.point
        self._arrived_patch = landing.target
        self.walk = None
        self.revision = uuid.uuid4().hex
        self.current = receipt.model_copy(
            update={
                "state": "succeeded",
                "phase": "at_counter",
                "detail": "Tin held over a clear counter patch",
            }
        )
        return np.zeros(3)

    def _release_stages(
        self, tin: Tin, hold: KeypointPoses, actual: KeypointPoses | None
    ) -> tuple[PoseStage, PoseStage]:
        sample = self.latest[tin.name]
        if blocked := self._withdrawal_obstacle(tin, sample):
            raise ValueError(blocked)
        indices = [4, 5, 1]
        pos, rot = hold.positions[indices], hold.orientations[indices]
        # Leave a supported pinch in place while opening fully.
        release_time, rise, lift_time = 1.8, 0.032, 1.0
        transfer = self.transfer
        if transfer and actual is not None:
            # One open finger can rest on the rim after entry or release.
            # Unload the pad before moving the wrist vertically.
            if (shift := transfer.release_shift(actual, sample.observation)) is not None:
                pos[tin.hand, :2] += shift
                # Clear the upper half of the 112 mm can slowly before
                # returning to the folded pose. A shorter lift can drag a pad.
                release_time, rise, lift_time = 0.8, 0.070, 2.4
        lifted = pos.copy()
        lifted[tin.hand, 2] += rise
        return (
            PoseStage("release", KeypointPoses(pos, rot), release_time, 1.0),
            PoseStage("unload", KeypointPoses(lifted, rot), lift_time, 1.0),
        )

    def prepare(
        self,
        action: Action,
        previous: KeypointPoses,
        neutral: KeypointPoses,
        now: float,
        linear: float,
        angular: float,
        *,
        actual: KeypointPoses | None = None,
    ) -> PoseProgram | None:
        frame = self.fresh(now).frame
        if action.verb == "place":
            if not self.execution or not self.execution.running or not self.transfer:
                raise ValueError("The original tin grasp is no longer active")
            if self.transfer.place_here:
                choices = _landings(
                    self.latest[self.transfer.tin.name],
                    self.transfer.tin,
                    self.transfer.grasp.sideways,
                    self._preview,
                    adjust=self._arrived_patch is None,
                )
                if action.target == f"{self.transfer.tin.name}/counter":
                    selected = choices[0]
                    if self._arrived_patch != selected.target:
                        raise ValueError("The tin moved away from the confirmed counter patch")
                else:
                    match = next((p for p in choices if p.target == action.target), None)
                    if match is None:
                        raise ValueError("The tin moved away from the selected spot")
                    selected = match
                if selected.reason:
                    raise ValueError(selected.reason)
                self.station = self.transfer.land(frame.task(previous), neutral, selected.point)
            else:
                self.transfer.choose(action.target)
            return None
        if action.verb in ("pick", "approach") and action.target in TINS:
            tin = TINS[action.target]
            if action.target not in self._selection:
                raise ValueError("Inspect the tin and confirm a fresh grasp")
            # action_context.resolve and prepare run under the same controller lock.
            proposed = self._selection[action.target]
            sample = self.latest[action.target]
            plan = TinGrasp.resolve(tin, sample, proposed.station.root)
            if (
                plan.tin.hand != proposed.tin.hand
                or plan.sideways != proposed.sideways
                or abs(plan.yaw - proposed.yaw) > 0.04
                or np.linalg.norm(plan.station.root - proposed.station.root) > 0.008
            ):
                raise ValueError("Tin moved. Confirm a fresh grasp")
            self.station = plan.station
            if action.verb == "pick":
                return plan.tin.transfer(neutral, sample.observation.object_position, plan)
        elif action.verb != "recover":
            self.station = EDGE
        if action.verb == "slide":
            tin = TINS[action.target]
            return tin.slide(neutral, self.latest[tin.name].observation.object_position)
        station = AWAY if action.verb == "step_back" else self.station
        if action.verb == "approach":
            yaw = Rotation.from_euler("z", self.station.heading)
            # Backing away from a counter ends forward of the torso goal.
            # Aim inside the same measured stance band from either direction.
            forward = yaw.inv().apply(
                self.station.root
                - frame.task(actual if actual is not None else previous).positions[0]
            )[0]
            bias = -0.035 if self.station.counter and forward < 0 else 0.012
            station = replace(self.station, root=self.station.root + yaw.apply([bias, 0, 0]))
        stages = station.move(
            frame.task(previous), neutral, linear, angular, work_root=self.station.root
        )
        if action.verb == "recover":
            if not self._stable():
                raise ValueError("Wait for stable support before resetting")
            if reset_tin := self._reset_tin:
                release, unload = self._release_stages(
                    reset_tin,
                    frame.task(previous),
                    frame.task(actual) if actual is not None else None,
                )
                stages = (release, unload, *stages)
            else:
                # Stay narrow until both hands are clear of the slide gap.
                stages = (*(replace(s, opening=0.0) for s in stages[:-1]), stages[-1])
        # At the end of the walk the pelvis can still oscillate 5 mm
        # through the entry limit for half a second. Hold the final pose
        # through that transient, then check the original entry band.
        if action.verb == "approach":
            return _LineUp(stages, self.station)
        return PoseProgram(stages, settle_seconds=0.38)

    def start(
        self, action: Action, execution: ProgramExecution, *, visit_id: str | None = None
    ) -> ActionResult:
        if action.verb != "place":
            self._arrived_patch = None
            self.initial = self.latest.copy()
            self._separation = Separation()
            self._preview = None
            self.touched = False
            self.problem = None
            if isinstance(execution.program, TinTransfer):
                self.selected = execution.program.tin
                self.station = execution.program.grasp.station
            elif action.verb == "recover":
                self.selected = self._reset_tin
            else:
                self.selected = TINS.get(action.target) if action.verb == "slide" else None
            if action.verb == "recover" and self.selected:
                self.settled.pop(self.selected.name, None)
        self.execution = execution
        self.current = ActionResult(
            id=visit_id or uuid.uuid4().hex,
            action=action,
            state="running",
            phase=execution.program.phase,
            detail=self._detail(),
        )
        self.revision = uuid.uuid4().hex
        return self.current

    def _displacement(self) -> float:
        if self.selected is None:
            return 0.0
        name = self.selected.name
        return self.selected.direction * (
            self.latest[name].observation.object_position[0]
            - self.initial[name].observation.object_position[0]
        )

    def _detail(self) -> str:
        if self.selected is None:
            return "Checking stance and hand clearance"
        if self.transfer:
            obs = self.latest[self.selected.name].observation
            return f"{self.selected.label} · {obs.clearance * 1000:.0f} mm clear · {obs.finger_forces[self.selected.hand]:.1f} N grip · {obs.support_force:.1f} N support"
        return f"{self.selected.label} · {self._displacement() * 100:.1f} cm · {self.latest[self.selected.name].observation.support_force:.1f} N support"

    def _result(self, actual: KeypointPoses | None) -> str | None:
        assert self.execution and self.current
        if actual is None or not self._stable():
            return "Missing stance or sustained hands-free support"
        pose = self.latest[RIGHT.name].frame.task(actual)
        goal = self.execution.program.stages[-1].target
        if np.max(np.linalg.norm(pose.positions[4:6] - goal.positions[:2], axis=1)) > 0.11:
            return "Hands did not return to rest"
        root, quat = pose.positions[0], pose.orientations[0]
        if self.selected and self.current.action.verb != "recover":
            sample = self.latest[self.selected.name]
            if self.transfer and self.transfer.grasp.sideways:
                if (
                    not _detached(sample)
                    or _tilted(sample, 3, True)
                    or abs(sample.observation.clearance) > 0.005
                ):
                    return "Cylinder did not settle on its side"
            elif not _resting(sample):
                return "Tin did not settle upright on its support"
            if not self.touched:
                return "No measured finger contact"
            if self.transfer:
                goal_position = self.transfer.destination
                at = self.latest[self.selected.name].observation.object_position
                if (
                    goal_position is None
                    or np.linalg.norm(np.asarray(at)[:2] - goal_position[:2]) > PLACEMENT_TOLERANCE
                ):
                    return "Tin did not settle on the chosen spot"
                if self.transfer.carried:
                    if (
                        abs(root[2] - 0.77) > 0.10
                        or Rotation.from_quat(quat, scalar_first=True).as_matrix()[2, 2] < 0.94
                    ):
                        return "Robot did not regain an upright stance"
                    return None
            elif self._displacement() < MIN_SLIDE:
                return "Tin moved less than 5.5 cm"
        if self.current.action.verb == "approach":
            return self.station.alignment(root, quat)
        station = AWAY if self.current.action.verb == "step_back" else self.station
        return station.alignment(root, quat)

    def refresh(self, actual: KeypointPoses | None = None) -> None:
        run, current = self.execution, self.current
        if not run or not current:
            return
        if current.state != "running" and not (
            self.transfer and self.state == self.transfer.tin.held and run.state == "cancelled"
        ):
            return
        if run.running:
            if self.walk is not None:
                return
            if run.program.waiting and self.transfer and current.action.verb == "pick":
                self.state = self.transfer.tin.held
                self.revision = uuid.uuid4().hex
                self.current = current.model_copy(
                    update={"state": "succeeded", "phase": self.state, "detail": self._detail()}
                )
                self.possession = self._evidence("held", self._detail())
            elif current.phase != run.program.phase:
                # The descent verifies support and separation before the
                # retract stage. The placement still has to check its final
                # position and stance, but the object is already released.
                if (
                    self.transfer
                    and current.action.verb == "place"
                    and run.program.phase == "retract"
                    and self.possession
                    and self.possession.state == "held"
                ):
                    self.possession = self._evidence("released", self._detail())
                self.current = current.model_copy(
                    update={"phase": run.program.phase, "detail": self._detail()}
                )
            return
        issue = run.reason or "Motion stopped" if run.state == "cancelled" else self._result(actual)
        self.walk = None
        self.state = "interrupted" if issue else "ready"
        if not issue and current.action.verb == "approach" and actual is not None:
            # Feet balanced and hands clear, but outside the tighter pickup
            # envelope. Fail this step, leaving a fresh line-up available.
            pose = self.latest[RIGHT.name].frame.task(actual)
            issue = _alignment(pose.positions[0], pose.orientations[0], self.station)
            if not issue and isinstance(run.program, _LineUp):
                target = run.program.stages[-1].target
                try:
                    run.program.approach.stance(target).approach_distance(pose.positions[2:4])
                except ValueError as exc:
                    issue = str(exc)
        self.revision = uuid.uuid4().hex
        if self.transfer and self.possession and self.possession.state == "held":
            self.possession = self._evidence(
                "unconfirmed" if issue else "released", issue or self._detail()
            )
        elif (
            not issue
            and current.action.verb == "recover"
            and self.selected
            and self.possession
            and self.possession.state == "unconfirmed"
            and self.possession.pickup.action.target == self.selected.name
            and _detached(self.latest[self.selected.name])
        ):
            # A verified release updates the hand, preserving both the lift
            # receipt and the interrupted placement's original outcome.
            self.possession = self._evidence(
                "released", f"{self.selected.label} released during recovery"
            )
        if current.state == "succeeded":
            # A later loss of contact does not undo the measured lift.
            return
        self.current = current.model_copy(
            update={
                "phase": self.state,
                "state": "cancelled"
                if run.state == "cancelled"
                else "failed"
                if issue
                else "succeeded",
                "detail": issue
                or (self._detail() if self.selected else "Stance and hand clearance verified"),
            }
        )
