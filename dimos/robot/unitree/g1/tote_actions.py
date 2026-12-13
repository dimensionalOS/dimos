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

"""The small-tote interaction in the simulated apartment.

Offers use the apartment frame. Each reviewed edge maps into the same local
grasp program, while manual inputs and the policy use spawn-relative odometry.
"""

from pathlib import Path
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.models import MODEL_DIR
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_workspace import (
    COUNTER,
    COUNTER_QUAT,
    COUNTER_STAND,
    MAX_AGE,
    MAX_SAMPLE_GAP,
    SAGE,
    SAND,
    TABLE,
    TABLE_DEPTH_M,
    Measurement,
    Separation,
    Station,
    TaskFrame,
    WorkSurface,
)
from dimos.robot.unitree.g1.manipulation import PoseStage, ProgramExecution
from dimos.robot.unitree.g1.tote_artifact import load_tote_candidate
from dimos.robot.unitree.g1.tote_execution import TASK_COUNTER, TASK_OBJECT
from dimos.robot.unitree.g1.tote_program import ToteProgram, table_stages, tote_stages
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
from dimos.simulation.scenes.kitchen_living.table import SMALL_SIZE
from dimos.spec.actions import (
    Action,
    ActionContext,
    ActionOffer,
    ActionResult,
    Position,
    Possession,
)

SMALL_TOTE = Path(__file__).parent / "assets" / "small_tote.json"


def _point(vector: FloatArray) -> Position:
    return float(vector[0]), float(vector[1]), float(vector[2])


# Rows share one region and never change the meaning of an existing
# routine. The first row contains the original lateral positions.
PICKUP_ANGLE_RAD = 0.10
TABLE_OFFSETS_MM = {
    "table_left": 145,
    **{f"table_l{mm}": mm for mm in range(130, 0, -10)},
    "table_center": 0,
}
TABLE_MARKS = {
    key + suffix: TASK_OBJECT + np.array([x, -mm * 0.001, 0.0])
    for suffix, x in (("", 0.0), ("_away50", -TABLE_DEPTH_M), ("_near50", TABLE_DEPTH_M))
    for key, mm in TABLE_OFFSETS_MM.items()
}


def _table_label(key: str, goal: FloatArray) -> str:
    if key == "table_left":
        return "Place left"
    if key == "table_center":
        return "Place at centre"
    left = 100 * (TASK_OBJECT[1] - goal[1])
    offset = 100 * (goal[0] - TASK_OBJECT[0])
    if not offset:
        return f"Place · {left:g} cm left"
    depth = f"{abs(offset):g} cm " + ("closer" if offset > 0 else "away")
    return f"{left:g} cm left · {depth}" if left else f"Place · {depth}"


def _footprint(quat: FloatArray) -> tuple[tuple[float, float], ...]:
    dx, dy, _ = SMALL_SIZE
    corners = Rotation.from_quat(quat, scalar_first=True).apply(
        [[x * dx / 2, y * dy / 2, 0] for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    )
    return tuple((float(x), float(y)) for x, y, _ in corners)


def _placement_reason(measured: Measurement, source: FloatArray, goal: FloatArray) -> str | None:
    distance = np.linalg.norm(source[:2] - goal[:2])
    if distance < 0.045:
        return "Too close to the pickup. Use Put back"
    if distance > 0.19:
        return "Outside the short transfer range"
    return measured.blocked(source, goal)


FREE_MOVES = frozenset({"approach", "step_back", "recover"})


class ToteActions:
    """Bind the same candidate to single actions and a continuous transfer."""

    def __init__(self, bundle: Path | None = None, model_directory: Path = MODEL_DIR) -> None:
        if bundle is not None and bundle.suffix != ".zip":
            raise ValueError("Select a validated action bundle (.zip)")
        path = bundle or SMALL_TOTE
        self.digest = digest(path)
        self.candidate = load_tote_candidate(path, model_directory=model_directory)
        if self.digest != digest(path):
            raise ValueError("Candidate changed during startup")
        if (
            self.candidate.variant != "global_mocap"
            or self.candidate.walk is None
            or self.candidate.feedback is None
        ):
            raise ValueError("Expected a GlobalMocap walking candidate with contact feedback")
        self.site = SAND
        self.revision = uuid.uuid4().hex
        self.latest: Measurement | None = None
        self.problem: str | None = "Waiting for measured tote contacts"
        self.last_capture = -float("inf")
        self.execution: ProgramExecution | None = None
        self.current: ActionResult | None = None
        self.state = "ready"
        self.pickup: KeypointPoses | None = None
        self.entry: KeypointPoses | None = None
        self.station: Station | None = None
        self.destination = TASK_COUNTER
        self.destination_quat = COUNTER_QUAT
        self._resting_since: float | None = None
        self._released_since: float | None = None
        self._last_sample: float | None = None
        self._separation = Separation()
        self.possession: Possession | None = None
        self._detached = False
        self._rise = 0.0
        self._trim = np.zeros(3)
        self._preview: KeypointPoses | None = None

    @property
    def unloaded(self) -> bool:
        return bool(
            (not self.execution or not self.execution.running)
            and (
                self.state in ("ready", "delivered", "retreated", "placed", "set_down")
                or self._detached
            )
        )

    @property
    def carry(self) -> ToteProgram | None:
        run = self.execution
        if (
            run
            and run.running
            and isinstance(run.program, ToteProgram)
            and run.program.waiting
            and self.state in ("lifted", "at_counter")
        ):
            return run.program
        return None

    @property
    def drive_reason(self) -> str | None:
        if self.carry:
            return self._grasp_issue()
        if self.execution and self.execution.running:
            if self.execution.program.phase in (
                "close",
                "lift",
                "walk",
                "carry",
                "preplace",
                "place",
                "release",
                "open_grip",
                "clear_rim",
                "retract",
            ):
                return "Finish the tote transfer before walking"
        if (
            self.state == "interrupted"
            and not self._detached
            and (
                (self.possession and self.possession.state == "unconfirmed")
                or (self.latest and self.latest.robot_force > 0)
            )
        ):
            return "Wait for the tote to settle clear of both hands"
        return None

    def _grasp_issue(self) -> str | None:
        if self.problem or not self.latest:
            return self.problem or "Waiting for measured tote contacts"
        feedback = self.candidate.feedback
        assert feedback is not None
        obs = self.latest.observation
        if min(obs.finger_forces) < feedback.grasp_force or obs.support_force > 0.5:
            return "A free, bilateral grasp is required"
        return None

    def drive(self, reference: GlobalReference, command: FloatArray, dt: float) -> FloatArray:
        """Steer a single rigid grasp. Leave footstep timing to the walking reference."""
        sample = self.latest
        if not sample or self._grasp_issue():
            return np.zeros(3)
        obs = sample.observation
        assert obs.object_orientation is not None
        frame = sample.frame
        origin = frame.rotation.apply(reference.position) + frame.origin
        rotation = frame.rotation * reference.rotation
        yaw = Rotation.from_euler("z", rotation.as_euler("xyz")[2])
        velocity = command.copy()
        # Inside the loaded stride envelope of GlobalReference.drive.
        limit = 0.13
        velocity[:2] *= limit / max(limit, float(np.linalg.norm(command[:2])))
        velocity[2] = np.clip(velocity[2], -0.18, 0.18)
        planar = yaw.apply([*velocity[:2], 0])
        x, y, _ = origin
        # A forward stick at pickup points into the table. Preserve strafing
        # and backing away along either of its two reviewed approach edges.
        if -0.12 < x < 0.40 and -0.63 < y < 0.59:
            planar[0] = max(planar[0], min(0.0, (-0.035 - x) / 0.18))
        elif -2.40 < x < 0.0 and 0.42 < y < 2.25:
            planar[1] = np.clip(
                planar[1], min(0.0, (0.575 - y) / 0.18), max(0.0, (2.12 - y) / 0.18)
            )
        velocity[:2] = yaw.inv().apply(planar)[:2]

        # Raise together while still in the aisle. Evaluate the counter in
        # apartment coordinates even for a pickup from the opposite edge.
        scene_y = self.site.in_scene(np.asarray(obs.object_position))[1]
        height = 0.82
        if not sample.table_fixture:
            height += 0.18 * float(np.clip((scene_y - 1.05) / 0.72, 0, 1))
        rise = float(np.clip(1.7 * (height - obs.object_position[2]), -0.075, 0.11)) * dt
        total = float(np.clip(self._rise + rise, -0.26, 0.28))
        rise = total - self._rise
        self._rise = total

        # Level about the tote, not about the pelvis or either individual
        # wrist. Integrate in the moving reference so yaw remains free.
        up = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[:, 2]
        error = rotation.inv().apply([up[1], -up[0], 0])
        trim = np.clip(self._trim + np.clip(0.85 * error, -0.15, 0.15) * dt, -0.32, 0.32)
        change = Rotation.from_rotvec(trim - self._trim)
        self._trim = trim
        pivot = rotation.inv().apply(np.asarray(obs.object_position) - origin)
        indices = [4, 5, 1]
        pos, quat = reference.local_positions[indices], reference.local_orientations[indices]
        pos[:2] = pivot + change.apply(pos[:2] - pivot) + rotation.inv().apply([0, 0, rise])
        quat[:2] = (change * Rotation.from_quat(quat[:2], scalar_first=True)).as_quat(
            scalar_first=True
        )
        # At the high counter the rim migrates towards the fingertips
        # during the turn. Advance both wrists along the current heading
        # by about 58 mm over the 180 mm rise. Undo it on the way down.
        pos[2] += rotation.inv().apply([0, 0, 0.06 * rise])
        pos[:2] += rotation.inv().apply(yaw.apply([0.32 * rise, 0, 0]))
        reference.set_three_point(pos, quat)
        return velocity

    def _observe_interruption(self, m: Measurement, stamp: float, gap: float) -> None:
        # The tote origin is on its base. When it rolls onto a side that
        # origin is almost 10 cm off the floor. Use the actual load path
        # through world contacts, including when outside any pickup region.
        if not self._separation.observe(
            stamp,
            gap,
            detached=(
                m.robot_force == 0
                and m.observation.support_force >= 6
                and m.speed <= 0.02
                and m.spin <= 0.1
            ),
        ):
            return
        self._detached = True
        self.revision = uuid.uuid4().hex
        if self.possession and self.possession.state == "unconfirmed":
            support = m.table_fixture.table_m[2] if m.table_fixture else TASK_OBJECT[2]
            floor = abs(m.observation.clearance + support) < 0.015
            detail = "On the floor, out of reach" if floor else "Supported and clear of both hands"
            self.possession = self.possession.model_copy(
                update={"state": "lost", "detail": f"{self.possession.detail}. {detail}"}
            )
        # Preserve the measured retreat option at the counter. Elsewhere
        # let the next approach use the current object and robot poses.
        if m.observation.object_position[2] < TASK_COUNTER[2] - 0.05:
            self.state = "ready"
            self.entry = self.pickup = None
            self.station = None

    def observe(
        self, message: KitchenObject, now: float, wall: float, root: FloatArray | None = None
    ) -> None:
        """A new table edge can become the focus only between interactions."""
        site = next((p for p in (SAND, SAGE) if p.tote == message.snapshot.entity), None)
        if site is None:
            return
        switching = site is not self.site
        if switching and (root is None or not self.unloaded):
            return
        capture = message.snapshot.ts
        if capture < self.last_capture or (capture == self.last_capture and not switching):
            return
        age = wall - capture
        try:
            if not -0.005 <= age <= MAX_AGE:
                raise ValueError("Object capture clock is stale or ahead of the host")
            if switching:
                assert root is not None
                # Disjoint approach areas give hysteresis along the aisle.
                # This check is independent of the tote's measured motion.
                frame = TaskFrame.from_object(message, site)
                x, y, _ = frame.rotation.apply(root) + frame.origin
                if not -0.10 <= x <= 1.18 or abs(y) > 1.05:
                    return
            measurement = Measurement.read(message, now - max(age, 0.0), site)
            if self.latest is not None and measurement.table_fixture != self.latest.table_fixture:
                raise ValueError(
                    "Measured workspace changed. Restart the simulation for this layout."
                )
            if self.latest is not None and self.execution and self.execution.running:
                frame, old = measurement.frame, self.latest.frame
                if (
                    np.linalg.norm(frame.origin - old.origin) > 1e-5
                    or (old.rotation.inv() * frame.rotation).magnitude() > 1e-5
                ):
                    raise ValueError("Apartment spawn changed during execution")
        except ValueError as exc:
            if switching:
                return
            self.problem = str(exc)
            self._separation = Separation()
            self._resting_since = self._released_since = None
            return
        if switching:
            self.site, self.revision = site, uuid.uuid4().hex
            self.entry = self.pickup = None
            self.station = self.execution = None
            self.state = "ready"
            self._last_sample = None
        self.latest, self.last_capture, self.problem = measurement, capture, None
        # A dropped sample cannot extend the measured release dwell.
        gap = capture - self._last_sample if self._last_sample is not None else float("inf")
        if gap > MAX_SAMPLE_GAP:
            self._resting_since = self._released_since = None
        self._last_sample = capture
        if (
            self.state == "interrupted"
            and not self._detached
            and not (self.execution and self.execution.running)
        ):
            self._observe_interruption(measurement, capture, gap)
        if self.state == "interrupted" and measurement.resting_on_counter():
            if self._resting_since is None:
                self._resting_since = capture
        else:
            self._resting_since = None
        if (
            self.execution
            and self.execution.running
            and self.execution.program.phase in ("release", "retract", "settle")
            and measurement.released_at(self.destination, self.destination_quat)
        ):
            if self._released_since is None:
                self._released_since = capture
        else:
            self._released_since = None

    def _counter_retreat(self) -> Station:
        # A manual landing can be anywhere on the clear strip. Withdraw
        # along its normal, without crossing back to the scripted marker.
        # An interrupted transfer still needs the surveyed recovery area.
        stand = COUNTER_STAND.copy()
        if self.state == "placed":
            stand[0] = self.destination[0]
        return Station(stand, np.pi / 2, True)

    def _counter_recovery(self) -> str | None:
        if self._resting_since is None or self.last_capture - self._resting_since < 0.5:
            return "Wait for steady support on the clear counter"
        return None

    def fresh(self, now: float) -> Measurement:
        if self.problem or self.latest is None:
            raise ValueError(self.problem or "No object measurement")
        if not 0 <= now - self.latest.observation.time <= MAX_AGE:
            raise ValueError("Tote measurements have expired")
        return self.latest

    def _table_reason(self, evidence: Measurement) -> str | None:
        obs = evidence.observation
        assert obs.object_orientation is not None
        x, y, z = obs.object_position
        if z < TASK_OBJECT[2] - 0.10:
            return "Below table height. Floor pickup unavailable"
        depth = TABLE_DEPTH_M if self.candidate.table_reach_fraction is not None else 0.0
        if layout := evidence.table_fixture:
            if (
                abs(layout.table_m[2] - TASK_OBJECT[2]) > 0.03
                or abs(layout.table_m[0] / 2 - layout.pickup_m[0] - 0.29) > 0.035
            ):
                return "This grasp needs the reviewed table height and edge distance"
            low, high = layout.clear_interval_m
            back, front = layout.clear_depth_m or (0.0, 0.0)
            if (
                not low - 0.03 <= y - TASK_OBJECT[1] <= high + 0.03
                or not back - 0.03 <= x - TASK_OBJECT[0] <= front + 0.03
            ):
                return "Tote outside the reviewed strip or patch"
        if (
            abs(x - TASK_OBJECT[0]) > depth + 0.03
            or abs(z - TASK_OBJECT[2]) > 0.03
            or not TABLE_MARKS["table_left"][1] - 0.03 <= y <= TASK_OBJECT[1] + 0.03
        ):
            return "The tote is outside the evaluated pickup region"
        if obs.support_force < 1 or evidence.speed > 0.02 or evidence.spin > 0.1:
            return "Wait for the tote to settle on the table"
        position = np.asarray(obs.object_position)
        return evidence.blocked(position, position)

    def _landing(self, m: Measurement) -> tuple[str, WorkSurface, KeypointPoses, str | None]:
        """Bind a manual placement to one observed patch, including the tote yaw."""
        obs = m.observation
        assert obs.object_orientation is not None
        position = np.asarray(obs.object_position)
        attitude = Rotation.from_quat(obs.object_orientation, scalar_first=True)
        surface = (
            COUNTER if not m.table_fixture and self.site.in_scene(position)[1] > 1.4 else TABLE
        )
        height = m.table_fixture.table_m[2] if m.table_fixture else surface.height
        yaw = float(attitude.as_euler("xyz")[2])
        angle = np.deg2rad(5)
        # At a high worktop a 20 mm grid can ask both loaded wrists
        # to move sideways by a full pad margin. Use centimetres and
        # retain the selected spot while the load settles within it.
        ix, iy = round(position[0] * 100), round(position[1] * 100)
        heading = round(yaw / angle)
        if self._preview:
            last = self._preview.positions[0]
            prev = Rotation.from_quat(self._preview.orientations[0], scalar_first=True)
            if np.linalg.norm(last[:2] - position[:2]) <= 0.009 and height == last[2]:
                ix, iy = round(last[0] * 100), round(last[1] * 100)
            if (prev.inv() * Rotation.from_euler("z", yaw)).magnitude() < 0.06:
                heading = round(prev.as_euler("xyz")[2] / angle)
        goal = np.array([ix / 100, iy / 100, height])
        rot = Rotation.from_euler("z", heading * angle)
        landing = KeypointPoses(goal[None], rot.as_quat(scalar_first=True)[None])
        reason = self._grasp_issue()
        if m.table_fixture:
            if not m.table_fixture.contains(goal[0], goal[1]) or rot.magnitude() > PICKUP_ANGLE_RAD:
                reason = "Keep the tote aligned over the reviewed table patch"
        elif not surface.contains(_point(self.site.in_scene(goal)), margin=0.15):
            reason = f"Move the whole tote over the {surface.name.lower()}"
        if m.speed > 0.055 or m.spin > 0.30 or (rot.inv() * attitude).magnitude() > 0.13:
            reason = reason or "Let the tote settle level before placing"
        if not 0.03 <= position[2] - height <= 0.17:
            reason = reason or "Wait for carrying height"
        reason = reason or m.blocked(position, goal, yaw=heading * angle)
        return f"here_cm_{ix}_{iy}_{heading}", surface, landing, reason

    def _marks(self) -> dict[str, FloatArray]:
        layout = self.latest.table_fixture if self.latest else None
        marks = {}
        for key, goal in TABLE_MARKS.items():
            if goal[0] != TASK_OBJECT[0] and self.candidate.table_reach_fraction is None:
                continue
            if layout is None:
                marks[key] = goal
            elif layout.contains(float(goal[0]), float(goal[1])):
                marks[key] = np.array([goal[0], goal[1], layout.table_m[2]])
        return marks

    def context(
        self, now: float, root: FloatArray, quat: FloatArray, reason: str | None
    ) -> ActionContext:
        obj = self.latest
        age = None if obj is None else max(0.0, now - obj.observation.time)
        try:
            obj = self.fresh(now)
        except ValueError as error:
            reason = reason or str(error)
        position = TASK_OBJECT.copy()
        robot = None
        pickup_reason = approach_reason = back_reason = withdraw_reason = None
        outside_stance = False
        station = Station.table(position)
        retreat = self._counter_retreat()
        releasing = bool(obj and obj.robot_force > 0.5 and self.state == "interrupted")
        detail = f"Waiting for the {self.site.label.lower()}"
        if obj:
            obs = obj.observation
            position = np.asarray(obs.object_position)
            robot = obj.frame.rotation.apply(root) + obj.frame.origin
            rotation = (obj.frame.rotation * Rotation.from_quat(quat, scalar_first=True)).as_quat(
                scalar_first=True
            )
            station = Station.table(position)
            table_reason = self._table_reason(obj)
            approach_reason = table_reason or station.admission(
                robot, rotation, obj, releasing=releasing
            )
            # Station.admission checks the common table edge, including the
            # forward lean during a grasp. Only the back and side limits vary.
            if self.site is SAGE and not (robot[0] <= 0.76 and -0.36 <= robot[1] <= 0.29):
                approach_reason = (
                    approach_reason or "Keep clear of the stacked totes and face the far edge"
                )
            withdraw_reason = approach_reason
            assert obs.object_orientation is not None
            angle = Rotation.from_quat(obs.object_orientation, scalar_first=True).magnitude()
            if angle > PICKUP_ANGLE_RAD:
                # A stable release may be rotated beyond the next grasp's
                # envelope. With clear hands we can still retreat along the
                # reviewed aisle. Never use this exception for a new pickup.
                approach_reason = approach_reason or (
                    f"Tote rotated {np.degrees(angle):.1f}° from the grasp frame, "
                    f"limit {np.degrees(PICKUP_ANGLE_RAD):.1f}°"
                )
                if self.state != "set_down" or not obj.released_at(
                    self.destination, self.destination_quat
                ):
                    withdraw_reason = approach_reason
            alignment = station.alignment(robot, rotation)
            outside_stance = alignment is not None
            pickup_reason = approach_reason or alignment
            distance, turn = station.errors(robot, rotation)
            if distance > 0.21 or turn > 0.18:
                withdraw_reason = withdraw_reason or "Line up at the table before backing away"
            back_reason = retreat.admission(robot, rotation, obj, releasing=releasing)
            if self.state == "interrupted":
                back_reason = back_reason or self._counter_recovery()
            elif not obj.released_at(self.destination, self.destination_quat):
                back_reason = back_reason or "Need a stable, released tote at the counter"
            left, right = obs.finger_forces
            detail = f"Grip L {left:.1f} N · R {right:.1f} N · Support {obs.support_force:.1f} N"
        reading = reason or detail
        if self.current and self.current.state == "running":
            if self.execution and self.execution.program.wait_reason:
                reading = self.execution.program.wait_reason
            reason = reason or "An action is running"
        if self.state in ("lifted", "at_counter") and obj is not None:
            reason = reason or self._grasp_issue()

        def offer(
            verb: str,
            target: str,
            label: str,
            name: str,
            anchor: FloatArray | Station,
            requires: tuple[str, ...],
            produces: str,
            blocked: str | None = None,
            *,
            region: str | None = None,
            footprint: tuple[tuple[float, float], ...] | None = None,
            method: str | None = None,
            via: Action | None = None,
        ) -> ActionOffer:
            if isinstance(anchor, Station):
                footprint = anchor.footprint
                anchor = anchor.floor
            if self.site.half_turn and footprint is not None:
                footprint = tuple((-x, -y) for x, y in footprint)
            return ActionOffer(
                verb=verb,
                target=target if verb == "pick" else self.site.target(target),
                label=label,
                object_name=name,
                method=method,
                via=via,
                position=_point(self.site.in_scene(anchor)),
                region=self.site.target(region) if region else None,
                footprint=footprint,
                distance_m=None if robot is None else float(np.linalg.norm(robot[:2] - anchor[:2])),
                requires=requires,
                produces=produces,
                reason=reason
                or (
                    f"Requires {' or '.join(requires).replace('_', ' ')}"
                    if self.state not in requires
                    else blocked
                ),
            )

        source = (
            self.pickup.positions[0]
            if self.pickup is not None and self.state in ("lifted", "at_counter")
            else position
        )
        carry_reason = None
        if np.max(np.abs(source[:2] - TASK_OBJECT[:2])) > 0.035:
            carry_reason = "Return the tote to table centre before the long carry"
        footprint = None
        if obj:
            assert obj.observation.object_orientation is not None
            footprint = _footprint(
                self.pickup.orientations[0]
                if self.pickup is not None and self.state == "lifted"
                else np.asarray(obj.observation.object_orientation)
            )
        table_offers = tuple(
            offer(
                "place",
                key,
                _table_label(key, goal),
                "Pickup table",
                goal,
                ("lifted",),
                "set_down",
                _placement_reason(obj, source, goal) if obj else None,
                region="pickup_table",
                footprint=footprint,
            )
            for key, goal in self._marks().items()
        )
        recovery: tuple[ActionOffer, ...] = ()
        if self.state == "interrupted":
            recovery = (
                offer(
                    "recover",
                    "table",
                    "Release and reset" if releasing else "Reset stance",
                    "Pickup table",
                    station,
                    ("interrupted",),
                    "ready",
                    approach_reason,
                ),
                offer(
                    "recover",
                    "counter",
                    "Release and retreat" if releasing else "Back away",
                    "Kitchen counter",
                    retreat,
                    ("interrupted",),
                    "retreated",
                    back_reason,
                ),
            )
            # When all options are blocked, explain the one closest to the
            # operator. A suspended load at the counter is not a table error.
            if robot is not None and np.linalg.norm(robot[:2] - retreat.root[:2]) < np.linalg.norm(
                robot[:2] - station.root[:2]
            ):
                recovery = recovery[::-1]
            if position[2] < TASK_OBJECT[2] - 0.10:
                recovery = (
                    offer(
                        "recover",
                        "table",
                        "Out of reach",
                        self.site.label,
                        position,
                        ("interrupted",),
                        "ready",
                        "Below table height. Floor pickup unavailable",
                    ),
                )
        offers = (
            offer(
                "pick",
                self.site.tote,
                "Pick up",
                self.site.label,
                position,
                ("ready",),
                "lifted",
                pickup_reason,
                method="Both hands · reach, grasp the rims and lift",
            ),
            offer(
                "carry",
                "counter",
                "Carry to counter",
                "Kitchen counter",
                TASK_COUNTER,
                ("lifted",),
                "at_counter",
                carry_reason,
                method="Follow the counter route while checking both grips",
            ),
            offer(
                "place",
                "counter",
                "Place here",
                "Kitchen counter",
                TASK_COUNTER,
                ("at_counter",),
                "placed",
                method="Lower, release and verify counter support",
                via=Action(verb="carry", target=self.site.target("counter")),
            ),
            offer(
                "place",
                "source",
                "Put back",
                "Pickup table",
                source,
                ("lifted",),
                "set_down",
                obj.blocked(source, source) if obj else None,
                footprint=footprint,
            ),
            offer(
                "approach",
                "table",
                "Line up at table",
                self.site.label,
                station,
                ("ready", "set_down"),
                "ready",
                approach_reason,
            ),
            offer(
                "step_back",
                "table",
                "Back away",
                "Pickup table",
                Station.table(position, step_back=True),
                ("ready", "set_down"),
                "ready",
                withdraw_reason,
            ),
            offer(
                "step_back",
                "counter",
                "Step back",
                "Kitchen counter",
                retreat,
                ("placed",),
                "delivered",
                back_reason,
            ),
            *table_offers,
            *recovery,
        )
        if self.state == "ready" and outside_stance:
            # Show the stance first even while the operator is out of range.
            offers = tuple(sorted(offers, key=lambda item: item.verb != "approach"))
        if self.site is SAGE or (obj and obj.table_fixture):
            # Neither the far edge nor a local survey has a reviewed carry route.
            offers = tuple(item for item in offers if item.target != self.site.target("counter"))
        possession = self.possession
        if possession and self.current and obj and possession.state == "held":
            issue = self.problem or (
                "Tote measurements expired" if age is None or age > MAX_AGE else None
            )
            possession = obj.evidence(
                self.current,
                possession,
                "unconfirmed" if issue else "held",
                issue or detail,
                method=possession.method,
            )
        if possession and possession.state == "unconfirmed":
            reading = reason or possession.detail
        if self.carry and self.carry.carried and obj:
            # The old pickup and scripted carry are no longer reachable.
            key, surface, landing, blocked = self._landing(obj)
            self._preview = landing
            offers = (
                offer(
                    "place",
                    key,
                    "Place here",
                    surface.name,
                    landing.positions[0],
                    (self.state,),
                    "placed" if surface is COUNTER else "set_down",
                    blocked,
                    footprint=_footprint(landing.orientations[0]),
                    method="Lower both hands and verify support before releasing",
                ),
            )
            reading = reason or f"{self.site.label} held · {blocked or surface.name}"
        return ActionContext(
            possession=possession,
            drive_reason=self.drive_reason,
            revision=self.revision,
            frame_id="apartment",
            source="simulator_truth",
            age_s=age,
            candidate_name=self.candidate.name,
            candidate_sha256=self.digest,
            state=self.state,
            detail=reading,
            current=self.current,
            offers=offers,
        )

    def prepare_move(
        self,
        action: Action,
        previous: KeypointPoses,
        neutral: KeypointPoses,
        now: float,
        linear: float,
        angular: float,
    ) -> ToteProgram:
        measurement = self.fresh(now)
        position = measurement.observation.object_position
        target = self.site.key(action.target)
        if target == "table":
            station = Station.table(np.asarray(position), step_back=action.verb == "step_back")
        elif target == "counter" and self.site is SAND and not measurement.table_fixture:
            station = self._counter_retreat()
        else:
            raise ValueError("No matching approach in the current workspace")
        self.station = station
        start = measurement.frame.task(previous)
        before: tuple[PoseStage, ...] = ()
        if action.verb == "recover" and station.counter:
            if reason := self._counter_recovery():
                raise ValueError(reason)
        if action.verb == "recover" and (station.counter or measurement.robot_force > 0.5):
            if measurement.observation.support_force < 6:
                raise ValueError("A suspended tote cannot be released")
            previous_target = KeypointPoses(
                start.positions[[4, 5, 1]], start.orientations[[4, 5, 1]]
            )
            before = (PoseStage("open_grip", previous_target, 1.0, 1.0),)
            if measurement.robot_force > 0.5:
                # After the pinch opens a pad can still press on the rim.
                # Relieve it vertically before any horizontal movement.
                positions = start.positions.copy()
                positions[4:6, 2] += 0.04
                start = KeypointPoses(positions, start.orientations)
                raised = KeypointPoses(positions[[4, 5, 1]], previous_target.orientations)
                before += (PoseStage("clear_rim", raised, 1.2, 1.0),)
        return ToteProgram(
            self.candidate,
            (*before, *station.move(start, neutral, linear, angular)),
            object_position=position,
        )

    def prepare(self, actual: KeypointPoses, now: float) -> ToteProgram:
        measured = self.fresh(now)
        obj = measured.observation
        assert obj.object_orientation is not None
        self.entry = measured.frame.task(actual)
        self.pickup = KeypointPoses(
            np.array([obj.object_position]), np.array([obj.object_orientation])
        )
        candidate = self.candidate
        self.destination = TASK_COUNTER
        self.destination_quat = COUNTER_QUAT
        if self.site is SAGE or measured.table_fixture:
            candidate = candidate.for_table()
            self.destination = self.pickup.positions[0]
            self.destination_quat = self.pickup.orientations[0]
            stages = table_stages(candidate, self.entry, self.pickup, self.destination)
        else:
            stages = tote_stages(
                candidate,
                self.entry,
                self.pickup,
                self.destination - self.pickup.positions[0],
                destination_orientation=self.destination_quat,
            )
        program = ToteProgram(candidate, stages, object_position=obj.object_position)
        program.stop_after = "lift"
        return program

    def start(
        self, action: Action, execution: ProgramExecution, *, previous: KeypointPoses | None = None
    ) -> ActionResult:
        target = self.site.key(action.target)
        if action.verb == "pick" and target != self.site.tote:
            raise ValueError("Select the tote at the current table edge")
        if action.verb == "pick" or action.verb in FREE_MOVES:
            self.execution = execution
        elif (
            execution is not self.execution
            or not execution.running
            or not isinstance(execution.program, ToteProgram)
            or not execution.program.waiting
        ):
            raise ValueError("No matching verified load is waiting")
        elif execution.program.carried:
            if action.verb != "place" or previous is None or self.latest is None:
                raise ValueError("The original route expired when walking began")
            key, surface, goal, blocked = self._landing(self.latest)
            if blocked or target != key:
                raise ValueError(blocked or "The tote moved away from the selected spot")
            # The packaged counter drift was measured in this task frame.
            # Do not rotate that calibration onto an unrelated approach.
            reference = Rotation.from_quat(COUNTER_QUAT, scalar_first=True)
            desired = Rotation.from_quat(goal.orientations[0], scalar_first=True)
            execution.program.land(
                self.latest.frame.task(previous),
                self.latest.observation,
                goal,
                counter_aligned=surface is COUNTER
                and (reference.inv() * desired).magnitude() <= PICKUP_ANGLE_RAD,
            )
            self.destination, self.destination_quat = goal.positions[0], goal.orientations[0]
        elif target == "counter" and (
            self.site is SAGE or (self.latest and self.latest.table_fixture)
        ):
            raise ValueError("No counter in the measured workspace")
        elif action.verb == "carry" and target == "counter":
            execution.program.resume(stop_after="carry")
        elif action.verb == "place" and (target == "source" or target in TABLE_MARKS):
            assert self.entry is not None and self.pickup is not None
            if target != "source" and target not in self._marks():
                raise ValueError("Placement outside the reviewed area")
            self.destination = self._marks().get(target, self.pickup.positions[0])
            self.destination_quat = self.pickup.orientations[0]
            self._table_return(execution.program)
        elif action.verb == "place" and target == "counter":
            execution.program.resume()
        else:
            raise ValueError("Unknown placement target")
        self._released_since = None
        self._separation = Separation()
        self._detached = False
        self._rise = 0.0
        self._trim[:] = 0
        self._preview = None
        self.revision = uuid.uuid4().hex
        self.current = ActionResult(
            id=self.revision,
            action=action,
            state="running",
            phase=execution.program.phase,
            detail="Following the selected reference",
        )
        return self.current

    def _table_return(self, program: ToteProgram) -> None:
        assert self.entry is not None and self.pickup is not None
        # Continue from the existing grasp, carrying its corrections through
        # release. Do not replay pickup or install a second control task.
        candidate = self.candidate.for_table()
        stages = table_stages(candidate, self.entry, self.pickup, self.destination)
        program.candidate = candidate
        program.stages = stages
        program.resume()

    def refresh(self, actual: KeypointPoses | None = None) -> None:
        """Latch the physical outcome on the control tick, independent of status readers."""
        run, current = self.execution, self.current
        if run is None or current is None:
            return
        if run.state == "cancelled":
            # A recovery starts from the interrupted state. It has a new
            # action ID and must still terminate if a physical gate fails.
            if current.state == "running" or self.state in ("lifted", "at_counter"):
                detail = run.reason or "Motion stopped"
                if self.possession and self.possession.state == "held" and self.latest:
                    self.possession = self.latest.evidence(
                        current,
                        self.possession,
                        "unconfirmed",
                        detail,
                        method=self.possession.method,
                    )
                if current.state == "running":
                    self.finish("cancelled", detail, "interrupted")
                else:
                    # Walk/stop or a slip after the verified lift changes
                    # possession. It cannot change a completed action receipt.
                    self.state, self.revision = "interrupted", uuid.uuid4().hex
            return
        if current.state != "running":
            return
        if run.program.waiting:
            if run.program.phase == "lift":
                self.finish("succeeded", "Bilateral grasp and lift measured", "lifted")
                if self.latest and self.current:
                    self.possession = self.latest.evidence(
                        self.current,
                        None,
                        "held",
                        self.current.detail,
                        method="Bilateral rim grasp",
                    )
            else:
                self.finish("succeeded", "Tote held over the counter", "at_counter")
        elif run.state == "completed":
            if current.action.verb in FREE_MOVES:
                assert self.station is not None
                if actual is None or self.latest is None:
                    self.finish("failed", "Missing measured stance", "interrupted")
                    return
                pose = self.latest.frame.task(actual)
                root, quat = pose.positions[0], pose.orientations[0]
                blocked = self.station.admission(root, quat, self.latest) or self.station.alignment(
                    root, quat
                )
                goal = run.program.stages[-1].target
                hand_error = np.max(
                    np.linalg.norm(pose.positions[4:6] - goal.positions[:2], axis=1)
                )
                if self.station.counter and current.action.verb == "recover":
                    if not self.latest.resting_on_counter():
                        blocked = blocked or "Counter support changed during withdrawal"
                if hand_error > 0.11:
                    blocked = blocked or f"Hands {hand_error * 100:.0f} cm from rest"
                if blocked:
                    self.finish("failed", blocked, "interrupted")
                else:
                    state = "ready"
                    if self.station.counter:
                        state = "retreated" if current.action.verb == "recover" else "delivered"
                    self.finish("succeeded", "Stance and hand clearance verified", state)
                return
            if self._released_since is None or self.last_capture - self._released_since < 1.0:
                self.finish(
                    "failed",
                    f"Stable, hands-free support lasted {0.0 if self._released_since is None else self.last_capture - self._released_since:.2f} s of the required 1.00 s",
                    "interrupted",
                )
            else:
                self.finish(
                    "succeeded",
                    "Stable support measured after release",
                    "placed" if self.destination[2] == COUNTER.height else "set_down",
                )
        elif current.phase != run.program.phase:
            self.current = current.model_copy(update={"phase": run.program.phase})

    def finish(self, outcome: str, detail: str, state: str) -> None:
        assert self.current is not None
        if self.latest and self.possession and self.possession.state in ("held", "unconfirmed"):
            if state in ("placed", "set_down") or (
                self.current.action.verb == "recover" and outcome == "succeeded"
            ):
                self.possession = self.latest.evidence(
                    self.current, self.possession, "released", detail, method=self.possession.method
                )
            elif outcome == "failed" and self.possession.state == "held":
                self.possession = self.latest.evidence(
                    self.current,
                    self.possession,
                    "unconfirmed",
                    detail,
                    method=self.possession.method,
                )
        self.state, self.revision = state, uuid.uuid4().hex
        self.current = self.current.model_copy(
            update={"state": outcome, "detail": detail, "phase": state}
        )
