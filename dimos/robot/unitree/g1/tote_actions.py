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

Observations and the evaluated program use apartment coordinates. The ordinary
policy and all of its manual inputs keep using spawn-relative odometry.
"""

from dataclasses import dataclass
from math import hypot
from pathlib import Path
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.models import MODEL_DIR
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import FivePointTrajectory, WorldTrajectory
from dimos.robot.unitree.g1.tote_artifact import load_tote_candidate
from dimos.robot.unitree.g1.tote_execution import (
    TASK_COUNTER,
    TASK_OBJECT,
    TASK_ROOT,
    ToteExecution,
)
from dimos.robot.unitree.g1.tote_program import (
    StageName,
    ToteObservation,
    ToteProgram,
    ToteStage,
    table_stages,
    tote_stages,
)
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject, NearbyBody
from dimos.simulation.scenes.kitchen_living.table import SMALL_SIZE, TableFixture
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult, Position

TOTE = "tote_sand"
COUNTER_QUAT = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
SMALL_TOTE = Path(__file__).parent / "assets" / "small_tote.json"
MAX_AGE = 0.1


@dataclass(frozen=True)
class ApartmentFrame:
    """Rigid transform from spawn to the apartment. Poses here are scalar-first."""

    origin: FloatArray
    rotation: Rotation

    @classmethod
    def from_object(cls, message: KitchenObject) -> "ApartmentFrame":
        pose = np.asarray(message.main_pose)
        rotation = Rotation.from_quat(pose[3:])
        if np.linalg.norm(rotation.apply([0, 0, 1]) - [0, 0, 1]) > 1e-5:
            raise ValueError("Object interaction requires a gravity-aligned spawn")
        return cls(pose[:3], rotation)

    def world(self, poses: KeypointPoses) -> KeypointPoses:
        return KeypointPoses(
            self.rotation.apply(poses.positions) + self.origin,
            (self.rotation * Rotation.from_quat(poses.orientations, scalar_first=True)).as_quat(
                scalar_first=True
            ),
        )

    def odom(self, poses: KeypointPoses) -> KeypointPoses:
        inv = self.rotation.inv()
        return KeypointPoses(
            inv.apply(poses.positions - self.origin),
            (inv * Rotation.from_quat(poses.orientations, scalar_first=True)).as_quat(
                scalar_first=True
            ),
        )

    def local_walk(self, path: FivePointTrajectory) -> FivePointTrajectory:
        local = self.odom(
            KeypointPoses(path.positions.reshape(-1, 3), path.orientations.reshape(-1, 4).copy())
        )
        return FivePointTrajectory(
            local.positions.reshape(path.positions.shape),
            local.orientations.reshape(path.orientations.shape),
        )


@dataclass(frozen=True)
class Measurement:
    observation: ToteObservation
    robot_force: float
    speed: float
    spin: float
    frame: ApartmentFrame
    neighbors: tuple[NearbyBody, ...] | None
    table_fixture: TableFixture | None = None

    @classmethod
    def read(cls, message: KitchenObject, captured_at: float) -> "Measurement":
        sample = message.snapshot
        if (
            sample.backend != "mujoco"
            or sample.entity != TOTE
            or message.body_path != f"/apartment/{TOTE}"
            or message.frame_id != "apartment"
        ):
            raise ValueError("Expected the sand tote in the simulated apartment")
        if not np.allclose(message.size, SMALL_SIZE, atol=1e-5, rtol=0):
            raise ValueError("This grasp needs the 30 x 20 x 15 cm tote")
        if (
            abs(np.linalg.norm(sample.pose[3:]) - 1) > 1e-5
            or abs(np.linalg.norm(message.main_pose[3:]) - 1) > 1e-5
        ):
            raise ValueError("Invalid object or spawn orientation")
        fingers = {
            f"main/{side}_hand/finger_{i}": 0.0 for side in ("left", "right") for i in (1, 2)
        }
        support = robot = 0.0
        for contact in sample.contacts:
            if contact.body_a == message.body_path:
                other, up = contact.body_b, -contact.normal_on_b[2]
            elif contact.body_b == message.body_path:
                other, up = contact.body_a, contact.normal_on_b[2]
            else:
                raise ValueError("Contact is unrelated to the selected tote")
            if other in fingers:
                fingers[other] += contact.normal_force_n
            if other.startswith("main/"):
                robot += contact.normal_force_n
            if other == "world":
                support += max(0.0, up) * contact.normal_force_n
        # The tote frame lies at the bottom centre. The enclosing rectangle is
        # conservative for the lift gate. The evaluator uses actual mesh points.
        x, y, z, qx, qy, qz, qw = sample.pose
        attitude = Rotation.from_quat([qx, qy, qz, qw])
        zx, zy, zz = attitude.as_matrix()[2]
        low = z - abs(zx) * 0.15 - abs(zy) * 0.10 + min(0.0, zz) * 0.15
        l1, l2, r1, r2 = fingers.values()
        return cls(
            ToteObservation(
                time=captured_at,
                object_position=(x, y, z),
                object_orientation=(qw, qx, qy, qz),
                finger_forces=(min(l1, l2), min(r1, r2)),
                support_force=support,
                clearance=float(
                    low
                    - (
                        message.table_fixture.table_m[2]
                        if message.table_fixture
                        else TASK_OBJECT[2]
                    )
                ),
                robot_force=robot,
            ),
            robot,
            float(np.linalg.norm(sample.velocity[:3])),
            float(np.linalg.norm(sample.velocity[3:])),
            ApartmentFrame.from_object(message),
            message.neighbors,
            message.table_fixture,
        )

    def blocked(self, source: FloatArray, goal: FloatArray) -> str | None:
        """Check dynamic clutter over the local swept tote and gripper volume.

        The static aisle, reach and support are independently qualified. This
        check applies to short table moves only, never the walk to the counter.
        """
        if self.neighbors is None:
            return "Waiting for all movable objects"
        # Allow ±0.1 rad yaw, the grippers outside both rims, and 2 cm of
        # tracking margin. The local grasp raises the tote about 8 cm.
        dx, dy, _ = SMALL_SIZE
        x0, x1 = sorted((source[0], goal[0]))
        y0, y1 = sorted((source[1], goal[1]))
        base = min(source[2], goal[2])
        for body in self.neighbors:
            x, y, z = body.position
            gap = hypot(
                max(0, x0 - x - dx / 2 - 0.035, x - x1 - dx / 2 - 0.035),
                max(0, y0 - y - dy / 2 - 0.065, y - y1 - dy / 2 - 0.065),
                max(0, base - z - 0.02, z - base - 0.38),
            )
            if gap <= body.radius_m:
                return f"Path blocked by {body.name.replace('_', ' ')}"
        return None

    def resting_on_counter(self) -> bool:
        """Local withdrawal only. A tote at rest can still miss the delivery goal."""
        obs = self.observation
        position = np.asarray(obs.object_position)
        # Keep the entire footprint inside the clear patch of the right-hand
        # counter, away from the sink and jars. Do not reuse the delivery test
        # for this decision, or use these bounds to declare a delivery.
        return bool(
            self.table_fixture is None
            and np.all(np.abs(position - TASK_COUNTER) <= (0.08, 0.06, 0.012))
            and obs.support_force >= 6.0
            and self.released_at(position, COUNTER_QUAT, hands_clear=False)
            and not self.blocked(position, position)
        )

    def released_at(
        self, goal: FloatArray, orientation: FloatArray, *, hands_clear: bool = True
    ) -> bool:
        obs = self.observation
        assert obs.object_orientation is not None
        rotation = Rotation.from_quat(obs.object_orientation, scalar_first=True)
        return bool(
            np.max(np.abs(np.asarray(obs.object_position) - goal)) <= 0.03
            and (rotation.inv() * Rotation.from_quat(orientation, scalar_first=True)).magnitude()
            < 0.15
            and self.speed <= 0.02
            and self.spin <= 0.1
            and (not hands_clear or self.robot_force <= 0.5)
            and obs.support_force >= 1.0
        )


def _point(vector: FloatArray) -> Position:
    return float(vector[0]), float(vector[1]), float(vector[2])


# Only the clear outer strip on the sorting table has been checked for this
# tote, wrist reach and posture. The long loaded walk still starts at centre.
TABLE_OFFSETS_MM = {
    "table_left": 145,
    **{f"table_l{mm}": mm for mm in range(130, 0, -10)},
    "table_center": 0,
}
TABLE_MARKS = {
    key: TASK_OBJECT - np.array([0.0, mm * 0.001, 0.0]) for key, mm in TABLE_OFFSETS_MM.items()
}
TABLE_LABELS = {"table_left": "Place left", "table_center": "Place at centre"}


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
COUNTER_STAND = TASK_COUNTER + np.array([0.0, -0.70, TASK_ROOT[2] - TASK_COUNTER[2]])


@dataclass(frozen=True)
class Station:
    """A bounded empty-handed move in the apartment's clear aisle."""

    root: FloatArray
    heading: float
    counter: bool = False

    @classmethod
    def table(cls, position: FloatArray, *, step_back: bool = False) -> "Station":
        # Re-align with observed lateral displacement. Do not follow a tote
        # that was dropped outside the supported pickup strip.
        x = TASK_ROOT[0] + (0.32 if step_back else 0)
        return cls(np.array([x, float(position[1]), TASK_ROOT[2]]), np.pi)

    def errors(self, root: FloatArray, quat: FloatArray) -> tuple[float, float]:
        yaw = Rotation.from_quat(quat, scalar_first=True).as_euler("xyz")[2]
        return float(np.linalg.norm(root[:2] - self.root[:2])), abs(
            float(np.arctan2(np.sin(yaw - self.heading), np.cos(yaw - self.heading)))
        )

    def alignment(self, root: FloatArray, quat: FloatArray) -> str | None:
        distance, angle = self.errors(root, quat)
        if distance > 0.06 or abs(root[2] - self.root[2]) > 0.10 or angle > 0.12:
            return f"Outside approach by {distance * 100:.0f} cm, heading error {np.degrees(angle):.0f}°"
        return None

    def admission(
        self, root: FloatArray, quat: FloatArray, evidence: Measurement, *, releasing: bool = False
    ) -> str | None:
        if releasing and evidence.observation.support_force < 6:
            return "Cannot release until the tote is resting on the support"
        if (not releasing and evidence.robot_force > 0.5) or evidence.observation.support_force < 1:
            return "Step requires clear hands and a supported tote"
        if evidence.spin > 0.1 or evidence.speed > 0.02:
            return "Wait for the tote to settle"
        _, angle = self.errors(root, quat)
        x, y, z = root
        vertical = Rotation.from_quat(quat, scalar_first=True).as_matrix()[2, 2]
        if abs(z - self.root[2]) > 0.10 or vertical < 0.94:
            return "An upright stance is required"
        if self.counter:
            if abs(x - self.root[0]) > 0.22 or not 1.65 <= y <= 2.25 or angle > 0.5:
                return "Face the counter within the clear aisle"
        elif not -0.08 <= x <= 1.05 or abs(y - self.root[1]) > 0.52 or angle > 1.15:
            return "Drive to the approach aisle in front of the pickup table"
        return None

    def move(
        self,
        start: KeypointPoses,
        neutral: KeypointPoses,
        linear_limit: float,
        angular_limit: float,
    ) -> tuple[ToteStage, ...]:
        """Retreat clear of the rim before lowering the hands alongside the body."""
        rotation = Rotation.from_euler("z", self.heading)
        indices = [4, 5, 1]
        folded = KeypointPoses(
            rotation.apply(neutral.positions[indices]) + self.root,
            (
                rotation * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)
            ).as_quat(scalar_first=True),
        )
        stages: list[ToteStage] = []
        positions, quats = start.positions.copy(), start.orientations.copy()

        def add(name: StageName, target: KeypointPoses) -> None:
            segment = WorldTrajectory(
                KeypointPoses(positions, quats), target.positions, target.orientations, 1.0
            )
            seconds = max(
                1.3,
                segment.peak_linear_speed / min(0.22, linear_limit * 0.95),
                segment.peak_angular_speed / min(0.85, angular_limit * 0.95),
            )
            stages.append(ToteStage(name, target, seconds, 1))
            positions[indices] = target.positions
            quats[indices] = target.orientations

        # A horizontal return from the rim at grasp height would hook a pad.
        world_to_body = rotation.inv()
        # Measure extension from the work edge. A backward step moves the
        # destination root farther from that edge even with relaxed arms.
        approach = self.root if self.counter else TASK_ROOT
        forward = world_to_body.apply(positions[4:6] - approach)[:, 0]
        if float(np.max(forward)) > 0.24:
            raised = positions[indices].copy()
            raised[:2, 2] = np.maximum(
                raised[:2, 2], (TASK_COUNTER[2] if self.counter else TASK_OBJECT[2]) + 0.385
            )
            if np.max(raised[:2, 2] - positions[4:6, 2]) > 0.005:
                add("withdraw", KeypointPoses(raised, quats[indices]))
            ready = folded.positions.copy()
            ready[:2, 2] = raised[:2, 2]
            ready[:2] += rotation.apply([0.105, 0, 0])
            add("withdraw", KeypointPoses(ready, folded.orientations))
        add("align", folded)
        return tuple(stages)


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
        self.revision = uuid.uuid4().hex
        self.latest: Measurement | None = None
        self.problem: str | None = "Waiting for measured tote contacts"
        self.last_capture = -float("inf")
        self.execution: ToteExecution | None = None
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

    def observe(self, message: KitchenObject, now: float, wall: float) -> None:
        if message.snapshot.entity != TOTE:
            return
        capture = message.snapshot.ts
        if capture <= self.last_capture:
            return
        age = wall - capture
        try:
            if not -0.005 <= age <= MAX_AGE:
                raise ValueError("Object capture clock is stale or ahead of the host")
            measurement = Measurement.read(message, now - max(age, 0.0))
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
            self.problem = str(exc)
            self._resting_since = self._released_since = None
            return
        self.latest, self.last_capture, self.problem = measurement, capture, None
        # A dropped sample cannot extend the measured release dwell.
        if self._last_sample is None or capture - self._last_sample > 0.04 + 1e-6:
            self._resting_since = self._released_since = None
        self._last_sample = capture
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

    @staticmethod
    def _table_reason(evidence: Measurement) -> str | None:
        obs = evidence.observation
        assert obs.object_orientation is not None
        x, y, z = obs.object_position
        if layout := evidence.table_fixture:
            if (
                abs(layout.table_m[2] - TASK_OBJECT[2]) > 0.03
                or abs(layout.table_m[0] / 2 - layout.pickup_m[0] - 0.29) > 0.035
            ):
                return "This grasp needs the reviewed table height and edge distance"
            low, high = layout.clear_interval_m
            if not low - 0.03 <= y - TASK_OBJECT[1] <= high + 0.03:
                return "Tote outside the reviewed strip"
        if (
            max(abs(x - TASK_OBJECT[0]), abs(z - TASK_OBJECT[2])) > 0.03
            or not TABLE_MARKS["table_left"][1] - 0.03 <= y <= TASK_OBJECT[1] + 0.03
            or Rotation.from_quat(obs.object_orientation, scalar_first=True).magnitude() > 0.10
        ):
            return "The tote is outside the evaluated pickup region"
        if obs.support_force < 1 or evidence.speed > 0.02 or evidence.spin > 0.1:
            return "Wait for the tote to settle on the table"
        position = np.asarray(obs.object_position)
        return evidence.blocked(position, position)

    def _marks(self) -> dict[str, FloatArray]:
        if not self.latest or not self.latest.table_fixture:
            return TABLE_MARKS
        layout = self.latest.table_fixture
        low, high = layout.clear_interval_m
        return {
            key: np.array([goal[0], goal[1], layout.table_m[2]])
            for key, goal in TABLE_MARKS.items()
            if low - 1e-8 <= goal[1] - TASK_OBJECT[1] <= high + 1e-8
        }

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
        station = Station.table(position)
        retreat = Station(COUNTER_STAND, np.pi / 2, True)
        releasing = bool(obj and obj.robot_force > 0.5 and self.state == "interrupted")
        detail = "Waiting for the sand tote"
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
            pickup_reason = approach_reason or station.alignment(robot, rotation)
            withdraw_reason = approach_reason
            distance, turn = station.errors(robot, rotation)
            if distance > 0.21 or turn > 0.18:
                withdraw_reason = withdraw_reason or "Line up at the table before backing away"
            back_reason = retreat.admission(robot, rotation, obj, releasing=releasing)
            if self.state == "interrupted":
                back_reason = back_reason or self._counter_recovery()
            elif not obj.released_at(TASK_COUNTER, COUNTER_QUAT):
                back_reason = back_reason or "Need a stable, released tote at the counter"
            left, right = obs.finger_forces
            detail = f"Grip L {left:.1f} N · R {right:.1f} N · Support {obs.support_force:.1f} N"
        reading = reason or detail
        if self.current and self.current.state == "running":
            if self.execution and self.execution.program.wait_reason:
                reading = self.execution.program.wait_reason
            reason = reason or "An action is running"
        if self.state in ("lifted", "at_counter") and obj is not None:
            feedback = self.candidate.feedback
            assert feedback is not None
            if (
                min(obj.observation.finger_forces) < feedback.grasp_force
                or obj.observation.support_force > 0.5
            ):
                reason = reason or "A free, bilateral grasp is required"

        def offer(
            verb: str,
            target: str,
            label: str,
            name: str,
            anchor: FloatArray,
            requires: tuple[str, ...],
            produces: str,
            blocked: str | None = None,
            *,
            region: str | None = None,
            footprint: tuple[tuple[float, float], ...] | None = None,
        ) -> ActionOffer:
            return ActionOffer(
                verb=verb,
                target=target,
                label=label,
                object_name=name,
                position=_point(anchor),
                region=region,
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
        if abs(source[1] - TASK_OBJECT[1]) > 0.035:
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
                TABLE_LABELS.get(key, f"Place · {TABLE_OFFSETS_MM[key] // 10} cm left"),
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
                    station.root,
                    ("interrupted",),
                    "ready",
                    approach_reason,
                ),
                offer(
                    "recover",
                    "counter",
                    "Release and retreat" if releasing else "Back away",
                    "Kitchen counter",
                    retreat.root,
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
                        "Sand tote",
                        position,
                        ("interrupted",),
                        "ready",
                        "Below table height. Floor pickup unavailable",
                    ),
                )
        offers = (
            offer(
                "pick", TOTE, "Pick up", "Sand tote", position, ("ready",), "lifted", pickup_reason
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
            ),
            offer(
                "place",
                "counter",
                "Place here",
                "Kitchen counter",
                TASK_COUNTER,
                ("at_counter",),
                "placed",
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
                "Pickup stance",
                station.root,
                ("ready", "set_down"),
                "ready",
                approach_reason,
            ),
            offer(
                "step_back",
                "table",
                "Back away",
                "Pickup table",
                Station.table(position, step_back=True).root,
                ("ready", "set_down"),
                "ready",
                withdraw_reason,
            ),
            offer(
                "step_back",
                "counter",
                "Step back",
                "Kitchen counter",
                retreat.root,
                ("placed",),
                "delivered",
                back_reason,
            ),
            *table_offers,
            *recovery,
        )
        if obj and obj.table_fixture:
            # No counter, validated aisle or counter recovery in a local survey.
            offers = tuple(item for item in offers if item.target != "counter")
        return ActionContext(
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
        station = (
            Station.table(np.asarray(position), step_back=action.verb == "step_back")
            if action.target == "table"
            else Station(COUNTER_STAND, np.pi / 2, True)
        )
        self.station = station
        start = measurement.frame.world(previous)
        before: tuple[ToteStage, ...] = ()
        if action.verb == "recover" and station.counter:
            if reason := self._counter_recovery():
                raise ValueError(reason)
        if action.verb == "recover" and (station.counter or measurement.robot_force > 0.5):
            if measurement.observation.support_force < 6:
                raise ValueError("A suspended tote cannot be released")
            previous_target = KeypointPoses(
                start.positions[[4, 5, 1]], start.orientations[[4, 5, 1]]
            )
            before = (ToteStage("open_grip", previous_target, 1.0, 1.0),)
            if measurement.robot_force > 0.5:
                # After the pinch opens a pad can still press on the rim.
                # Relieve it vertically before any horizontal movement.
                positions = start.positions.copy()
                positions[4:6, 2] += 0.04
                start = KeypointPoses(positions, start.orientations)
                target = KeypointPoses(positions[[4, 5, 1]], previous_target.orientations)
                before += (ToteStage("clear_rim", target, 1.2, 1.0),)
        return ToteProgram(
            self.candidate,
            (*before, *station.move(start, neutral, linear, angular)),
            object_position=position,
        )

    def prepare(self, actual: KeypointPoses, now: float) -> ToteProgram:
        measured = self.fresh(now)
        obj = measured.observation
        assert obj.object_orientation is not None
        self.entry = measured.frame.world(actual)
        self.pickup = KeypointPoses(
            np.array([obj.object_position]), np.array([obj.object_orientation])
        )
        candidate = self.candidate
        self.destination = TASK_COUNTER
        self.destination_quat = COUNTER_QUAT
        if measured.table_fixture:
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

    def start(self, action: Action, execution: ToteExecution) -> ActionResult:
        if action.verb == "pick" or action.verb in FREE_MOVES:
            self.execution = execution
        elif (
            execution is not self.execution
            or not execution.running
            or not execution.program.waiting
        ):
            raise ValueError("No matching verified load is waiting")
        elif action.target == "counter" and self.latest and self.latest.table_fixture:
            raise ValueError("No counter in the measured workspace")
        elif action.verb == "carry":
            execution.program.resume(stop_after="carry")
        elif action.target == "source" or action.target in TABLE_MARKS:
            assert self.entry is not None and self.pickup is not None
            if action.target != "source" and action.target not in self._marks():
                raise ValueError("Placement outside the reviewed area")
            self.destination = self._marks().get(action.target, self.pickup.positions[0])
            self.destination_quat = self.pickup.orientations[0]
            self._table_return(execution.program)
        elif action.verb == "place" and action.target == "counter":
            execution.program.resume()
        else:
            raise ValueError("Unknown placement target")
        self._released_since = None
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
            if current.state != "cancelled":
                self.finish("cancelled", run.reason or "Motion stopped", "interrupted")
            return
        if current.state != "running":
            return
        if run.program.waiting:
            if run.program.phase == "lift":
                self.finish("succeeded", "Bilateral grasp and lift measured", "lifted")
            else:
                self.finish("succeeded", "Tote held over the counter", "at_counter")
        elif run.state == "completed":
            if current.action.verb in FREE_MOVES:
                assert self.station is not None
                if actual is None or self.latest is None:
                    self.finish("failed", "Missing measured stance", "interrupted")
                    return
                pose = self.latest.frame.world(actual)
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
                    "placed" if current.action.target == "counter" else "set_down",
                )
        elif current.phase != run.program.phase:
            self.current = current.model_copy(update={"phase": run.program.phase})

    def finish(self, outcome: str, detail: str, state: str) -> None:
        assert self.current is not None
        self.state, self.revision = state, uuid.uuid4().hex
        self.current = self.current.model_copy(
            update={"state": outcome, "detail": detail, "phase": state}
        )
