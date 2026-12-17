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

"""Measured poses, support and bounded approach moves in the kitchen."""

from dataclasses import dataclass
from math import cos, hypot, sin
from typing import Literal

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.manipulation.grasping.rim import RimApproach
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.robot.unitree.g1.manipulation import ObjectObservation, PoseStage
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory
from dimos.robot.unitree.g1.tote_execution import TASK_COUNTER, TASK_OBJECT, TASK_ROOT
from dimos.robot.unitree.g1.tote_program import StageName
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject, NearbyBody
from dimos.simulation.scenes.kitchen_living.table import (
    COUNTER as COUNTER,
    PICKUP_XY,
    RIMMED_TOTES,
    SAGE_XY,
    SMALL_SIZE,
    TABLE as TABLE,
    TableFixture,
)
from dimos.spec.actions import ActionResult, Possession

MAX_AGE = 0.1
MAX_SAMPLE_GAP = 0.04 + 1e-6
HoldState = Literal["held", "unconfirmed", "lost", "released"]
TABLE_DEPTH_M = 0.05


# Centre of the clear turning bay between the sorting table and counter.
AISLE_TURN_Y = 1.21


@dataclass(frozen=True)
class PickupSite:
    """Stable object identity and coordinates for previously saved table marks.

    Only the original far-end marks use a half turn. The measured pose
    and the current support decide if and where a new grasp is possible.
    """

    tote: str
    label: str
    center: tuple[float, float]
    half_turn: bool = False
    roles: TransferRoles | None = None

    @classmethod
    def surveyed(cls, roles: TransferRoles) -> "PickupSite":
        return cls(roles.item, roles.item_name, PICKUP_XY, roles=roles)

    def in_scene(self, point: FloatArray) -> FloatArray:
        if not self.half_turn and self.center == PICKUP_XY:
            return point
        dx, dy = point[:2] - TASK_OBJECT[:2]
        x, y = self.center
        if self.half_turn:
            dx, dy = -dx, -dy
        return np.array([x + dx, y + dy, point[2]])

    def in_task(self, point: FloatArray) -> FloatArray:
        if not self.half_turn and self.center == PICKUP_XY:
            return point
        if self.half_turn:
            # A half turn about the midpoint is its own inverse.
            return self.in_scene(point)
        dx, dy = point[:2] - self.center
        return np.array([TASK_OBJECT[0] + dx, TASK_OBJECT[1] + dy, point[2]])

    def target(self, key: str) -> str:
        # Preserve existing routine IDs. An old action must never pick or
        # place another tote just because the operator walked around the table.
        if self.roles:
            if key == "table":
                return self.roles.source
            if key == "counter":
                return self.roles.destination
        return key if self == SAND else f"{self.tote}/{key}"

    def key(self, target: str) -> str:
        if target == self.tote:
            return target
        if self.roles:
            if target == self.roles.source:
                return "table"
            if target == self.roles.destination:
                return "counter"
        key = target.rsplit("/", 1)[-1]
        if not key or key.startswith("tote_") or self.target(key) != target:
            raise ValueError("This target belongs to another pickup")
        return key


TOTE_SITES = {
    name: PickupSite(name, label, SAGE_XY, half_turn=True)
    if name == "tote_sage"
    else PickupSite(name, label, PICKUP_XY)
    for name, label in RIMMED_TOTES.items()
}
SAND = TOTE_SITES["tote_sand"]
SAGE = TOTE_SITES["tote_sage"]
HALF_TURN = Rotation.from_quat([0, 0, 1, 0])
COUNTER_QUAT = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)


@dataclass(frozen=True)
class TaskFrame:
    """Rigid transform from spawn to the task coordinates. Poses here are scalar-first."""

    origin: FloatArray
    rotation: Rotation

    @classmethod
    def from_object(cls, message: KitchenObject, site: PickupSite | None = None) -> "TaskFrame":
        pose = np.asarray(message.main_pose)
        rotation = Rotation.from_quat(pose[3:])
        if np.linalg.norm(rotation.apply([0, 0, 1]) - [0, 0, 1]) > 1e-5:
            raise ValueError("Object interaction requires a gravity-aligned spawn")
        if site is None:
            return cls(pose[:3], rotation)
        return cls(site.in_task(pose[:3]), HALF_TURN * rotation if site.half_turn else rotation)

    def task(self, poses: KeypointPoses) -> KeypointPoses:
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


def table_path_blocked(
    source: FloatArray,
    goal: FloatArray,
    layout: TableFixture | None,
    neighbors: tuple[NearbyBody, ...] = (),
    *,
    yaw: float = 0.0,
) -> str | None:
    """Conservative sweep of the carried tote and both grippers on a short move.

    The measured table may have fixed exclusions. The apartment reports
    nearby movable bodies instead. Neither check covers the walk or arms.
    """
    # Allow ±0.1 rad yaw, open jaws outside both rims and tracking error.
    # The local grasp raises the tote about 8 cm.
    dx, dy, _ = layout.tote_m if layout else SMALL_SIZE
    mx, my = dx / 2 + 0.035, dy / 2 + 0.065
    # Project the two occupied axes into the scene after manual steering.
    c, s = abs(cos(yaw)), abs(sin(yaw))
    mx, my = mx * c + my * s, mx * s + my * c
    x0, x1 = sorted((source[0], goal[0]))
    y0, y1 = sorted((source[1], goal[1]))
    base = min(source[2], goal[2])
    if layout is not None:
        for box in layout.obstacles:
            x, y = box.xy
            lx, ly, _ = box.size_m
            if (
                x0 - mx <= x + lx / 2
                and x1 + mx >= x - lx / 2
                and y0 - my <= y + ly / 2
                and y1 + my >= y - ly / 2
            ):
                return f"Path blocked by {box.landmark.replace('_', ' ')}"
    for body in neighbors:
        x, y, z = body.position
        gap = hypot(
            max(0, x0 - x - mx, x - x1 - mx),
            max(0, y0 - y - my, y - y1 - my),
            max(0, base - z - 0.02, z - base - 0.38),
        )
        if gap <= body.radius_m:
            return f"Path blocked by {body.name.replace('_', ' ')}"
    return None


@dataclass
class Separation:
    """Only continuous, hands-free support can retire an interrupted grasp."""

    since: float | None = None

    def observe(self, stamp: float, gap: float, *, detached: bool) -> bool:
        if not detached:
            self.since = None
        elif self.since is None or gap > MAX_SAMPLE_GAP:
            self.since = stamp
        return self.since is not None and stamp - self.since >= 0.45


@dataclass(frozen=True)
class Measurement:
    observation: ObjectObservation
    robot_force: float
    velocity: tuple[float, float, float]  # linear velocity in the task frame
    spin: float
    frame: TaskFrame
    neighbors: tuple[NearbyBody, ...] | None
    table_fixture: TableFixture | None = None
    # Sum per hand for pushing. An opposing grip uses the smaller pad force.
    pad_loads: tuple[float, float] = (0.0, 0.0)
    # A geometric projection, independent of evidence of physical contact.
    surface: WorkSurface | None = None

    @property
    def speed(self) -> float:
        return hypot(*self.velocity)

    @property
    def tote_m(self) -> tuple[float, float, float]:
        """Registered outside dimensions for the opposed-rim grasp."""
        return self.table_fixture.tote_m if self.table_fixture else SMALL_SIZE

    @property
    def destination(self) -> WorkSurface | None:
        if self.table_fixture is None:
            return COUNTER
        return self.table_fixture.delivery.surface if self.table_fixture.delivery else None

    @property
    def at_destination(self) -> bool:
        return self.surface is not None and self.surface == self.destination

    @property
    def landing(self) -> FloatArray:
        if self.table_fixture is None:
            return TASK_COUNTER
        if not self.table_fixture.delivery:
            raise ValueError("This survey has no reviewed delivery surface")
        return np.asarray(self.table_fixture.delivery.goal)

    def evidence(
        self,
        current: ActionResult,
        previous: Possession | None,
        state: HoldState,
        detail: str,
        *,
        method: str,
        hand: int | None = None,
        commanded_finger_m: float | None = None,
        measured_finger_m: float | None = None,
    ) -> Possession:
        """Keep the original lift receipt when observing a later carry, placement or loss."""
        obs = self.observation
        if current.action.verb == "pick" and (not previous or previous.pickup.id != current.id):
            previous = None
        else:
            assert previous is not None
        tilt = None
        if obs.object_orientation:
            z = Rotation.from_quat(obs.object_orientation, scalar_first=True).as_matrix()[2, 2]
            tilt = float(np.degrees(np.arccos(np.clip(z, -1.0, 1.0))))
        return Possession(
            pickup=previous.pickup if previous else current,
            acquired_at=previous.acquired_at if previous else obs.time,
            observed_at=obs.time,
            observed_action_id=current.id,
            state=state,
            gripper="both" if hand is None else ("left", "right")[hand],
            method=method,
            detail=detail,
            grip_n=min(obs.finger_forces) if hand is None else obs.finger_forces[hand],
            support_n=obs.support_force,
            clearance_m=obs.clearance,
            tilt_deg=tilt,
            commanded_finger_m=commanded_finger_m,
            measured_finger_m=measured_finger_m,
        )

    @classmethod
    def read(
        cls, message: KitchenObject, captured_at: float, site: PickupSite = SAND
    ) -> "Measurement":
        expected = message.table_fixture.tote_m if message.table_fixture else SMALL_SIZE
        if not np.allclose(message.size, expected, atol=1e-5, rtol=0):
            raise ValueError(
                f"This grasp needs the {' x '.join(f'{n * 100:g}' for n in expected)} cm tote"
            )
        return cls._from_contacts(message, captured_at, site.tote, site)

    @classmethod
    def cylinder(
        cls,
        message: KitchenObject,
        captured_at: float,
        entity: str,
        *,
        diameter: float,
        height: float,
    ) -> "Measurement":
        """Read a centered cylinder on the apartment table using its collision shape."""
        if message.table_fixture or not np.allclose(
            message.size, (diameter, diameter, height), atol=1e-5, rtol=0
        ):
            raise ValueError("Unexpected cylinder dimensions or work surface")
        return cls._from_contacts(message, captured_at, entity, None)

    @classmethod
    def _from_contacts(
        cls, message: KitchenObject, captured_at: float, entity: str, site: PickupSite | None
    ) -> "Measurement":
        sample = message.snapshot
        if (
            sample.backend != "mujoco"
            or sample.entity != entity
            or message.body_path != f"/apartment/{entity}"
            or (site != SAND and message.table_fixture is not None)
            or message.frame_id != "apartment"
        ):
            raise ValueError(f"Expected {entity} at its reviewed simulated pickup")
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
                raise ValueError("Contact is unrelated to the selected object")
            if other in fingers:
                fingers[other] += contact.normal_force_n
            if other.startswith("main/"):
                robot += contact.normal_force_n
            if other == "world":
                support += max(0.0, up) * contact.normal_force_n
        x, y, z, qx, qy, qz, qw = sample.pose
        surface = message.surface
        vx, vy, vz = sample.velocity[:3]
        attitude = Rotation.from_quat([qx, qy, qz, qw])
        nearby = message.neighbors
        if site and site.half_turn:
            x, y, z = site.in_task(np.array([x, y, z]))
            vx, vy = -vx, -vy
            # Account for the opposite, equivalent lip. Preserve real pose
            # deviations, including pitch and roll, by changing both bases.
            attitude = HALF_TURN * attitude * HALF_TURN.inv()
            qx, qy, qz, qw = attitude.as_quat()
            if nearby is not None:
                nearby = tuple(
                    body.model_copy(
                        update={"position": tuple(site.in_task(np.asarray(body.position)))}
                    )
                    for body in nearby
                )
        zx, zy, zz = attitude.as_matrix()[2]
        if site is None:
            low = z - abs(zz) * message.size[2] / 2 - hypot(zx, zy) * message.size[0] / 2
        else:
            # The tote frame lies at the bottom centre. The evaluator uses actual mesh points.
            length, width, height = message.size
            low = z - (abs(zx) * length + abs(zy) * width) / 2 + min(0.0, zz) * height
        # Outside a support patch keep the reference table datum. This
        # preserves negative clearance after a drop and during recovery.
        datum = surface.height if surface is not None and z > 0.5 else TABLE.height
        l1, l2, r1, r2 = fingers.values()
        return cls(
            ObjectObservation(
                time=captured_at,
                object_position=(x, y, z),
                object_orientation=(qw, qx, qy, qz),
                finger_forces=(min(l1, l2), min(r1, r2)),
                support_force=support,
                clearance=float(low - datum),
                robot_force=robot,
            ),
            robot,
            (vx, vy, vz),
            float(np.linalg.norm(sample.velocity[3:])),
            TaskFrame.from_object(message, site),
            nearby,
            message.table_fixture,
            (l1 + l2, r1 + r2),
            surface,
        )

    def blocked(self, source: FloatArray, goal: FloatArray, *, yaw: float = 0.0) -> str | None:
        """Check the local scene over the local swept tote and gripper volume.

        The static aisle, reach and support are independently qualified. This
        check applies to short table moves only, never the walk to the counter.
        """
        if self.neighbors is None:
            return "Waiting for all movable objects"
        return table_path_blocked(source, goal, self.table_fixture, self.neighbors, yaw=yaw)

    def resting_on_counter(self) -> bool:
        """Local withdrawal only. A tote at rest can still miss the delivery goal."""
        obs = self.observation
        position = np.asarray(obs.object_position)
        # Keep the entire footprint inside the clear patch of the right-hand
        # counter, away from the sink and jars. Do not reuse the delivery test
        # for this decision, or use these bounds to declare a delivery.
        return bool(
            self.at_destination
            and np.all(np.abs(position - self.landing) <= (0.08, 0.06, 0.012))
            and obs.supported(6)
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
            and (not hands_clear or (self.robot_force <= 0.5 and obs.released))
            and obs.supported()
        )


COUNTER_STAND = TASK_COUNTER + np.array([0.0, -0.70, TASK_ROOT[2] - TASK_COUNTER[2]])


@dataclass(frozen=True)
class Station:
    """A bounded empty-handed move in the apartment's clear aisle."""

    root: FloatArray
    heading: float
    counter: bool = False

    @classmethod
    def at_rim(cls, position: FloatArray, approach: RimApproach) -> "Station":
        # Stand off before the final two-handed reaching steps. Both the
        # stance and the withdrawal follow the current edge normal.
        # On high worktops the relaxed grippers must clear the cabinet
        # while rotating from the hanging pose to the grasp orientation.
        high = bool(position[2] > TASK_ROOT[2])
        distance = max(0.59, approach.depth + (0.37 if high else 0.30))
        x, y = approach.offset(distance)
        return cls(
            np.array([position[0] + x, position[1] + y, TASK_ROOT[2]]), approach.yaw + np.pi, high
        )

    def back(self, distance: float) -> "Station":
        offset = Rotation.from_euler("z", self.heading).apply([-distance, 0, 0])
        return Station(self.root + offset, self.heading, self.counter)

    @property
    def floor(self) -> FloatArray:
        """Map anchor for the stance. The motion still targets the pelvis."""
        return np.array([self.root[0], self.root[1], 0.0])

    @property
    def footprint(self) -> tuple[tuple[float, float], ...]:
        """A directional floor marker. The point faces the work surface."""
        forward = np.array([np.cos(self.heading), np.sin(self.heading)])
        left = np.array([-forward[1], forward[0]])
        # Show where to stand and face, without implying exact sole contacts.
        outline = ((0.21, 0), (0.08, 0.15), (-0.12, 0.15), (-0.12, -0.15), (0.08, -0.15))
        points = (x * forward + y * left for x, y in outline)
        return tuple((float(p[0]), float(p[1])) for p in points)

    def turn(self, quat: FloatArray) -> float:
        """Shortest signed turn in radians from the measured facing direction."""
        yaw = Rotation.from_quat(quat, scalar_first=True).as_euler("xyz")[2]
        return float(np.arctan2(np.sin(self.heading - yaw), np.cos(self.heading - yaw)))

    def guidance(self, quat: FloatArray) -> str:
        turn = np.degrees(self.turn(quat))
        if abs(turn) < 6:
            return "Keep this heading"
        return f"Turn {'left' if turn > 0 else 'right'} {abs(turn):.0f}° at the marker"

    def errors(self, root: FloatArray, quat: FloatArray) -> tuple[float, float]:
        return float(np.linalg.norm(root[:2] - self.root[:2])), abs(self.turn(quat))

    def alignment(self, root: FloatArray, quat: FloatArray) -> str | None:
        distance, angle = self.errors(root, quat)
        if distance > 0.06 or abs(root[2] - self.root[2]) > 0.10 or angle > 0.12:
            return f"Outside approach by {distance * 100:.0f} cm, heading error {np.degrees(angle):.0f}°"
        return None

    def admission(
        self, root: FloatArray, quat: FloatArray, evidence: Measurement, *, releasing: bool = False
    ) -> str | None:
        if releasing and not evidence.observation.supported(6):
            return "Cannot release until the tote is resting on the support"
        if (not releasing and evidence.robot_force > 0.5) or not evidence.observation.supported():
            return "Step requires clear hands and a supported tote"
        if evidence.spin > 0.1 or evidence.speed > 0.02:
            return "Wait for the tote to settle"
        _, angle = self.errors(root, quat)
        z = root[2]
        vertical = Rotation.from_quat(quat, scalar_first=True).as_matrix()[2, 2]
        if abs(z - self.root[2]) > 0.10 or vertical < 0.94:
            return "An upright stance is required"
        forward, side, _ = Rotation.from_euler("z", self.heading).inv().apply(root - self.root)
        if self.counter:
            if abs(side) > 0.22 or not -0.21 <= forward <= 0.39 or angle > 0.5:
                return f"Use the counter aisle. {self.guidance(quat)}"
        elif not -0.93 <= forward <= 0.20 or abs(side) > 0.52 or angle > 1.15:
            return f"Drive to the table aisle. {self.guidance(quat)}"
        return None

    def move(
        self,
        start: KeypointPoses,
        neutral: KeypointPoses,
        linear_limit: float,
        angular_limit: float,
        *,
        work_root: FloatArray | None = None,
        rim_height: float | None = None,
    ) -> tuple[PoseStage, ...]:
        """Retreat clear of the rim before lowering the hands alongside the body."""
        rotation = Rotation.from_euler("z", self.heading)
        indices = [4, 5, 1]
        folded = KeypointPoses(
            rotation.apply(neutral.positions[indices]) + self.root,
            (
                rotation * Rotation.from_quat(neutral.orientations[indices], scalar_first=True)
            ).as_quat(scalar_first=True),
        )
        stages: list[PoseStage] = []
        positions, quats = start.positions.copy(), start.orientations.copy()

        def add(name: StageName, target: KeypointPoses) -> None:
            stage = PoseStage(name, target, 1.3, 1)
            stages.append(
                stage.from_pose(KeypointPoses(positions, quats), linear_limit, angular_limit)
            )
            positions[indices] = target.positions
            quats[indices] = target.orientations

        # A horizontal return from the rim at grasp height would hook a pad.
        world_to_body = rotation.inv()
        # Measure extension from the work edge. A backward step moves the
        # destination root farther from that edge even with relaxed arms.
        approach = work_root if work_root is not None else self.root
        # Leave room for the open Dex1-1 fingers to rotate away from
        # the rim. Without a rim observation use the tin clearance.
        if rim_height is None:
            clear_z = (COUNTER.height if self.counter else TABLE.height) + 0.385
        else:
            clear_z = rim_height + 0.28
        forward = world_to_body.apply(positions[4:6] - approach)[:, 0]
        if float(np.max(forward)) > 0.24:
            raised = positions[indices].copy()
            raised[:2, 2] = np.maximum(raised[:2, 2], clear_z)
            if np.max(raised[:2, 2] - positions[4:6, 2]) > 0.005:
                add("withdraw", KeypointPoses(raised, quats[indices]))
            if rim_height is not None and self.counter:
                # With a long reach, retract the arms first. Once the wrists
                # are already above the near edge a further elbow fold can
                # dip an open fingertip into the tote. Translate the raised
                # arms with the trunk before changing orientation.
                extension = float(world_to_body.apply(raised[:2] - raised[2])[:, 0].min())
                if extension > 0.25:
                    pull = min(extension - 0.13, 0.19)
                    clear = raised.copy()
                    clear[:2] -= rotation.apply([pull, 0, 0])
                    add("withdraw", KeypointPoses(clear, quats[indices]))
                retreat = world_to_body.apply(folded.positions[2] - positions[1])[0]
                if retreat < -0.06:
                    clear = positions[indices].copy()
                    clear[:, :2] += folded.positions[2, :2] - clear[2, :2]
                    add("withdraw", KeypointPoses(clear, quats[indices]))
            ready = folded.positions.copy()
            ready[:2, 2] = raised[:2, 2]
            ready[:2] += rotation.apply([0.105, 0, 0])
            add("withdraw", KeypointPoses(ready, folded.orientations))
        add("align", folded)
        return tuple(stages)
