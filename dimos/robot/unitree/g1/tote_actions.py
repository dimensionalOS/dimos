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
import hashlib
from pathlib import Path
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import FivePointTrajectory
from dimos.robot.unitree.g1.tote_execution import (
    TASK_COUNTER,
    TASK_OBJECT,
    TASK_ROOT,
    ToteExecution,
)
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteObservation,
    ToteProgram,
    tote_stages,
)
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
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
        if not np.allclose(message.size, (0.30, 0.20, 0.15), atol=1e-5, rtol=0):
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
                clearance=float(low - TASK_OBJECT[2]),
            ),
            robot,
            float(np.linalg.norm(sample.velocity[:3])),
            float(np.linalg.norm(sample.velocity[3:])),
            ApartmentFrame.from_object(message),
        )

    def released_at(self, goal: FloatArray, orientation: FloatArray) -> bool:
        obs = self.observation
        assert obs.object_orientation is not None
        rotation = Rotation.from_quat(obs.object_orientation, scalar_first=True)
        return bool(
            np.max(np.abs(np.asarray(obs.object_position) - goal)) <= 0.03
            and (rotation.inv() * Rotation.from_quat(orientation, scalar_first=True)).magnitude()
            < 0.15
            and self.speed <= 0.02
            and self.spin <= 0.1
            and self.robot_force <= 0.5
            and obs.support_force >= 1.0
        )


def _point(vector: FloatArray) -> Position:
    return float(vector[0]), float(vector[1]), float(vector[2])


class ToteActions:
    """Bind the same candidate to single actions and a continuous transfer."""

    def __init__(self, path: Path = SMALL_TOTE) -> None:
        payload = path.read_bytes()
        self.candidate = ToteCandidate.model_validate_json(payload)
        if (
            self.candidate.variant != "global_mocap"
            or self.candidate.walk is None
            or self.candidate.feedback is None
        ):
            raise ValueError("Expected a GlobalMocap walking candidate with contact feedback")
        self.digest = hashlib.sha256(payload).hexdigest()
        self.revision = uuid.uuid4().hex
        self.latest: Measurement | None = None
        self.problem: str | None = "Waiting for measured tote contacts"
        self.last_capture = -float("inf")
        self.execution: ToteExecution | None = None
        self.current: ActionResult | None = None
        self.state = "ready"
        self.pickup: KeypointPoses | None = None
        self.entry: KeypointPoses | None = None
        self.destination = TASK_COUNTER
        self.destination_quat = COUNTER_QUAT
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
            if self.latest is not None and self.execution and self.execution.running:
                frame, old = measurement.frame, self.latest.frame
                if (
                    np.linalg.norm(frame.origin - old.origin) > 1e-5
                    or (old.rotation.inv() * frame.rotation).magnitude() > 1e-5
                ):
                    raise ValueError("Apartment spawn changed during execution")
        except ValueError as exc:
            self.problem = str(exc)
            self._released_since = None
            return
        self.latest, self.last_capture, self.problem = measurement, capture, None
        # A dropped sample cannot extend the measured release dwell.
        if self._last_sample is None or capture - self._last_sample > 0.04 + 1e-6:
            self._released_since = None
        self._last_sample = capture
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

    def fresh(self, now: float) -> Measurement:
        if self.problem or self.latest is None:
            raise ValueError(self.problem or "No object measurement")
        if not 0 <= now - self.latest.observation.time <= MAX_AGE:
            raise ValueError("Tote measurements have expired")
        return self.latest

    def _pickup_reason(
        self, root: FloatArray, quat: FloatArray, evidence: Measurement
    ) -> str | None:
        obs = evidence.observation
        assert obs.object_orientation is not None
        if (
            np.max(np.abs(TASK_OBJECT - obs.object_position)) > 0.03
            or Rotation.from_quat(obs.object_orientation, scalar_first=True).magnitude() > 0.05
        ):
            return "The tote is outside the evaluated pickup region"
        if obs.support_force < 1 or evidence.speed > 0.02 or evidence.spin > 0.1:
            return "Wait for the tote to settle on the table"
        yaw = float(Rotation.from_quat(quat, scalar_first=True).as_euler("xyz")[2])
        distance = np.linalg.norm(root[:2] - TASK_ROOT[:2])
        if distance > 0.06 or abs(root[2] - TASK_ROOT[2]) > 0.10 or abs(abs(yaw) - np.pi) > 0.12:
            return f"Face the tote at the marked approach, {distance:.2f} m away"
        return None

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
        pickup_reason = None
        detail = "Waiting for the sand tote"
        if obj:
            obs = obj.observation
            position = np.asarray(obs.object_position)
            robot = obj.frame.rotation.apply(root) + obj.frame.origin
            rotation = (obj.frame.rotation * Rotation.from_quat(quat, scalar_first=True)).as_quat(
                scalar_first=True
            )
            pickup_reason = self._pickup_reason(robot, rotation, obj)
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
            requires: str,
            produces: str,
            blocked: str | None = None,
        ) -> ActionOffer:
            return ActionOffer(
                verb=verb,
                target=target,
                label=label,
                object_name=name,
                position=_point(anchor),
                distance_m=None if robot is None else float(np.linalg.norm(robot[:2] - anchor[:2])),
                requires=requires,
                produces=produces,
                reason=reason
                or (
                    f"Requires {requires.replace('_', ' ')}" if self.state != requires else blocked
                ),
            )

        return ActionContext(
            revision=self.revision,
            frame_id="apartment",
            source="simulator_truth",
            age_s=age,
            state=self.state,
            detail=reading,
            current=self.current,
            offers=(
                offer(
                    "pick", TOTE, "Pick up", "Sand tote", position, "ready", "lifted", pickup_reason
                ),
                offer(
                    "carry",
                    "counter",
                    "Carry to counter",
                    "Kitchen counter",
                    TASK_COUNTER,
                    "lifted",
                    "at_counter",
                ),
                offer(
                    "place",
                    "counter",
                    "Place here",
                    "Kitchen counter",
                    TASK_COUNTER,
                    "at_counter",
                    "placed",
                ),
                offer(
                    "place", "source", "Put back", "Pickup table", TASK_OBJECT, "lifted", "ready"
                ),
            ),
        )

    def prepare(self, actual: KeypointPoses, now: float) -> ToteProgram:
        measured = self.fresh(now)
        obj = measured.observation
        assert obj.object_orientation is not None
        self.entry = measured.frame.world(actual)
        self.pickup = KeypointPoses(
            np.array([obj.object_position]), np.array([obj.object_orientation])
        )
        self.destination = TASK_COUNTER
        self.destination_quat = COUNTER_QUAT
        stages = tote_stages(
            self.candidate,
            self.entry,
            self.pickup,
            self.destination - self.pickup.positions[0],
            destination_orientation=self.destination_quat,
        )
        program = ToteProgram(self.candidate, stages, object_position=obj.object_position)
        program.stop_after = "lift"
        return program

    def start(self, action: Action, execution: ToteExecution) -> ActionResult:
        if action.verb == "pick":
            self.execution = execution
        elif (
            execution is not self.execution
            or not execution.running
            or not execution.program.waiting
        ):
            raise ValueError("No matching verified load is waiting")
        elif action.verb == "carry":
            execution.program.resume(stop_after="carry")
        elif action.target == "source":
            assert self.entry is not None and self.pickup is not None
            self.destination = self.pickup.positions[0]
            self.destination_quat = self.pickup.orientations[0]
            self._table_return(execution.program)
        else:
            execution.program.resume()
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
        candidate = self.candidate.model_copy(update={"walk": None})
        stages = tote_stages(
            candidate, self.entry, self.pickup, self.destination - self.pickup.positions[0]
        )
        program.candidate = candidate
        program.stages = stages
        program.resume()

    def refresh(self) -> None:
        """Latch the physical outcome on the control tick, independent of status readers."""
        run, current = self.execution, self.current
        if run is None or current is None:
            return
        if run.state == "cancelled":
            if self.state != "interrupted":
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
                    "placed" if current.action.target == "counter" else "ready",
                )
        elif current.phase != run.program.phase:
            self.current = current.model_copy(update={"phase": run.program.phase})

    def finish(self, outcome: str, detail: str, state: str) -> None:
        assert self.current is not None
        self.state, self.revision = state, uuid.uuid4().hex
        self.current = self.current.model_copy(
            update={"state": outcome, "detail": detail, "phase": state}
        )
