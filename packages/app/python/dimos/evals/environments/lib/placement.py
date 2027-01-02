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

"""Released placement acceptance from isolated MuJoCo eval physics.

Record these observations with mem2 alongside actions and full physics state.
Unlike a final-pose proxy, success requires support force and an uninterrupted
settling interval with no robot contact. This does not establish how the object
arrived there: a task must separately establish grasp, lift and transport.
"""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from itertools import pairwise
import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.evals.types import Outcome, recording


@dataclass(frozen=True)
class PlacementSample:
    time: float
    relative_position: tuple[float, float, float]
    relative_quaternion: tuple[float, float, float, float]  # wxyz
    linear_speed: float  # object origin, world m/s
    angular_speed: float  # rad/s
    support_force: float  # net force opposing gravity from the named support, N
    robot_contact: bool


@dataclass(frozen=True)
class PlacementLimits:
    position: tuple[float, float, float]
    tolerance: tuple[float, float, float]
    quaternion: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    angle: float = 0.03
    linear_speed: float = 0.01
    angular_speed: float = 0.05
    support_force: float = 0.1
    dwell: float = 0.5
    max_gap: float = 0.04

    def __post_init__(self) -> None:
        positive = (
            *self.tolerance,
            self.angle,
            self.linear_speed,
            self.angular_speed,
            self.support_force,
            self.dwell,
            self.max_gap,
        )
        if not all(math.isfinite(x) and x > 0 for x in positive):
            raise ValueError("Placement limits must be finite and positive")
        if not all(math.isfinite(x) for x in (*self.position, *self.quaternion)):
            raise ValueError("Placement target must be finite")
        if not np.isclose(np.linalg.norm(self.quaternion), 1.0, atol=1e-6, rtol=0):
            raise ValueError("Placement target requires a unit quaternion")


def placement_failure(samples: Sequence[PlacementSample], limits: PlacementLimits) -> str | None:
    """Return the rejection reason, or None for a settled final placement.

    Uses simulation time, never wall time. Missing/duplicate/reset clocks and
    gaps cannot turn a stopped or incomplete recording into success.
    """
    if not samples:
        return "no placement observations"
    if any(not math.isfinite(s.time) for s in samples) or any(
        b.time <= a.time for a, b in pairwise(samples)
    ):
        return "nonmonotonic placement clock"
    start = samples[-1].time - limits.dwell
    before = [i for i, sample in enumerate(samples) if sample.time <= start + 1e-9]
    if not before:
        return "incomplete settling interval"
    window = samples[before[-1] :]
    if any(b.time - a.time > limits.max_gap + 1e-9 for a, b in pairwise(window)):
        return "gap in settling observations"
    target_rotation = Rotation.from_quat(limits.quaternion, scalar_first=True)
    for sample in window:
        values = (
            *sample.relative_position,
            *sample.relative_quaternion,
            sample.linear_speed,
            sample.angular_speed,
            sample.support_force,
        )
        if not all(math.isfinite(x) for x in values) or not np.isclose(
            np.linalg.norm(sample.relative_quaternion), 1.0, atol=1e-6, rtol=0
        ):
            return "invalid placement observation"
        if sample.robot_contact:
            return "object still contacts robot"
        if sample.support_force < limits.support_force:
            return "object lacks support force"
        if not 0 <= sample.linear_speed <= limits.linear_speed or not (
            0 <= sample.angular_speed <= limits.angular_speed
        ):
            return "object has not settled"
        if np.any(
            np.abs(np.asarray(sample.relative_position) - limits.position) > limits.tolerance
        ):
            return "object outside placement tolerance"
        rotation = Rotation.from_quat(sample.relative_quaternion, scalar_first=True)
        if float((target_rotation.inv() * rotation).magnitude()) > limits.angle:
            return "object orientation outside placement tolerance"
    return None


def settled_placement(
    limits: PlacementLimits, *, stream_name: str = "placement"
) -> Callable[[Outcome], float]:
    """An EvalCase grader for a mem2 stream of PlacementSample observations.

    Record through the end of the task; an earlier successful interval is not
    the final result. Missing data receives zero. Corrupt artifacts raise.
    """

    def grade(outcome: Outcome) -> float:
        with recording(outcome) as store:
            if stream_name not in store.streams:
                return 0.0
            samples = [row.data for row in store.streams[stream_name]]
        return float(placement_failure(samples, limits) is None)

    return grade


def _subtree(model: mujoco.MjModel, root: int) -> set[int]:
    # World is often the compiled owner of static furniture. Its geometry is
    # a support; treating every descendant as world would include the robot.
    bodies = {root}
    if root:
        for body in range(root + 1, model.nbody):
            if int(model.body_parentid[body]) in bodies:
                bodies.add(body)
    return bodies


class PlacementObserver:
    """Read one object/support pair after physics forward dynamics, without IO."""

    def __init__(
        self,
        model: mujoco.MjModel,
        *,
        object_body: str,
        support_body: str,
        robot_roots: Sequence[str],
    ) -> None:
        if not robot_roots:
            raise ValueError("Declare robot roots so release can be checked")
        self._model = model
        self._object = model.body(object_body).id
        self._support = model.body(support_body).id
        self._object_bodies = _subtree(model, self._object)
        self._support_bodies = _subtree(model, self._support)
        self._robot_bodies = set().union(*(_subtree(model, model.body(n).id) for n in robot_roots))
        if (
            self._object_bodies & self._support_bodies
            or self._object_bodies & self._robot_bodies
            or self._support_bodies & self._robot_bodies
        ):
            raise ValueError("Object, support and robot subtrees must be disjoint")
        gravity = np.asarray(model.opt.gravity)
        if not np.isfinite(gravity).all() or np.linalg.norm(gravity) == 0:
            raise ValueError("Placement requires finite nonzero gravity")
        self._up = -gravity / np.linalg.norm(gravity)

    def sample(self, data: mujoco.MjData) -> PlacementSample:
        model = self._model
        force = 0.0
        robot_contact = False
        for index, contact in enumerate(data.contact):
            if np.any(contact.geom < 0):
                raise ValueError("Placement observer requires rigid geometry contacts")
            first, second = map(int, model.geom_bodyid[contact.geom])
            if first in self._object_bodies:
                other, sign = second, -1
            elif second in self._object_bodies:
                other, sign = first, 1
            else:
                continue
            # Positive collision margins can transmit force before geometric
            # overlap. Neither active margin contact nor unloaded touching is
            # evidence that the robot has released the object.
            if other in self._robot_bodies and (contact.dist <= 0 or contact.efc_address >= 0):
                robot_contact = True
            if other in self._support_bodies and contact.efc_address >= 0:
                wrench = np.zeros(6)
                mujoco.mj_contactForce(model, data, index, wrench)
                world_force = contact.frame.reshape(3, 3).T @ wrench[:3] * sign
                force += float(world_force @ self._up)
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, self._object, velocity, 0)
        support = Rotation.from_quat(data.xquat[self._support], scalar_first=True)
        rotation = support.inv() * Rotation.from_quat(data.xquat[self._object], scalar_first=True)
        position = support.inv().apply(data.xpos[self._object] - data.xpos[self._support])
        return PlacementSample(
            time=float(data.time),
            relative_position=tuple(position),
            relative_quaternion=tuple(rotation.as_quat(scalar_first=True)),
            linear_speed=float(np.linalg.norm(velocity[3:])),
            angular_speed=float(np.linalg.norm(velocity[:3])),
            support_force=force,
            robot_contact=robot_contact,
        )
