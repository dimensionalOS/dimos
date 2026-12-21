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

"""Physical grasp/carry/release grading, independent of a candidate's phase labels."""

from collections.abc import Sequence
from dataclasses import dataclass
from itertools import product
import math

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.evals.environments.lib.placement import (
    PlacementLimits,
    PlacementObserver,
    PlacementSample,
    placement_failure,
)


@dataclass(frozen=True)
class ToteSample:
    """One solved physics observation, all distances in metres and forces in N.

    Clearance is the lowest object collision surface above its settled initial
    support plane, not the height of its centre. Finger forces exclude palms.
    Placement coordinates use one fixed declared world frame throughout.
    """

    placement: PlacementSample
    clearance: float
    left_finger_force: float
    right_finger_force: float
    opening: float
    pelvis_height: float
    joint_speed: float


@dataclass(frozen=True)
class ToteLimits:
    initial_position: tuple[float, float, float]
    placement: PlacementLimits
    grasp_force: float = 1.0
    grasp_dwell: float = 0.2
    lift_clearance: float = 0.05
    lift_dwell: float = 0.5
    support_max_during_lift: float = 0.5
    transport_distance: float = 0.15
    closed_opening: float = 0.1
    pelvis_height_min: float = 0.45
    joint_speed_max: float = 35.0

    def __post_init__(self) -> None:
        positive = (
            self.grasp_force,
            self.grasp_dwell,
            self.lift_clearance,
            self.lift_dwell,
            self.transport_distance,
            self.pelvis_height_min,
            self.joint_speed_max,
        )
        if not all(math.isfinite(value) and value > 0 for value in positive):
            raise ValueError("Tote thresholds must be finite and positive")
        if len(self.initial_position) != 3 or not all(
            math.isfinite(value) for value in self.initial_position
        ):
            raise ValueError("Initial position must be a finite three-vector")
        if not math.isfinite(self.support_max_during_lift) or self.support_max_during_lift < 0:
            raise ValueError("Maximum support during lift must be finite and nonnegative")
        if not math.isfinite(self.closed_opening) or not 0 <= self.closed_opening <= 1:
            raise ValueError("Closed opening must be within 0..1")


@dataclass(frozen=True)
class ToteResult:
    success: bool
    reason: str
    grasp: bool
    lift: bool
    transport: bool
    released_placement: bool
    falls: int
    drops: int
    maximum_clearance: float
    maximum_supported_transport: float


def grade_tote(samples: Sequence[ToteSample], limits: ToteLimits) -> ToteResult:
    """Require ordered physical milestones and a stable, released final placement.

    Timed program phases, a peak height, or a favourable final
    pose alone cannot pass. This does not claim perception or hardware validity.
    """
    grasp = lift = transport = False
    grasp_start: float | None = None
    lift_start: float | None = None
    previous: float | None = None
    falls = drops = 0
    was_fallen = was_dropped = False
    maximum_clearance = maximum_transport = 0.0
    invalid: str | None = None
    for sample in samples:
        time = sample.placement.time
        values = (
            time,
            *sample.placement.relative_position,
            *sample.placement.relative_quaternion,
            sample.placement.linear_speed,
            sample.placement.angular_speed,
            sample.placement.support_force,
            sample.clearance,
            sample.left_finger_force,
            sample.right_finger_force,
            sample.opening,
            sample.pelvis_height,
            sample.joint_speed,
        )
        if not all(math.isfinite(value) for value in values):
            invalid = "nonfinite physical observation"
            break
        if previous is not None and not 0 < time - previous <= limits.placement.max_gap + 1e-9:
            invalid = "missing or nonmonotonic physical observations"
            break
        if (
            min(sample.left_finger_force, sample.right_finger_force, sample.joint_speed) < 0
            or not 0 <= sample.opening <= 1
            or not np.isclose(np.linalg.norm(sample.placement.relative_quaternion), 1.0, atol=1e-6)
        ):
            invalid = "invalid physical observation"
            break
        previous = time
        fallen = sample.pelvis_height < limits.pelvis_height_min
        falls += int(fallen and not was_fallen)
        was_fallen = fallen
        if sample.joint_speed > limits.joint_speed_max:
            invalid = "joint speed exceeds declared cutoff"
            break
        holding = (
            sample.opening <= limits.closed_opening
            and min(sample.left_finger_force, sample.right_finger_force) >= limits.grasp_force
        )
        grasp_start = (time if grasp_start is None else grasp_start) if holding else None
        if grasp_start is not None and time - grasp_start + 1e-9 >= limits.grasp_dwell:
            grasp = True
        clear = (
            grasp
            and holding
            and sample.clearance >= limits.lift_clearance
            and sample.placement.support_force <= limits.support_max_during_lift
        )
        lift_start = (time if lift_start is None else lift_start) if clear else None
        if lift_start is not None and time - lift_start + 1e-9 >= limits.lift_dwell:
            lift = True
        maximum_clearance = max(maximum_clearance, sample.clearance)
        if lift and clear:
            distance = float(
                np.linalg.norm(
                    np.asarray(sample.placement.relative_position[:2]) - limits.initial_position[:2]
                )
            )
            maximum_transport = max(maximum_transport, distance)
            transport |= distance >= limits.transport_distance
        dropped = (
            lift
            and sample.clearance > 0.02
            and sample.placement.support_force <= limits.support_max_during_lift
            and not sample.placement.robot_contact
        )
        drops += int(dropped and not was_dropped)
        was_dropped = dropped
    final_placement = placement_failure([sample.placement for sample in samples], limits.placement)
    released = final_placement is None
    reason = invalid or (
        "robot fell"
        if falls
        else "object lost robot support while airborne"
        if drops
        else "no sustained bilateral finger grasp"
        if not grasp
        else "no sustained unsupported clearance"
        if not lift
        else "no supported transport to the required distance"
        if not transport
        else final_placement
    )
    return ToteResult(
        success=reason is None,
        reason=reason or "completed grasp, lift, transport and released placement",
        grasp=grasp,
        lift=lift,
        transport=transport,
        released_placement=released,
        falls=falls,
        drops=drops,
        maximum_clearance=maximum_clearance,
        maximum_supported_transport=maximum_transport,
    )


class ToteObserver:
    """Measure a rigid mesh tote and opposed fingers from solved simulation state.

    The fixed support height is captured after settling. Mesh vertices retain
    the actual lowest collision point when the object rocks; origin height is
    insufficient. Forces must be read during the trial, not reconstructed from
    recorded positions. Each hand reports its weaker opposing finger.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        *,
        object_body: str,
        support_body: str,
        robot_roots: Sequence[str],
        finger_bodies: tuple[tuple[str, str], tuple[str, str]],
        pelvis_body: str,
        joint_velocity_indices: NDArray[np.int64],
    ) -> None:
        self._model = model
        self._object = model.body(object_body).id
        self._pelvis = model.body(pelvis_body).id
        self._joints = joint_velocity_indices.copy()
        self._fingers = tuple(tuple(model.body(n).id for n in pair) for pair in finger_bodies)
        self._placement = PlacementObserver(
            model, object_body=object_body, support_body=support_body, robot_roots=robot_roots
        )
        self._up = -np.asarray(model.opt.gravity) / np.linalg.norm(model.opt.gravity)
        vertices = []
        for geom in range(model.ngeom):
            if model.geom_bodyid[geom] != self._object or not (
                model.geom_contype[geom] or model.geom_conaffinity[geom]
            ):
                continue
            if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = model.geom_dataid[geom]
                start = model.mesh_vertadr[mesh]
                local = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
            elif model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_BOX:
                local = np.asarray(list(product((-1, 1), repeat=3))) * model.geom_size[geom]
            else:
                raise ValueError("Tote clearance requires rigid mesh or box collision geometry")
            matrix = np.zeros(9)
            mujoco.mju_quat2Mat(matrix, model.geom_quat[geom])
            vertices.append(local @ matrix.reshape(3, 3).T + model.geom_pos[geom])
        if not vertices:
            raise ValueError("Object has no collision mesh vertices")
        self._vertices = np.concatenate(vertices)
        self._support_height: float | None = None

    def lowest_height(self, data: mujoco.MjData) -> float:
        rotation = data.xmat[self._object].reshape(3, 3)
        return float(
            np.min(self._vertices @ (rotation.T @ self._up)) + data.xpos[self._object] @ self._up
        )

    def set_initial_support(self, data: mujoco.MjData) -> None:
        if self._support_height is not None:
            raise RuntimeError("The support height is fixed for the trial")
        self._support_height = self.lowest_height(data)

    def sample(self, data: mujoco.MjData, *, opening: float) -> ToteSample:
        if self._support_height is None:
            raise RuntimeError("Set the settled initial support height before sampling")
        forces = {finger: 0.0 for pair in self._fingers for finger in pair}
        for index, contact in enumerate(data.contact):
            first, second = map(int, self._model.geom_bodyid[contact.geom])
            other = second if first == self._object else first if second == self._object else -1
            if other in forces and contact.efc_address >= 0:
                wrench = np.zeros(6)
                mujoco.mj_contactForce(self._model, data, index, wrench)
                forces[other] += max(0.0, float(wrench[0]))
        left, right = (min(forces[finger] for finger in pair) for pair in self._fingers)
        return ToteSample(
            placement=self._placement.sample(data),
            clearance=self.lowest_height(data) - self._support_height,
            left_finger_force=left,
            right_finger_force=right,
            opening=opening,
            pelvis_height=float(data.xpos[self._pelvis] @ self._up),
            joint_speed=float(np.max(np.abs(data.qvel[self._joints]))),
        )
