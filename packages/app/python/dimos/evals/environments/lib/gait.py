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

"""Measured support transitions and slip; no inference from commanded motion."""

from collections.abc import Sequence
from dataclasses import dataclass
import math

import mujoco
import numpy as np


@dataclass(frozen=True)
class GaitSample:
    time: float
    loaded: bool
    normal_force: tuple[float, float]
    contact_speed: tuple[float, float]
    clearance: tuple[float, float]


@dataclass(frozen=True)
class GaitResult:
    loaded_seconds: float
    loaded_steps: tuple[int, int]
    swing_clearance: tuple[float, float]
    loaded_slip_distance: tuple[float, float]
    peak_loaded_slip_speed: float


def measure_gait(
    samples: Sequence[GaitSample],
    *,
    contact_force: float = 10.0,
    max_gap: float = 0.021,
    minimum_swing_seconds: float = 0.08,
    minimum_clearance: float = 0.015,
) -> GaitResult:
    """Count complete loaded stance/swing/stance transitions for each foot.

    Slip integrates contact-point speed while supported and carrying. Clearance
    belongs to completed loaded swings, so raising a foot once or dropping the
    load cannot count as walking. Thresholds belong to the evaluation protocol.
    """
    previous: GaitSample | None = None
    contact = [False, False]
    swing: list[float | None] = [None, None]
    takeoff = [0.0, 0.0]
    steps = [0, 0]
    clearance = [0.0, 0.0]
    slip = [0.0, 0.0]
    duration = peak = 0.0
    for sample in samples:
        if (
            not all(
                math.isfinite(x)
                for x in (
                    sample.time,
                    *sample.normal_force,
                    *sample.contact_speed,
                    *sample.clearance,
                )
            )
            or min(*sample.normal_force, *sample.contact_speed) < 0
        ):
            raise ValueError("Invalid gait observation")
        dt = 0.0 if previous is None else sample.time - previous.time
        if previous is not None and not 0 < dt <= max_gap + 1e-9:
            raise ValueError("Missing or nonmonotonic gait observations")
        if previous is not None and previous.loaded and sample.loaded:
            duration += dt
        for foot in range(2):
            supported = sample.normal_force[foot] >= contact_force
            if not sample.loaded:
                swing[foot] = None
            elif previous is not None and previous.loaded:
                if contact[foot] and not supported:
                    swing[foot] = sample.clearance[foot]
                    takeoff[foot] = sample.time
                elif swing[foot] is not None:
                    height = swing[foot]
                    assert height is not None
                    height = max(height, sample.clearance[foot])
                    swing[foot] = height
                    if supported:
                        steps[foot] += int(
                            sample.time - takeoff[foot] + 1e-9 >= minimum_swing_seconds
                            and height >= minimum_clearance
                        )
                        clearance[foot] = max(clearance[foot], height)
                        swing[foot] = None
                if supported and contact[foot]:
                    slip[foot] += (
                        dt * (sample.contact_speed[foot] + previous.contact_speed[foot]) / 2
                    )
                    peak = max(peak, sample.contact_speed[foot])
            contact[foot] = supported
        previous = sample
    return GaitResult(
        duration, (steps[0], steps[1]), (clearance[0], clearance[1]), (slip[0], slip[1]), peak
    )


class GaitObserver:
    """Solved contacts against static world geometry, with explicit flat floor.

    Foot clearance uses conservative collision-geometry bounding boxes. Slip is
    the tangential speed at each loaded contact point, not ankle-origin speed;
    it therefore does not mislabel rolling about a stationary contact as slip.
    """

    def __init__(self, model: mujoco.MjModel, feet: tuple[str, str], *, floor_z: float) -> None:
        self.model = model
        self.floor_z = floor_z
        self.geoms: list[list[int]] = []
        for name in feet:
            bodies = {model.body(name).id}
            for body in range(model.nbody):
                if int(model.body_parentid[body]) in bodies:
                    bodies.add(body)
            geoms = [
                g
                for g in range(model.ngeom)
                if int(model.geom_bodyid[g]) in bodies
                and (model.geom_contype[g] or model.geom_conaffinity[g])
            ]
            if not geoms:
                raise ValueError(f"No foot collision geometry for {name}")
            self.geoms.append(geoms)

    def sample(self, data: mujoco.MjData, *, loaded: bool) -> GaitSample:
        forces = [0.0, 0.0]
        speeds = [0.0, 0.0]
        for index, contact in enumerate(data.contact):
            for foot, geoms in enumerate(self.geoms):
                pair = [int(g) for g in contact.geom]
                if not any(g in geoms for g in pair):
                    continue
                own = pair[0] if pair[0] in geoms else pair[1]
                other = pair[1] if own == pair[0] else pair[0]
                if self.model.body_weldid[self.model.geom_bodyid[other]] != 0:
                    continue
                wrench = np.zeros(6)
                mujoco.mj_contactForce(self.model, data, index, wrench)
                force = max(0.0, float(wrench[0]))
                body = int(self.model.geom_bodyid[own])
                velocity = np.zeros(6)
                mujoco.mj_objectVelocity(
                    self.model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0
                )
                point_velocity = velocity[3:] + np.cross(
                    velocity[:3], contact.pos - data.xpos[body]
                )
                normal = contact.frame[:3]
                tangent = point_velocity - normal * np.dot(point_velocity, normal)
                forces[foot] += force
                speeds[foot] += force * float(np.linalg.norm(tangent))
        clearance = []
        for geoms in self.geoms:
            bottoms = []
            for geom in geoms:
                rotation = data.geom_xmat[geom].reshape(3, 3)
                bounds = self.model.geom_aabb[geom]
                centre = data.geom_xpos[geom] + rotation @ bounds[:3]
                bottoms.append(float(centre[2] - np.abs(rotation[2]) @ bounds[3:]))
            clearance.append(min(bottoms) - self.floor_z)
        return GaitSample(
            float(data.time),
            loaded,
            (forces[0], forces[1]),
            (
                speeds[0] / forces[0] if forces[0] else 0.0,
                speeds[1] / forces[1] if forces[1] else 0.0,
            ),
            (clearance[0], clearance[1]),
        )
