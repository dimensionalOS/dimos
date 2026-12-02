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

"""The G1 model its walking policy trained on, in MuJoCo, walking under that policy."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.sim_msgs.Contacts import Part
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.simulation.g1_sim.policy import CONTROL_DT, G1Policy, Proprioception
from dimos.simulation.go2_legged.robot import (
    BASE_ANGULAR_VELOCITY,
    BASE_LINEAR_VELOCITY,
    BASE_QUAT,
    yaw_of,
)
from dimos.utils.data import get_data

FLOOR = "floor"
FEET = ("left_foot", "right_foot")
DOWN = np.array([0.0, 0.0, -1.0])
LEG_BODIES = ("hip", "knee", "ankle")
ARM_BODIES = ("shoulder", "elbow", "wrist")


def g1_spec() -> mujoco.MjSpec:
    """An editable spec of the policy's G1 with no ground, colliding with whatever a scene adds."""
    spec = mujoco.MjSpec.from_file(str(get_data("mujoco_sim") / "unitree_g1.xml"))
    meshes = get_data("g1_urdf") / "meshes"
    for mesh in spec.meshes:
        mesh.file = str(meshes / Path(mesh.file).name)
    for light in list(spec.worldbody.lights):
        spec.delete(light)
    # the model collides only in named pairs, its feet with a geom called floor
    for sensor in [s for s in spec.sensors if FLOOR in (s.objname, s.refname)]:
        spec.delete(sensor)
    for pair in [p for p in spec.pairs if p.geomname2 == FLOOR]:
        foot = spec.geom(pair.geomname1)
        foot.conaffinity = 1
        foot.condim = pair.condim
        slide, _, spin, roll, _ = pair.friction
        foot.friction = (slide, spin, roll)
        # the foot's friction, whatever it stands on
        foot.priority = 1
        spec.delete(pair)
    # every other link meets the scene as its mesh's hull, the feet's own links left to their soles
    for geom in spec.geoms:
        if geom.type == mujoco.mjtGeom.mjGEOM_MESH and "ankle" not in geom.parent.name:
            geom.conaffinity = 1
            geom.condim = 3
    return spec


class LeggedG1:
    """A G1 in a compiled model, stepped one policy tick at a time from a velocity command."""

    dt = CONTROL_DT
    joint_names = tuple(G1_JOINT_NAMES)

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, policy: G1Policy) -> None:
        self.model = model
        self.data = data
        self.policy = policy
        self.pelvis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        self.feet = tuple(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n) for n in FEET)
        self.substeps = max(1, round(CONTROL_DT / model.opt.timestep))
        self._imu = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "imu_in_pelvis")
        self._linear_velocity = data.sensor("local_linvel_pelvis").data
        self._angular_velocity = data.sensor("gyro_pelvis").data
        joints = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{name.partition('/')[2]}_joint")
            for name in G1_JOINT_NAMES
        ]
        self._qpos_adr = np.array([model.jnt_qposadr[j] for j in joints])
        self._dof_adr = np.array([model.jnt_dofadr[j] for j in joints])
        actuator_of = {int(model.actuator_trnid[a, 0]): a for a in range(model.nu)}
        self._actuator_ids = np.array([actuator_of[j] for j in joints])

    def reset(self, x: float, y: float, z_feet: float, yaw: float) -> None:
        """Stand in the policy's default pose with the soles on z_feet, at rest."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)  # type: ignore[attr-defined]
        d.qpos[0:2] = [x, y]
        d.qpos[BASE_QUAT] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        d.qpos[self._qpos_adr] = self.policy.default_pose
        mujoco.mj_forward(m, d)
        lowest = min(
            float(d.geom_xpos[g][2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ m.geom_size[g])
            for g in self.feet
        )
        d.qpos[2] += z_feet - lowest
        mujoco.mj_forward(m, d)
        self.policy.reset()

    def tick(
        self, command: NDArray[np.float64], on_substep: Callable[[], None] | None = None
    ) -> None:
        """Advance one policy tick toward a velocity command."""
        d = self.data
        d.ctrl[self._actuator_ids] = self.policy.act(self._observe(), command)
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, d)
            if on_substep is not None:
                on_substep()

    def _observe(self) -> Proprioception:
        d = self.data
        return Proprioception(
            linear_velocity=self._linear_velocity.copy(),
            angular_velocity=self._angular_velocity.copy(),
            gravity=d.site_xmat[self._imu].reshape(3, 3).T @ DOWN,
            joint_position=d.qpos[self._qpos_adr].copy(),
            joint_velocity=d.qvel[self._dof_adr].copy(),
        )

    def base_pose(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        return self.data.xpos[self.pelvis].copy(), self.data.xmat[self.pelvis].reshape(3, 3).copy()

    def joint_state(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Position and velocity of every joint, in motor order."""
        return self.data.qpos[self._qpos_adr].copy(), self.data.qvel[self._dof_adr].copy()

    def base_velocity(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Linear velocity in the world frame and angular velocity in the base frame."""
        return self.data.qvel[BASE_LINEAR_VELOCITY].copy(), self.data.qvel[
            BASE_ANGULAR_VELOCITY
        ].copy()

    def part(self, geom: int) -> Part:
        if geom in self.feet:
            return "foot"
        body = self.model.body(self.model.geom_bodyid[geom]).name
        if any(name in body for name in LEG_BODIES):
            return "leg"
        if any(name in body for name in ARM_BODIES):
            return "arm"
        return "trunk"

    def yaw(self) -> float:
        return yaw_of(self.data.qpos[BASE_QUAT])

    def upright(self) -> float:
        """z of the pelvis's up axis, 1 when level."""
        return float(self.data.xmat[self.pelvis][8])
