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

"""The vendor M20 model in MuJoCo, walking and rolling under its locomotion policy."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.sim_msgs.Contacts import Part
from dimos.robot.deeprobotics.m20.model import M20_MJCF
from dimos.simulation.go2_legged.policy import Proprioception
from dimos.simulation.go2_legged.robot import (
    BASE_ANGULAR_VELOCITY,
    BASE_LINEAR_VELOCITY,
    BASE_QUAT,
    projected_gravity,
    yaw_of,
)
from dimos.simulation.m20_sim.policy import LEG_JOINTS, LEGS, M20Policy

# the policy acts at 50 Hz
CONTROL_DT = 0.02
# the vendor MJCF's collision geom group
COLLISION_GROUP = 1

# per axis, (bound, gain) bands in rising order: a command below a band's bound is scaled by its gain
Bands = tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class CommandResponse:
    """How the vendor controller answers small (vx, vy, wz) commands before its gait sees them."""

    forward: Bands = ()
    sideways: Bands = ()
    turn: Bands = ()

    def __call__(self, command: NDArray[np.float64]) -> NDArray[np.float64]:
        out = np.array(command, dtype=np.float64)
        for axis, bands in enumerate((self.forward, self.sideways, self.turn)):
            gain = next((g for bound, g in bands if abs(out[axis]) < bound), 1.0)
            out[axis] *= gain
        return out


CommandProfile = Literal["exact", "team_sim", "m20_measured"]
COMMAND_RESPONSES: dict[CommandProfile, CommandResponse] = {
    "exact": CommandResponse(),
    # another team's sim of the M20, read from its per-tick trace: each axis is dropped below these
    "team_sim": CommandResponse(
        forward=((0.15, 0.0),), sideways=((0.30, 0.0),), turn=((0.40, 0.0),)
    ),
    # the real M20, measured from its patrol recording of 2026-11-20 (vendor LIO pose against cmd_vel)
    "m20_measured": CommandResponse(
        forward=((0.15, 0.0),), sideways=((0.5, 0.1),), turn=((0.3, 0.0), (0.5, 0.5))
    ),
}


def m20_spec() -> mujoco.MjSpec:
    """An editable spec of the vendor M20 MJCF (the model M20_MODEL is derived from), its demo floor and light removed."""
    spec = mujoco.MjSpec.from_file(str(M20_MJCF))
    spec.meshdir = str(Path(spec.modelfiledir) / spec.meshdir)
    world = spec.worldbody
    for element in [*world.geoms, *world.lights]:
        spec.delete(element)
    for material in [m for m in spec.materials if m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB]]:
        spec.delete(material)
    for texture in list(spec.textures):
        spec.delete(texture)
    return spec


class LeggedM20:
    """An M20 in a compiled model, stepped one policy tick at a time from a velocity command."""

    dt = CONTROL_DT

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        policy: M20Policy,
        response: CommandResponse = CommandResponse(),
    ) -> None:
        self.model = model
        self.data = data
        self.policy = policy
        self.response = response
        self.trunk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        wheel_bodies = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_wheel") for leg in LEGS
        ]
        self.wheels = tuple(
            g
            for g in range(model.ngeom)
            if model.geom_bodyid[g] in wheel_bodies and model.geom_contype[g]
        )
        self.substeps = max(1, round(CONTROL_DT / model.opt.timestep))
        joints = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in policy.joint_names
        ]
        self._qpos_adr = np.array([model.jnt_qposadr[j] for j in joints])
        self._dof_adr = np.array([model.jnt_dofadr[j] for j in joints])
        actuator_of = {int(model.actuator_trnid[a, 0]): a for a in range(model.nu)}
        self._actuator_ids = np.array([actuator_of[j] for j in joints])
        self._torque_limit = model.actuator_ctrlrange[self._actuator_ids, 1]
        self._target = policy.default_pose.copy()

    def reset(self, x: float, y: float, z_feet: float, yaw: float) -> None:
        """Stand in the policy's default pose with the wheels on z_feet, at rest."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)  # type: ignore[attr-defined]
        d.qpos[0:2] = [x, y]
        d.qpos[BASE_QUAT] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        d.qpos[self._qpos_adr] = self.policy.default_pose
        mujoco.mj_forward(m, d)
        lowest = min(float(d.geom_xpos[g][2] - m.geom_size[g][0]) for g in self.wheels)
        d.qpos[2] += z_feet - lowest
        mujoco.mj_forward(m, d)
        self._target = self.policy.default_pose.copy()
        self.policy.reset()

    def tick(
        self, command: NDArray[np.float64], on_substep: Callable[[], None] | None = None
    ) -> None:
        """Advance one policy tick toward a velocity command, as the vendor controller answers it."""
        self._target = self.policy.act(self._observe(), self.response(command))
        position = np.where(np.arange(len(self._target)) < LEG_JOINTS, self._target, 0.0)
        velocity = self._target - position
        kp, kd = self.policy.kp, self.policy.kd
        d = self.data
        for _ in range(self.substeps):
            q, dq = d.qpos[self._qpos_adr], d.qvel[self._dof_adr]
            tau = kp * (position - q) + kd * (velocity - dq)
            d.ctrl[self._actuator_ids] = np.clip(tau, -self._torque_limit, self._torque_limit)
            mujoco.mj_step(self.model, d)
            if on_substep is not None:
                on_substep()

    def _observe(self) -> Proprioception:
        d = self.data
        return Proprioception(
            angular_velocity=d.qvel[BASE_ANGULAR_VELOCITY].copy(),
            gravity=projected_gravity(d.qpos[BASE_QUAT]),
            joint_position=d.qpos[self._qpos_adr].copy(),
            joint_velocity=d.qvel[self._dof_adr].copy(),
        )

    def base_pose(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        return self.data.xpos[self.trunk].copy(), self.data.xmat[self.trunk].reshape(3, 3).copy()

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self.policy.joint_names

    def joint_state(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Position and velocity of every leg and wheel joint, in the policy's joint order."""
        return self.data.qpos[self._qpos_adr].copy(), self.data.qvel[self._dof_adr].copy()

    def base_velocity(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Linear velocity in the world frame and angular velocity in the base frame."""
        return self.data.qvel[BASE_LINEAR_VELOCITY].copy(), self.data.qvel[
            BASE_ANGULAR_VELOCITY
        ].copy()

    def part(self, geom: int) -> Part:
        if geom in self.wheels:
            return "wheel"
        if self.model.geom_bodyid[geom] == self.trunk:
            return "trunk"
        return "leg"

    def yaw(self) -> float:
        return yaw_of(self.data.qpos[BASE_QUAT])

    def upright(self) -> float:
        """z of the trunk's up axis, 1 when level."""
        return float(self.data.xmat[self.trunk][8])
