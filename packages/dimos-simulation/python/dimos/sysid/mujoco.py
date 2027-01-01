# Copyright 2027 Dimensional Inc.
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

"""Replay a measured motion on a private MuJoCo plant."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
import copy
from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal

import mujoco
from mujoco import rollout  # type: ignore[attr-defined]
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.sim2.physics.backend.mujoco.calibration import apply_values
from dimos.sysid.calibration import Value
from dimos.sysid.frames import FrameMotion
from dimos.sysid.identification import Array

if TYPE_CHECKING:
    from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
    from dimos.sim2.projection import JointTargets


@dataclass(frozen=True)
class Translation:
    """One world coordinate of a freely moving body, in metres."""

    body: str
    axis: Literal["x", "y", "z"]


Positions = Mapping[str | Translation, tuple[Array, Array]]
Simulator = Callable[[mujoco.MjModel, mujoco.MjData, Array], Array]


_STATE = mujoco.mjtState.mjSTATE_FULLPHYSICS  # type: ignore[attr-defined]


def _rollout(model: mujoco.MjModel, data: mujoco.MjData, initial: Array, controls: Array) -> Array:
    states, _ = rollout.rollout(
        model, data, initial, controls if model.nu else None, nstep=len(controls)
    )
    if np.any(np.diff(states[0, :, 0], prepend=initial[0]) <= 0):
        raise ValueError("MuJoCo rollout stopped advancing")
    return np.asarray(states[0, :, 1 : 1 + model.nq])


def _channel(model: mujoco.MjModel, target: str | Translation) -> tuple[str, int]:
    if isinstance(target, str):
        joint = model.joint(target)
        if joint.type[0] not in (
            int(mujoco.mjtJoint.mjJNT_HINGE),
            int(mujoco.mjtJoint.mjJNT_SLIDE),
        ):
            raise ValueError(f"Expected a scalar joint: {target}")
        return target, int(joint.qposadr[0])
    body = model.body(target.body)
    jid = int(body.jntadr[0])
    if jid < 0 or model.jnt_type[jid] != int(mujoco.mjtJoint.mjJNT_FREE):
        raise ValueError(f"Expected a free body: {target.body}")
    index = int(model.jnt_qposadr[jid]) + "xyz".index(target.axis)
    return f"{target.body}.{target.axis}", index


class Motion:
    """One measured start and the inputs accepted at each subsequent solver tick.

    Pass command vectors in solver order or supply a controller that advances
    the simulated state and returns one qpos row per tick. The controller never
    receives the observations being scored. Observation times are seconds since start.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        controls: Array,
        positions: Positions,
        *,
        capture_sha256: str,
        model_revision: int,
        mount: str = "",
        simulate: Simulator | None = None,
    ) -> None:
        self.capture_sha256 = capture_sha256
        self.model_revision = model_revision
        self.mount = mount
        self.model = copy.copy(model)
        self.controls = controls.copy()
        self.simulate = simulate
        self.times = np.arange(len(controls) + 1) * model.opt.timestep
        self.channels: dict[str, tuple[int, Array, Array]] = {}
        if not positions:
            raise ValueError("Expected recorded positions")
        for target, (times, values) in positions.items():
            name, idx = _channel(model, target)
            if (
                times.ndim != 1
                or len(times) == 0
                or times.shape != values.shape
                or times[0] <= 0
                or times[-1] > self.times[-1]
                or np.any(np.diff(times) <= 0)
                or not np.isfinite([times, values]).all()
            ):
                raise ValueError(f"{name} requires increasing observations inside the motion")
            self.channels[name] = idx, times.copy(), values.copy()
        self.initial = np.empty(mujoco.mj_stateSize(model, _STATE))  # type: ignore[attr-defined]
        mujoco.mj_getState(model, data, self.initial, _STATE)  # type: ignore[attr-defined]

    @classmethod
    def from_sim2(
        cls,
        backend: MujocoBackend,
        *,
        capture_sha256: str,
        command_ns: NDArray[np.int64],
        commands: Sequence[JointTargets],
        positions: Positions,
        mount: str = "",
        simulate: Simulator | None = None,
    ) -> Self:
        """Compile a fixed-gain recording on a reset, initialized offline backend.

        Command times are integer nanoseconds from the measured start. Use the last
        accepted command at each tick. Only predictions are interpolated.
        As with advance(), this writes controls to the supplied offline backend.
        """
        if not commands or command_ns.shape != (len(commands),) or command_ns[0] > 0:
            raise ValueError("A command must be in effect at the start of the window")
        if np.any(np.diff(command_ns) <= 0):
            raise ValueError("Expected increasing command timestamps")
        end = max(t[-1] for t, _ in positions.values())
        steps = int(np.ceil(end / backend.timestep))
        grid_ns = np.arange(steps) * round(backend.timestep * 1e9)
        indices = np.searchsorted(command_ns, grid_ns, side="right") - 1
        controls = np.empty((len(commands), backend.model.nu))
        first = commands[0]
        for i, command in enumerate(commands):
            if (command.entity, command.names, command.kp, command.kd) != (
                first.entity,
                first.names,
                first.kp,
                first.kd,
            ):
                raise ValueError("Use one device, joint order and gain setting per window")
            backend.advance(0, [command])
            # Bare position and effort commands both omit kp/kd, but the
            # latter can replace the authored servo with a torque motor.
            if i == 0:
                gains = backend.model.actuator_gainprm.copy()
                biases = backend.model.actuator_biasprm.copy()
            elif not (
                np.array_equal(gains, backend.model.actuator_gainprm)
                and np.array_equal(biases, backend.model.actuator_biasprm)
            ):
                raise ValueError("Split the recording when the actuator mode changes")
            controls[i] = backend.data.ctrl
        return cls(
            backend.model,
            backend.data,
            controls[indices],
            positions,
            capture_sha256=capture_sha256,
            model_revision=backend.calibration_revision(mount),
            mount=mount,
            simulate=simulate,
        )

    def residuals(self, values: tuple[Value, ...]) -> dict[str, Array]:
        """Simulated positions minus measurements at the original sensor times."""
        model = copy.copy(self.model)
        data = mujoco.MjData(model)
        apply_values(model, data, values, self.mount)
        if self.simulate is None:
            predicted = _rollout(model, data, self.initial, self.controls)
        else:
            mujoco.mj_setState(model, data, self.initial, _STATE)  # type: ignore[attr-defined]
            predicted = self.simulate(model, data, self.controls)
        trajectory = np.vstack((self.initial[1 : 1 + model.nq], predicted))
        return {
            name: np.interp(times, self.times, trajectory[:, idx]) - actual
            for name, (idx, times, actual) in self.channels.items()
        }


@dataclass(frozen=True)
class MeasuredFrame:
    """Replay the descendants of a fixed root in its moving reference frame.

    Use as Motion's simulator for an isolated mechanism. The root stays fixed
    in model coordinates. Apply the equivalent forces and moments at each
    body's centre of mass, so the solver still predicts every joint. External
    obstacles fixed in the world would have to move in these coordinates.
    """

    root: str
    motion: FrameMotion

    def __call__(self, model: mujoco.MjModel, data: mujoco.MjData, controls: Array) -> Array:
        root = model.body(self.root).id
        if not root or model.body_parentid[root] != 0 or model.body_weldid[root] != 0:
            raise ValueError(f"{self.root} must be a fixed root of the replay model")
        if model.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4:  # type: ignore[attr-defined]
            raise ValueError("Measured frame replay requires a single-stage integrator")

        # Rotate world vectors into the fixed model's axes, even when the
        # model was compiled at a non-identity initial mounting angle.
        frame = self.motion.sample(np.arange(len(controls)) * model.opt.timestep)
        fixed = Rotation.from_quat(model.body_quat[root], scalar_first=True)
        to_model = fixed * frame.orientation.inv()
        gravity = model.opt.gravity
        force_per_mass = to_model.apply(gravity - frame.linear_acceleration) - gravity
        omega = to_model.apply(frame.angular_velocity)
        alpha = to_model.apply(frame.angular_acceleration)
        ids = np.flatnonzero((model.body_rootid == root) & (model.body_mass > 0))
        velocities = np.empty((len(ids), 6))
        masses = model.body_mass[ids, None]
        inertia = model.body_inertia[ids, None, :]
        trajectory = np.empty((len(controls), model.nq))
        for i, ctrl in enumerate(controls):
            data.ctrl[:] = ctrl
            mujoco.mj_step1(model, data)  # type: ignore[attr-defined]
            for body, velocity in zip(ids, velocities, strict=True):
                mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 0)
            spin, v = velocities[:, :3], velocities[:, 3:]
            r = data.xipos[ids] - data.xpos[root]
            w, a = omega[i], alpha[i]
            data.xfrc_applied[ids, :3] = masses * (
                force_per_mass[i] - np.cross(a, r) - np.cross(w, np.cross(w, r) + 2 * v)
            )

            # Difference between the absolute and relative Euler equations
            # for a rotating rigid body. MuJoCo already includes relative spin.
            axes = data.ximat[ids].reshape(-1, 3, 3)
            tensor = (axes * inertia) @ axes.transpose(0, 2, 1)
            data.xfrc_applied[ids, 3:] = (
                -np.einsum("ijk,ik->ij", tensor, a + np.cross(w, spin))
                - np.cross(w, np.einsum("ijk,ik->ij", tensor, w + spin))
                - np.cross(spin, tensor @ w)
            )
            mujoco.mj_step2(model, data)  # type: ignore[attr-defined]
            trajectory[i] = data.qpos
        return trajectory
