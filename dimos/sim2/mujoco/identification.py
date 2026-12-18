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

"""Identify passive joint dynamics by replaying the commands accepted by Sim2.

One experiment uses an offline plant, a set of fixed-gain recording windows,
and explicit, possibly shared parameters. Native MuJoCo rollout reuses the
control vectors produced by Sim2. Only the predicted trajectory is interpolated.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import copy
from dataclasses import dataclass
import io

import mujoco
from mujoco import minimize, rollout  # type: ignore[attr-defined]
import numpy as np
from numpy.typing import NDArray

from dimos.control.calibration.dynamics import DynamicsCalibration, JointValue, Property
from dimos.sim2.physics.mujoco import MujocoBackend, apply_joint_values
from dimos.sim2.projection import JointTargets

Array = NDArray[np.float64]


@dataclass(frozen=True)
class Parameter:
    """One bounded physical quantity, optionally tied across symmetric joints."""

    joints: tuple[str, ...]
    property: Property
    initial: float
    lower: float
    upper: float


@dataclass(frozen=True)
class JointReplay:
    """Inputs for one fixed-gain motion, compiled from a reset, initialized plant.

    Times in seconds are relative to the measured initial state. Each named
    position channel keeps its own observation times. Measurements after t=0
    are targets for scoring only, never injected into the simulated state.
    """

    capture_sha256: str
    scene_sha256: str
    initial: Array
    controls: Array
    gains: Array
    biases: Array
    positions: Mapping[str, tuple[Array, Array]]
    timestep: float

    @classmethod
    def prepare(
        cls,
        backend: MujocoBackend,
        *,
        capture_sha256: str,
        command_s: Array,
        commands: Sequence[JointTargets],
        positions: Mapping[str, tuple[Array, Array]],
    ) -> JointReplay:
        """Sample the last issued command on each solver boundary, never the next.

        Initialize all joints first, including passive ones, and hold any
        additional actuators at their measured starting positions. This writes
        targets to the offline backend without stepping it. Reset between motions.
        """
        model, data = backend.model, backend.data
        if not positions:
            raise ValueError("Expected recorded joint positions")
        if not commands or command_s.shape != (len(commands),) or command_s[0] > 0:
            raise ValueError("A command must be in effect at the start of the window")
        if not np.all(np.isfinite(command_s)) or np.any(np.diff(command_s) <= 0):
            raise ValueError("Expected increasing command timestamps")
        for name, (times, values) in positions.items():
            if (
                times.ndim != 1
                or len(times) == 0
                or times.shape != values.shape
                or times[0] <= 0
                or np.any(np.diff(times) <= 0)
            ):
                raise ValueError(f"{name} requires increasing observations after initialization")
            if not np.isfinite([times, values]).all():
                raise ValueError(f"Nonfinite samples for {name}")
        end = max(t[-1] for t, _ in positions.values())
        steps = int(np.ceil(end / backend.timestep))
        grid = np.arange(steps) * backend.timestep
        indices = np.searchsorted(command_s, grid, side="right") - 1
        flag = mujoco.mjtState.mjSTATE_FULLPHYSICS  # type: ignore[attr-defined]
        initial = np.empty(mujoco.mj_stateSize(model, flag))  # type: ignore[attr-defined]
        mujoco.mj_getState(model, data, initial, flag)  # type: ignore[attr-defined]
        controls = np.empty((len(commands), model.nu))
        first = commands[0]
        for i, command in enumerate(commands):
            if (command.entity, command.names, command.kp, command.kd) != (
                first.entity,
                first.names,
                first.kp,
                first.kd,
            ):
                raise ValueError("Use one device, joint order and gain setting per window")
            backend.apply_targets([command])
            controls[i] = data.ctrl
        return cls(
            capture_sha256,
            backend.scene_sha256,
            initial,
            controls[indices],
            model.actuator_gainprm.copy(),
            model.actuator_biasprm.copy(),
            positions,
            backend.timestep,
        )

    def predict(self, backend: MujocoBackend) -> dict[str, Array]:
        """Simulated positions at the original sensor times, for inspecting a fit."""
        model, data = _scratch(backend, [self])
        return self._predict(model, data)

    def _errors(self, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Array]:
        return {k: x - self.positions[k][1] for k, x in self._predict(model, data).items()}

    def _predict(self, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Array]:
        if model.opt.timestep != self.timestep:
            raise ValueError("Replay and model timesteps differ")
        model.actuator_gainprm[:] = self.gains
        model.actuator_biasprm[:] = self.biases
        states, _ = rollout.rollout(model, data, self.initial, self.controls)
        trajectory = np.vstack((self.initial, states[0]))
        if np.any(np.diff(trajectory[:, 0]) <= 0):
            raise ValueError("MuJoCo rollout stopped advancing")
        times = np.arange(len(trajectory)) * self.timestep
        return {
            name: np.interp(t, times, trajectory[:, 1 + model.joint(name).qposadr[0]])
            for name, (t, _) in self.positions.items()
        }


@dataclass(frozen=True)
class DynamicsFit:
    calibration: DynamicsCalibration
    iterations: int
    # Residual change per unit change in each fitted parameter at the solution.
    sensitivity: tuple[float, ...]
    singular_values: tuple[float, ...]


def _scratch(
    backend: MujocoBackend, windows: Sequence[JointReplay]
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    # The compiled controls and initial state use the assembled scene's index order.
    if any(w.scene_sha256 != backend.scene_sha256 for w in windows):
        raise ValueError("Replay and plant must use the same scene")
    model = copy.copy(backend.model)
    return model, mujoco.MjData(model)


def identify(
    backend: MujocoBackend,
    windows: Sequence[JointReplay],
    parameters: Sequence[Parameter],
    *,
    unit: str,
    mount: str,
    max_iterations: int = 20,
) -> DynamicsFit:
    """Fit position residuals in SI units. The supplied plant stays nominal."""
    model, data = _scratch(backend, windows)
    if not windows or not parameters or any(not p.joints for p in parameters):
        raise ValueError("Specify training motions and the joint properties to fit")

    lower = np.array([p.lower for p in parameters], dtype=float)
    upper = np.array([p.upper for p in parameters], dtype=float)

    def values(x: Array) -> tuple[JointValue, ...]:
        # A QP step to a bound can round past it by one ULP.
        bounded = np.clip(x.ravel(), lower, upper)
        return tuple(
            JointValue(joint=j, property=p.property, value=float(value))
            for p, value in zip(parameters, bounded, strict=True)
            for j in p.joints
        )

    def simulate(x: Array) -> Array:
        apply_joint_values(model, data, mount, values(x))
        return np.concatenate(
            [error for window in windows for error in window._errors(model, data).values()]
        )

    def residual(xs: Array) -> Array:
        return np.column_stack([simulate(x) for x in xs.T])

    x, log = minimize.least_squares(
        x0=np.array([p.initial for p in parameters], dtype=float),
        bounds=(lower, upper),
        residual=residual,
        max_iter=max_iterations,
        verbose=minimize.Verbosity.FULLITER,
        output=io.StringIO(),
        x_scale="jac",
    )
    profile = DynamicsCalibration(
        schema_version=1,
        unit=unit,
        model_sha256=backend.device_revision(mount),
        fit_sha256=tuple(sorted({w.capture_sha256 for w in windows})),
        values=values(x),
    )
    jac = log[-1].jacobian
    return DynamicsFit(
        profile,
        len(log) - 1,
        tuple(np.linalg.norm(jac, axis=0)),
        tuple(np.linalg.svd(jac, compute_uv=False)),
    )


def score(backend: MujocoBackend, windows: Sequence[JointReplay]) -> dict[str, float]:
    """Per-joint position RMSE. Validation uses the reloaded plant on other captures."""
    if not windows:
        raise ValueError("Expected validation motions")
    training = {digest for c in backend.calibration.values() for digest in c.fit_sha256}
    if any(w.capture_sha256 in training for w in windows):
        raise ValueError("Validation uses a fit capture")
    model, data = _scratch(backend, windows)
    errors: dict[str, list[Array]] = {}
    for window in windows:
        for name, series in window._errors(model, data).items():
            errors.setdefault(name, []).append(series)
    return {
        name: float(np.sqrt(np.mean(np.square(np.concatenate(series)))))
        for name, series in errors.items()
    }
