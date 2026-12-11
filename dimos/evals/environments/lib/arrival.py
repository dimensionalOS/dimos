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

"""Physical arrival gates for staged evaluations, independent of policy timing.

A reference finishing its timeline is only one prerequisite. Every observed
body must also reach its prescribed endpoint and settle for a contiguous dwell.
This helper controls evaluation progression; it does not command a robot or
establish that a subsequent grasp will succeed.
"""

from collections.abc import Sequence
from dataclasses import dataclass
import math
from typing import Literal

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class ArrivalSample:
    time: float
    position_errors: tuple[float, ...]  # metres to the fixed endpoints
    orientation_errors: tuple[float, ...]  # radians to the fixed endpoints
    linear_speeds: tuple[float, ...]  # world body-origin speed, m/s
    angular_speeds: tuple[float, ...]  # rad/s


@dataclass(frozen=True)
class ArrivalLimits:
    position: float
    angle: float
    linear_speed: float
    angular_speed: float
    dwell: float
    timeout: float
    max_gap: float = 0.04

    def __post_init__(self) -> None:
        if (
            not all(
                math.isfinite(value) and value > 0
                for value in (
                    self.position,
                    self.angle,
                    self.linear_speed,
                    self.angular_speed,
                    self.dwell,
                    self.timeout,
                    self.max_gap,
                )
            )
            or self.timeout < self.dwell
        ):
            raise ValueError("Arrival limits must be finite and positive, with timeout >= dwell")


@dataclass(frozen=True)
class ArrivalResult:
    state: Literal["waiting", "arrived", "failed"]
    reason: str
    dwell: float


class ArrivalGate:
    """One stage, one deadline, and a latched outcome, using simulation time.

    The caller advances a stage only on ``arrived`` and ends the evaluation on
    ``failed``. A new stage needs a new gate; changing targets mid-stage cannot
    inherit an earlier dwell. Missing observations reset dwell, not the deadline.
    """

    def __init__(self, *, start_time: float, bodies: int, limits: ArrivalLimits) -> None:
        if not math.isfinite(start_time) or bodies < 1:
            raise ValueError("Arrival requires a finite start and at least one body")
        self._start = start_time
        self._bodies = bodies
        self._limits = limits
        self._previous: float | None = None
        self._since: float | None = None
        self._result = ArrivalResult("waiting", "no arrival observations", 0.0)

    def update(self, sample: ArrivalSample, *, reference_finished: bool) -> ArrivalResult:
        if self._result.state != "waiting":
            return self._result
        if (
            not math.isfinite(sample.time)
            or sample.time < self._start
            or (self._previous is not None and sample.time <= self._previous)
        ):
            self._result = ArrivalResult("failed", "invalid arrival clock", 0.0)
            return self._result
        values = (
            sample.position_errors,
            sample.orientation_errors,
            sample.linear_speeds,
            sample.angular_speeds,
        )
        if any(len(group) != self._bodies for group in values) or any(
            not math.isfinite(value) or value < 0 for group in values for value in group
        ):
            self._result = ArrivalResult("failed", "invalid arrival observation", 0.0)
            return self._result
        gap = self._previous is not None and (
            sample.time - self._previous > self._limits.max_gap + 1e-9
        )
        self._previous = sample.time
        reason = ""
        if not reference_finished:
            reason = "reference is still advancing"
        elif max(sample.position_errors) > self._limits.position:
            reason = "body outside position tolerance"
        elif max(sample.orientation_errors) > self._limits.angle:
            reason = "body outside orientation tolerance"
        elif max(sample.linear_speeds) > self._limits.linear_speed or (
            max(sample.angular_speeds) > self._limits.angular_speed
        ):
            reason = "body has not settled"
        if reason or gap:
            self._since = None
        if not reason and self._since is None:
            self._since = sample.time
        dwell = 0.0 if self._since is None else sample.time - self._since
        elapsed = sample.time - self._start
        if elapsed > self._limits.timeout + 1e-9:
            self._result = ArrivalResult("failed", "arrival deadline exceeded", dwell)
        elif not reason and dwell + 1e-9 >= self._limits.dwell:
            self._result = ArrivalResult("arrived", "physical endpoints reached and settled", dwell)
        elif elapsed + 1e-9 >= self._limits.timeout:
            self._result = ArrivalResult(
                "failed", "arrival timeout: " + (reason or "incomplete settling interval"), dwell
            )
        else:
            self._result = ArrivalResult(
                "waiting", reason or ("observation gap" if gap else "settling"), dwell
            )
        return self._result


class ArrivalObserver:
    """Measure body frames against immutable world-frame endpoint poses."""

    def __init__(
        self,
        model: mujoco.MjModel,
        *,
        bodies: Sequence[str],
        positions: Sequence[Sequence[float]],
        quaternions: Sequence[Sequence[float]],  # wxyz
    ) -> None:
        self._model = model
        self._bodies = [model.body(name).id for name in bodies]
        self._positions = np.array(positions, dtype=np.float64, copy=True)
        rotations = np.array(quaternions, dtype=np.float64, copy=True)
        count = len(self._bodies)
        if (
            not count
            or len(set(self._bodies)) != count
            or self._positions.shape != (count, 3)
            or rotations.shape != (count, 4)
            or not np.isfinite(self._positions).all()
            or not np.isfinite(rotations).all()
            or not np.allclose(np.linalg.norm(rotations, axis=1), 1.0, atol=1e-6, rtol=0)
        ):
            raise ValueError("Arrival endpoints require distinct bodies and finite unit poses")
        self._rotations = Rotation.from_quat(rotations, scalar_first=True)

    def sample(self, data: mujoco.MjData) -> ArrivalSample:
        velocities = np.zeros((len(self._bodies), 6))
        for index, body in enumerate(self._bodies):
            mujoco.mj_objectVelocity(
                self._model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocities[index], 0
            )
        rotations = Rotation.from_quat(data.xquat[self._bodies], scalar_first=True)
        return ArrivalSample(
            time=float(data.time),
            position_errors=tuple(
                np.linalg.norm(data.xpos[self._bodies] - self._positions, axis=1)
            ),
            orientation_errors=tuple((self._rotations.inv() * rotations).magnitude()),
            linear_speeds=tuple(np.linalg.norm(velocities[:, 3:], axis=1)),
            angular_speeds=tuple(np.linalg.norm(velocities[:, :3], axis=1)),
        )
