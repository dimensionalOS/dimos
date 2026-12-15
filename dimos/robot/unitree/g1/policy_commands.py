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

"""Represent learned G1 PD commands within declared command-field bounds."""

from typing import TypeVar

import numpy as np
from numpy.typing import NDArray

_Scalar = TypeVar("_Scalar", np.float32, np.float64)


def posture_ramp(
    start: NDArray[_Scalar], goal: NDArray[_Scalar], elapsed: float, duration: float
) -> tuple[NDArray[_Scalar], bool]:
    """SONIC initialization from measured joints, independent of tracker inputs."""
    alpha = 1.0 if duration <= 0.0 else min(1.0, max(0.0, elapsed / duration))
    return start + alpha * (goal - start), alpha >= 1.0


def bounded_pd_command(
    position: NDArray[np.float64],
    velocity: NDArray[np.float64],
    stiffness: NDArray[np.float64],
    damping: NDArray[np.float64],
    feedforward: NDArray[np.float64],
    position_bounds: NDArray[np.float64],
    velocity_bounds: NDArray[np.float64],
    effort_bounds: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    """Bound PD setpoints without changing requested torque at any joint state.

    Learned PD setpoints can exceed physical joint travel while the actual
    joint remains inside its range. Clip position/velocity targets and carry
    the removed contribution in feed-forward effort. If that field overflows,
    use the remaining velocity-target range to represent the excess, keeping
    kp*q_target + kd*dq_target + tau unchanged. Gains are never modified.

    The resulting PD law is equivalent at every measured position/velocity,
    including with downstream actuator force saturation. Velocity targets are
    PD command fields here, not measured joint speeds. Physical travel, speed
    and total actuator force limits still apply. Reject if the effort and
    velocity fields cannot represent the command at the clipped position.
    """
    size = position.size
    if (
        position.shape != (size,)
        or any(value.shape != (size,) for value in (velocity, stiffness, damping, feedforward))
        or any(
            value.shape != (size, 2) for value in (position_bounds, velocity_bounds, effort_bounds)
        )
        or not all(
            np.isfinite(value).all()
            for value in (
                position,
                velocity,
                stiffness,
                damping,
                feedforward,
                position_bounds,
                velocity_bounds,
                effort_bounds,
            )
        )
        or np.any(stiffness < 0)
        or np.any(damping < 0)
        or np.any(position_bounds[:, 0] > position_bounds[:, 1])
        or np.any(velocity_bounds[:, 0] > velocity_bounds[:, 1])
        or np.any(effort_bounds[:, 0] > effort_bounds[:, 1])
    ):
        raise ValueError("PD command and bounds must have matching finite arrays and valid ranges")
    target = np.clip(position, *position_bounds.T)
    speed = np.clip(velocity, *velocity_bounds.T)
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        effort = feedforward + stiffness * (position - target) + damping * (velocity - speed)
        bounded_effort = np.clip(effort, *effort_bounds.T)
        excess = effort - bounded_effort
        speed += np.divide(excess, damping, out=np.zeros(size), where=damping > 0)
    if (
        not np.isfinite(effort).all()
        or not np.isfinite(speed).all()
        or np.any((damping == 0) & (excess != 0))
        or np.any(speed < velocity_bounds[:, 0])
        or np.any(speed > velocity_bounds[:, 1])
    ):
        raise ValueError("Equivalent PD command exceeds declared effort/velocity command limits")
    return target, speed, bounded_effort
