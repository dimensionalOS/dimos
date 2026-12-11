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

import numpy as np
from numpy.typing import NDArray


def bounded_pd_position(
    position: NDArray[np.float64],
    stiffness: NDArray[np.float64],
    feedforward: NDArray[np.float64],
    position_bounds: NDArray[np.float64],
    effort_bounds: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Bound PD setpoints without changing requested torque at any joint state.

    Learned PD setpoints can exceed physical joint travel while the actual
    joint remains inside its range. Carry the removed spring contribution in
    feed-forward effort: tau_new = tau_old + kp * (q_old - q_new).
    Velocity targets and gains are unchanged. This is an equivalent command,
    not permission to exceed physical travel or total actuator effort limits.
    Reject if the equivalent feed-forward term cannot fit its declared range.
    """
    size = position.size
    if (
        position.shape != (size,)
        or stiffness.shape != (size,)
        or feedforward.shape != (size,)
        or position_bounds.shape != (size, 2)
        or effort_bounds.shape != (size, 2)
        or not all(
            np.isfinite(value).all()
            for value in (position, stiffness, feedforward, position_bounds, effort_bounds)
        )
        or np.any(stiffness < 0)
        or np.any(position_bounds[:, 0] > position_bounds[:, 1])
        or np.any(effort_bounds[:, 0] > effort_bounds[:, 1])
    ):
        raise ValueError("PD command and bounds must have matching finite arrays and valid ranges")
    bounded = np.clip(position, *position_bounds.T)
    effort = feedforward + stiffness * (position - bounded)
    if np.any(effort < effort_bounds[:, 0]) or np.any(effort > effort_bounds[:, 1]):
        raise ValueError("Equivalent PD feed-forward effort exceeds declared command limits")
    return bounded, effort
