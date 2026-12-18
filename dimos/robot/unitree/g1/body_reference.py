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

"""Per-tick body references exchanged between G1 skills and whole-body control."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.nav_msgs.Odometry import Odometry


@dataclass(frozen=True)
class BodyState:
    """One local control sample. Joint angles are in G1 DDS order, time is perf_counter."""

    ts: float
    odom: Odometry | None
    encoder_q: NDArray[np.float64]
    default_q: NDArray[np.float64]
    planner_yaw_offset: float
    openings: tuple[float, float]
    blocking_reason: str | None
    generation: int
    cancelled_reason: str | None
    previous_q: NDArray[np.float64] | None


@dataclass(frozen=True)
class BodyTarget:
    """Planner twist, pelvis-relative wrist poses (metres, WXYZ) and left/right openings.

    Echo the sampled generation so an intervening operator command wins. A new
    execution starts IK at measured joints. Omit wrists to hold the last pose.
    Omit height to keep the planner setting or use -1 for its mode default.
    """

    generation: int
    execution_id: str
    drive: NDArray[np.float64]
    height: float | None
    wrists: NDArray[np.float64] | None
    wrist_quat: NDArray[np.float64] | None
    pitch: float
    yaw: float | None
    continuity_m_per_rad: float
    openings: tuple[float, float]
    gravity: bool
    running: bool
    cancelled_reason: str | None = None
