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

"""DimOS handover into HGPT's fixed upper-body walking posture.

The upstream walker predicts only 12 leg targets. Its remaining 17 targets
are constants; stepping those constants and their gains directly from an
extended tracking posture can exceed the robot's velocity stop threshold.
This trajectory changes only that prescribed posture, not learned actions.
"""

from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS, TRACK_KD, TRACK_KP, WALK_KD, WALK_KP


class WalkPostureTransition:
    """Minimum-jerk posture path, bounded to 1.5 rad/s and 6 rad/s² in target space.

    These are transition design limits, not motor safety limits. The actual
    robot's velocity checks remain independent and unchanged.
    """

    def __init__(self, last_target: NDArray[Any]) -> None:
        self._start = np.asarray(last_target[12:], dtype=np.float32).copy()
        self._delta = DEFAULT_QPOS[19:] - self._start
        distance = float(np.max(np.abs(self._delta)))
        # Peak derivatives of 10s³ - 15s⁴ + 6s⁵ are 1.875 and 10/sqrt(3).
        self._duration = max(1.875 * distance / 1.5, np.sqrt(10 / np.sqrt(3) * distance / 6))
        self._started: float | None = None
        self.remaining = float(self._duration)

    def apply(
        self, target: NDArray[np.float32], now: float
    ) -> tuple[NDArray[np.float32], NDArray[np.float32], NDArray[np.float32]]:
        if self._started is None:
            self._started = now
        elapsed = max(0.0, now - self._started)
        self.remaining = max(0.0, float(self._duration) - elapsed)
        fraction = min(1.0, elapsed / self._duration) if self._duration > 0 else 1.0
        blend = fraction**3 * (10 + fraction * (-15 + 6 * fraction))
        result, kp, kd = target.copy(), WALK_KP.copy(), WALK_KD.copy()
        result[12:] = self._start + blend * self._delta
        kp[12:] = TRACK_KP[12:] + blend * (WALK_KP[12:] - TRACK_KP[12:])
        kd[12:] = TRACK_KD[12:] + blend * (WALK_KD[12:] - TRACK_KD[12:])
        return result, kp, kd
