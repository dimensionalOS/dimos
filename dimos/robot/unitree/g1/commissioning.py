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


"""Admission of a stationary G1 policy after a passive hardware preview.

These are deliberately narrow commissioning limits. They cannot establish
that the G1 is physically supported, the floor is clear, or the measurements
are accurate. Those checks belong to the operator and the calibration trial.
"""

from collections.abc import Callable
from dataclasses import dataclass
import time
from typing import Literal, Protocol

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.spec.utils import Spec

CommissioningMode = Literal["shadow", "supported_stand"]


class StandBodySpec(Spec, Protocol):
    def prepare_supported_stand(self) -> None: ...


@dataclass
class StandPreview:
    """One second of consecutive, stationary, bounded 50 Hz policy frames."""

    mode: CommissioningMode
    body: StandBodySpec | None = None
    samples: int = 0
    last_tick: float | None = None
    reason: str | None = "Arm to preview stationary tracking without motor output"
    max_target_error_rad: float = 0.0
    max_effort_fraction: float = 0.0
    generation: int = 0
    checking: bool = False
    verified: bool = False

    def reset(self, reason: str | None = None) -> None:
        self.generation += 1
        self.verified = False
        self.samples = 0
        self.last_tick = None
        self.max_target_error_rad = 0.0
        self.max_effort_fraction = 0.0
        self.reason = reason

    def check(
        self,
        *,
        now: float,
        root_height: float,
        quaternion_wxyz: NDArray[np.float64],
        linear_velocity: NDArray[np.float64],
        gyro: NDArray[np.float64],
        joint_speed: NDArray[np.float64],
        posture_error: NDArray[np.float64],
        target_error: NDArray[np.float64],
        torque_fraction: float,
        inference_ms: float,
    ) -> None:
        """Reset the dwell on motion or missed deadlines, without auto-activation."""
        if (
            not np.isfinite([now, root_height, torque_fraction, inference_ms]).all()
            or not all(
                vector.shape == (count,) and np.isfinite(vector).all()
                for vector, count in (
                    (quaternion_wxyz, 4),
                    (linear_velocity, 3),
                    (gyro, 3),
                    (joint_speed, 29),
                    (posture_error, 29),
                    (target_error, 29),
                )
            )
            or abs(np.linalg.norm(quaternion_wxyz) - 1) > 0.001
        ):
            self.reset("Nonfinite standing observation or command")
            return
        up_z = Rotation.from_quat(quaternion_wxyz, scalar_first=True).as_matrix()[2, 2]
        max_error = float(np.max(np.abs(target_error)))
        if self.last_tick is not None and not 0 < now - self.last_tick <= 0.04:
            self.reset("Preview interrupted by a missed control period")
        elif not 0.68 <= root_height <= 0.90 or up_z < np.cos(0.18):
            self.reset("Check upright support, pelvis height and IMU alignment")
        elif (
            np.linalg.norm(linear_velocity) > 0.2
            or np.linalg.norm(gyro) > 0.25
            or np.max(np.abs(joint_speed)) > 0.5
        ):
            self.reset("Wait for a stationary supported robot")
        elif np.max(np.abs(posture_error)) > 0.30:
            self.reset("Start near the checkpoint standing pose")
        elif not (max_error <= 0.45 and 0 <= torque_fraction <= 0.75):
            self.reset("Predicted standing command outside commissioning limits")
        elif not 0 <= inference_ms < 20.0:
            self.reset("Inference exceeded the 50 Hz budget")
        else:
            self.last_tick = now
            self.max_target_error_rad = max(self.max_target_error_rad, max_error)
            self.max_effort_fraction = max(self.max_effort_fraction, torque_fraction)
            self.samples += 1
            self.reason = None

    def blocked(self, now: float) -> str | None:
        if self.mode == "shadow":
            return "Feedback-only shadow. Motor output was disabled at launch"
        if self.checking:
            return "Checking Unitree controller ownership"
        if self.reason:
            return self.reason
        if self.last_tick is None or not 0 <= now - self.last_tick <= 0.04:
            return "No recent inference preview"
        if self.samples < 50:
            return "Waiting for 50 consecutive valid standing predictions"
        if self.body is None:
            return "Missing supported-stand hardware connection"
        return None

    def authorize(
        self,
        duration: float,
        *,
        armed: bool,
        body_ready: Callable[[], bool],
        root_problem: Callable[[float], str | None],
    ) -> str | None:
        """Check feedback again after the synchronous hardware ownership request."""
        now = time.perf_counter()
        if reason := self.blocked(now):
            return reason
        if not armed:
            return "Arm and complete the stationary preview before activation"
        if not np.isfinite(duration) or duration < 3:
            raise ValueError("Commissioning requires at least a three-second ramp")
        if not body_ready() or root_problem(now):
            return "Need current measured body and pelvis feedback"
        if not self.verified:
            return "Check controller ownership through operator Activate"
        return None
