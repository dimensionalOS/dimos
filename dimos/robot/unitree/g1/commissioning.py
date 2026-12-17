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

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
import time
from typing import TYPE_CHECKING, Literal, Protocol

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.spec.utils import Spec

if TYPE_CHECKING:
    from dimos.control.holosoma.stand import StandRamp
    from dimos.robot.unitree.g1.motion_reference import FloatArray, MotorTargets, RootState

CommissioningMode = Literal["shadow", "supported_stand", "operator"]


class StandBodySpec(Spec, Protocol):
    def prepare_supported_stand(self) -> None: ...


@dataclass
class StandPreview:
    """One second of consecutive, stationary, bounded 50 Hz policy frames."""

    mode: CommissioningMode
    body_ready: Callable[[], bool]
    root_problem: Callable[[float], str | None]
    effort_limits: FloatArray
    position_bounds: FloatArray
    body: StandBodySpec | None = None
    stand: StandRamp | None = None
    samples: int = 0
    last_tick: float | None = None
    reason: str | None = "Arm to preview stationary tracking without motor output"
    max_target_error_rad: float = 0.0
    max_effort_fraction: float = 0.0
    generation: int = 0
    checking: bool = False
    start_policy: bool = False
    verified: bool = False
    waiting_for: str | None = None

    def reset(self, reason: str | None = None) -> None:
        self.start_policy = False
        self.generation += 1
        self.verified = False
        self.samples = 0
        self.last_tick = None
        self.max_target_error_rad = 0.0
        self.max_effort_fraction = 0.0
        self.waiting_for = None
        self.reason = reason

    @staticmethod
    def bounded(target_error: NDArray[np.float64], torque_fraction: float) -> bool:
        return bool(np.max(np.abs(target_error)) <= 0.45 and 0 <= torque_fraction <= 0.75)

    def check(
        self,
        *,
        now: float,
        root_height: float | None,
        quaternion_wxyz: NDArray[np.float64],
        linear_velocity: NDArray[np.float64] | None,
        gyro: NDArray[np.float64],
        joint_speed: NDArray[np.float64],
        posture_error: NDArray[np.float64],
        target_error: NDArray[np.float64],
        torque_fraction: float,
        inference_ms: float,
        waiting_for: str | None = None,
    ) -> None:
        """Reset the dwell on motion or missed deadlines, without auto-activation."""
        if (
            not np.isfinite([now, torque_fraction, inference_ms]).all()
            or (root_height is not None and not np.isfinite(root_height))
            or (
                linear_velocity is not None
                and (linear_velocity.shape != (3,) or not np.isfinite(linear_velocity).all())
            )
            or not all(
                vector.shape == (count,) and np.isfinite(vector).all()
                for vector, count in (
                    (quaternion_wxyz, 4),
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
        max_error = float(np.max(np.abs(target_error)))
        # Surveyed standing criteria apply only to stationary commissioning.
        screening = self.mode != "operator"
        if screening:
            up_z = Rotation.from_quat(quaternion_wxyz, scalar_first=True).as_matrix()[2, 2]
            if up_z < np.cos(0.18):
                angle = np.degrees(np.arccos(np.clip(up_z, -1, 1)))
                self.reset(f"Surveyed pelvis tilt {angle:.2f} degrees exceeds upright limit")
                return
            if root_height is None:
                self.reset("Missing surveyed pelvis height")
                return
            if not 0.68 <= root_height <= 0.90:
                self.reset(f"Surveyed pelvis height outside standing range ({root_height:.3f} m)")
                return
        if screening and self.last_tick is not None and not 0 < now - self.last_tick <= 0.04:
            self.reset("Preview interrupted by a missed control period")
        elif screening and (
            linear_velocity is None
            or np.linalg.norm(linear_velocity) > 0.2
            or np.linalg.norm(gyro) > 0.25
            or np.max(np.abs(joint_speed)) > 0.5
        ):
            self.reset("Wait for a stationary supported robot")
        elif screening and np.max(np.abs(posture_error)) > 0.30:
            self.reset("Measured joints are too far from the current standing target")
        elif not self.bounded(target_error, torque_fraction):
            self.reset("Predicted standing command outside commissioning limits")
        elif screening and not 0 <= inference_ms < 20.0:
            self.reset("Inference exceeded the 50 Hz budget")
        else:
            self.last_tick = now
            self.max_target_error_rad = max(self.max_target_error_rad, max_error)
            self.max_effort_fraction = max(self.max_effort_fraction, torque_fraction)
            # A healthy posture hold can coexist with an ineligible shadow
            # prediction. It must still pass every measured and motor limit.
            self.waiting_for = waiting_for
            self.samples = 0 if waiting_for else self.samples + 1
            self.reason = None

    def blocked(self, now: float) -> str | None:
        if self.mode == "shadow":
            return "Feedback-only shadow. Motor output was disabled at launch"
        if self.checking:
            return "Checking Unitree controller ownership"
        if self.reason:
            return self.reason
        if self.last_tick is None or (
            self.mode != "operator" and not 0 <= now - self.last_tick <= 0.04
        ):
            return "No recent inference preview"
        if self.waiting_for:
            return self.waiting_for
        if self.mode != "operator" and self.samples < 50:
            return "Waiting for 50 consecutive valid standing predictions"
        if self.body is None:
            return "Missing supported-stand hardware connection"
        return None

    def engagement_blocked(self, now: float) -> str | None:
        if not self.stand or self.stand.stage == "preview":
            return "Activate the supported posture hold first"
        if self.stand.stage == "aligning":
            return "Wait for the standing posture ramp"
        if self.stand.stage != "holding":
            return "Tracking is already engaged"
        if problem := self.blocked(now):
            return problem
        if not self.body_ready() or self.root_problem(now):
            return "Need current measured body and pelvis feedback"
        return None

    def engage(self) -> bool:
        if self.engagement_blocked(time.perf_counter()):
            return False
        assert self.stand is not None
        self.stand.engage()
        return True

    def activate(
        self,
        duration: float,
        *,
        armed: bool,
        measured: FloatArray,
    ) -> str | None:
        """Check feedback again after the synchronous hardware ownership request."""
        now = time.perf_counter()
        if reason := self.blocked(now):
            return reason
        if not armed:
            return "Arm and complete the stationary preview before activation"
        if not np.isfinite(duration) or duration < 3:
            raise ValueError("Commissioning requires at least a three-second ramp")
        if not self.body_ready() or self.root_problem(now):
            return "Need current measured body and pelvis feedback"
        if not self.verified:
            return "Check controller ownership through operator Activate"
        assert self.stand is not None
        self.stand.begin(measured, duration)
        return None

    def command(
        self,
        command: MotorTargets,
        now: float,
        q: FloatArray,
        root: RootState | None,
        quat: FloatArray,
        gyro: FloatArray,
        dq: FloatArray,
        inference_ms: float,
    ) -> MotorTargets:
        """Validate measured motion and the PD law that will actually reach the body."""
        assert self.stand is not None

        def demand(target: MotorTargets) -> float:
            torque = target.kp * (target.q - q) + target.kd * (target.dq - dq) + target.tau
            return float(np.max(np.abs(torque) / self.effort_limits))

        waiting = None
        output = command
        posture = self.stand.hold.q
        aligning = self.stand.stage == "aligning"
        posture_only = aligning and self.mode == "operator"
        if root is None and not posture_only:
            raise G1ControlError("Tracking requires current pelvis feedback")
        if self.mode == "operator" and self.stand.start is None:
            # The first live target is captured from measured joints at activation.
            posture = q
            output = replace(self.stand.hold, q=q)
        elif self.stand.start is not None:
            if not posture_only and not self.bounded(command.q - q, demand(command)):
                if self.stand.blend_step is not None:
                    raise G1ControlError("Tracker outside supported standing limits")
                waiting = "Stationary prediction outside supported standing limits"
            output = self.stand.command(command)
            if aligning:
                waiting = "Wait for the standing posture ramp"
                if self.mode == "operator":
                    posture = output.q
        if self.mode == "operator" and self.stand.blend_step is None:
            # Check both endpoints of the linear ramp and the actual setpoint.
            lower, upper = self.position_bounds.T
            for pose in (q, self.stand.hold.q, output.q):
                if not np.all((lower <= pose) & (pose <= upper)):
                    raise G1ControlError("Standing pose outside G1 joint limits")
        self.check(
            now=now,
            root_height=float(root.position[2]) if root is not None else None,
            quaternion_wxyz=quat,
            linear_velocity=root.velocity if root is not None else None,
            gyro=gyro,
            joint_speed=dq,
            posture_error=posture - q,
            target_error=output.q - q,
            torque_fraction=demand(output),
            inference_ms=inference_ms,
            waiting_for=waiting,
        )
        if self.stand.start is not None:
            if self.reason:
                raise G1ControlError(self.reason)
            if posture_only:
                return output
            if problem := self.root_problem(time.perf_counter()):
                raise G1ControlError(problem)
            # One explicit activation owns this ramp. Never resume a cancelled
            # transition later when measurements happen to improve.
            if self.start_policy and not aligning and self.stand.stage == "holding":
                if waiting is not None:
                    self.start_policy = False
                    raise G1ControlError(waiting)
                if self.mode == "operator" or self.samples >= 50:
                    self.start_policy = False
                    if not self.engage():
                        raise G1ControlError("Standing feedback changed before policy engagement")
        return output
