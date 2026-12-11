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

"""Stationary simulation handover evidence and complete-command screening.

This is not a contact estimator. A simulation evaluator supplies measured root
and contacts from the same physics sample; ordinary Desktop/RPC callers cannot
assert support. A live sensor/estimator contract remains to be qualified.
"""

from dataclasses import dataclass
import math
from typing import Protocol, runtime_checkable

from dimos.control.task import CoordinatorState, JointCommandOutput
from dimos.robot.unitree.g1.control_history import PublishedControlFrame, PublishedControlHistory

# Same preregistered gates as the native transfer experiment. These screen a
# stationary simulation transfer, not hardware safety or moving/load transfers.
HANDOVER_LIMITS = {
    "target_jump_rad": 0.2,
    "requested_torque_jump_fraction": 0.25,
    "entry_joint_speed_rad_s": 2.0,
    "entry_root_speed_m_s": 0.1,
    "entry_angular_speed_rad_s": 0.3,
}
MAX_EVIDENCE_AGE = 0.04


@runtime_checkable
class HandoverSource(Protocol):
    def release_motor_ownership(self) -> None: ...


@runtime_checkable
class StationaryHandoverCandidate(Protocol):
    def prepare_stationary_handover(
        self, history: PublishedControlHistory, reference_qpos: list[float], t_now: float
    ) -> int: ...
    def preview_stationary_handover(self, state: CoordinatorState) -> JointCommandOutput: ...
    def accept_stationary_handover(self) -> None: ...
    def cancel_stationary_handover(self) -> None: ...


@dataclass(frozen=True, slots=True)
class SimulatorHandoverEvidence:
    """Measured support/root plus the explicit incoming stationary local reference.

    ``captured_at`` uses the coordinator monotonic clock. Forces are measured
    external normal contact loads on each foot; non-foot includes torso, arms,
    grippers and leg contacts. A held/carried object therefore rejects this first
    unloaded protocol. Root height is relative to the supporting floor.
    """

    captured_at: float
    reference_qpos: tuple[float, ...]
    root_height: float
    root_speed: float
    left_support_n: float
    right_support_n: float
    nonfoot_contact_n: float

    def validate(self, frame: PublishedControlFrame, now: float) -> None:
        values = (
            self.captured_at,
            self.root_height,
            self.root_speed,
            self.left_support_n,
            self.right_support_n,
            self.nonfoot_contact_n,
            *self.reference_qpos,
        )
        if len(self.reference_qpos) != 36 or not all(math.isfinite(x) for x in values):
            raise ValueError("Invalid handover evidence/reference")
        if not 0 <= now - self.captured_at <= MAX_EVIDENCE_AGE:
            raise ValueError("Handover contact/root evidence is stale or in the future")
        if abs(frame.observed_at - self.captured_at) > MAX_EVIDENCE_AGE:
            raise ValueError("Contact/root evidence does not match the control observation")
        if not 0 <= now - frame.observed_at <= MAX_EVIDENCE_AGE:
            raise ValueError("Handover control observation expired")
        if self.root_height < 0.45 or abs(self.reference_qpos[2] - self.root_height) > 0.05:
            raise ValueError("Handover requires a standing height and an aligned reference")
        if self.left_support_n < 10 or self.right_support_n < 10 or self.nonfoot_contact_n > 1:
            raise ValueError("Handover requires both feet supported and no other contact load")
        if min(self.root_speed, self.nonfoot_contact_n) < 0:
            raise ValueError("Handover speed/contact magnitudes must be nonnegative")
        _, x, y, _ = frame.quaternion
        if 1 - 2 * (x * x + y * y) < math.cos(0.35):
            raise ValueError("Handover requires an upright pelvis")
        metrics = {
            "entry_joint_speed_rad_s": max(abs(x) for x in frame.dq),
            "entry_root_speed_m_s": self.root_speed,
            "entry_angular_speed_rad_s": math.sqrt(sum(x * x for x in frame.gyro)),
        }
        for key, value in metrics.items():
            if value > HANDOVER_LIMITS[key]:
                raise ValueError(f"Handover {key} {value:.6g} exceeds {HANDOVER_LIMITS[key]}")


def screen_command(
    previous: PublishedControlFrame,
    incoming: PublishedControlFrame,
    effort_bounds: tuple[float, ...],
) -> dict[str, float]:
    """Compare full PD commands at incoming measured q/dq, before plant dynamics."""
    if len(effort_bounds) != 29 or not all(math.isfinite(v) and v > 0 for v in effort_bounds):
        raise ValueError("Handover requires finite bidirectional declared effort bounds")

    def torque(frame: PublishedControlFrame) -> list[float]:
        return [
            kp * (target - q) + kd * (velocity - dq) + effort
            for kp, target, q, kd, velocity, dq, effort in zip(
                frame.kp,
                frame.target,
                incoming.q,
                frame.kd,
                frame.target_velocity,
                incoming.dq,
                frame.feedforward,
                strict=True,
            )
        ]

    jumps = [abs(a - b) for a, b in zip(torque(incoming), torque(previous), strict=True)]
    metrics = {
        "target_jump_rad": max(
            abs(a - b) for a, b in zip(incoming.target, previous.target, strict=True)
        ),
        "requested_torque_jump_fraction": max(
            a / b for a, b in zip(jumps, effort_bounds, strict=True)
        ),
    }
    for key, value in metrics.items():
        if value > HANDOVER_LIMITS[key]:
            raise ValueError(f"Handover {key} {value:.6g} exceeds {HANDOVER_LIMITS[key]}")
    return metrics
