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

"""Wrist constraints on a learned G1 whole-body motion reference.

The locomotion generator owns the root and legs. This reference-space solver
adjusts waist and arms together, retaining a soft torso target from the current
motion frame. It never writes motor targets, infers operator feet, or uses head
orientation as a torso measurement. Dynamic feasibility belongs to the consuming
tracker and must be qualified on the complete robot/payload plant.
"""

from dataclasses import dataclass
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
import pinocchio as pin
from scipy.spatial.transform import Rotation

from dimos.control.components import split_joint_name
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL, G1_JOINT_NAMES

FloatArray = NDArray[np.float64]
SparseMode = Literal["two_point", "three_point", "five_point"]
CONTROL_RATE = 50.0
JOINT_NAMES = tuple(f"{split_joint_name(name)[1]}_joint" for name in G1_JOINT_NAMES)
KEYPOINT_NAMES = (
    "pelvis",
    "torso_link",
    "right_ankle_roll_link",
    "left_ankle_roll_link",
    "left_wrist_yaw_link",
    "right_wrist_yaw_link",
)


def finite(values: NDArray[Any], shape: tuple[int, ...], name: str) -> FloatArray:
    result = np.asarray(values, dtype=np.float64)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"{name} must have shape {shape} and contain finite values")
    return result


def quaternion(values: NDArray[Any], name: str) -> FloatArray:
    result = finite(values, (4,), name)
    if abs(float(np.linalg.norm(result)) - 1.0) > 1e-3:
        raise ValueError(f"{name} must be a unit quaternion in WXYZ order")
    return result


@dataclass(frozen=True)
class RootState:
    """Pelvis position (m) and linear velocity (m/s) in the same world frame."""

    position: FloatArray
    velocity: FloatArray


@dataclass(frozen=True)
class KeypointPoses:
    """Six world body poses in KEYPOINT_NAMES order; orientations are WXYZ."""

    positions: FloatArray
    orientations: FloatArray


@dataclass(frozen=True)
class SparseReference:
    """Already world-aligned targets, shaped (lookahead slots, six bodies, 3 or 4).

    Visibility is fixed by the trained mode. A three-point torso target must be
    supplied explicitly; this adapter never substitutes a headset for a torso.
    Input freshness and transition suitability belong to the owning task.
    """

    mode: SparseMode
    positions: FloatArray
    orientations: FloatArray


def keypoint_arrays(
    positions: FloatArray, orientations: FloatArray, shape: tuple[int, ...], name: str
) -> tuple[FloatArray, FloatArray]:
    pos = finite(positions, (*shape, 3), f"{name} positions")
    quat = finite(orientations, (*shape, 4), f"{name} orientations")
    if np.any(np.abs(np.linalg.norm(quat, axis=-1) - 1.0) > 1e-3):
        raise ValueError(f"{name} orientations must be unit WXYZ quaternions")
    return pos, quat


@dataclass(frozen=True)
class MotorTargets:
    """Native absolute joint commands and trained gains in G1 hardware order."""

    q: FloatArray
    dq: FloatArray
    tau: FloatArray
    kp: FloatArray
    kd: FloatArray


class MotionWristRetargeter:
    """Retarget both pelvis-relative wrists while preserving the planned gait.

    Construct during task preparation. Call once per generated 50 Hz reference
    frame. The runtime budgets current/lookahead solves within its control tick;
    asynchronous neural planning is separate. Velocity limits apply to the delivered
    upper-body reference, including motion of the learned torso. ``reset`` clears
    continuity only at an explicit reference initialization, never on a clutch.
    """

    def __init__(self, *, preview: bool = False) -> None:
        self._preview = preview
        self.model = pin.buildModelFromXML(G1_JOINT_MODEL.load().xml)
        self.data = self.model.createData()
        self.q_indices = np.array(
            [self.model.joints[self.model.getJointId(n)].idx_q for n in G1_JOINT_NAMES]
        )
        v_indices = np.array(
            [self.model.joints[self.model.getJointId(n)].idx_v for n in G1_JOINT_NAMES]
        )
        self.v_indices = v_indices[12:]
        self.lower = self.model.lowerPositionLimit[self.q_indices]
        self.upper = self.model.upperPositionLimit[self.q_indices]
        self.velocity_limit = self.model.velocityLimit[v_indices]
        self.frames = [
            self.model.getFrameId(name)
            for name in ("left_wrist_yaw_link", "right_wrist_yaw_link", "torso_link")
        ]
        if any(frame >= self.model.nframes for frame in self.frames):
            raise ValueError("G1 reference model is missing a wrist or torso frame")
        self.previous: NDArray[np.float64] | None = None
        self.position_error_m = np.zeros(2)
        self.orientation_error_rad = np.zeros(2)
        # Lifetime count. The preview solver is re-seeded on every control tick.
        self.rejected_solves = 0

    def reset(self, joints: NDArray[Any]) -> None:
        """Start continuity at an explicitly supplied 29-joint reference pose."""
        self.previous = self._joints(joints).copy()

    def _joints(self, joints: NDArray[Any]) -> NDArray[np.float64]:
        result = np.asarray(joints, dtype=np.float64)
        if result.shape != (29,) or not np.isfinite(result).all():
            raise ValueError("G1 motion reference requires 29 finite joint angles")
        invalid = (result < self.lower) | (result > self.upper)
        if invalid.any():
            i = int(invalid.argmax())
            raise ValueError(
                f"G1 motion reference exceeds model joint position limits for {G1_JOINT_NAMES[i]}: "
                f"{result[i]:.6f} outside [{self.lower[i]:.6f}, {self.upper[i]:.6f}] rad"
            )
        return result

    def solve(
        self,
        joints: NDArray[Any],
        wrist_positions: NDArray[Any],
        wrist_quaternions: NDArray[Any],
        *,
        dt: float = 0.02,
        max_velocity: float = 2.0,
        continuity_m_per_rad: float = 0.0,
    ) -> NDArray[np.float64]:
        """Return DDS-order joint references; root/leg motion remains prescribed.

        Wrist poses are metres and WXYZ in the current reference pelvis frame.
        They are desired operator/task poses, not measured robot or human joints.
        Residuals describe the delivered bounded reference, not the last IK iterate.
        """
        planned = self._joints(joints)
        positions = np.asarray(wrist_positions, dtype=np.float64)
        quaternions = np.asarray(wrist_quaternions, dtype=np.float64)
        if (
            positions.shape != (2, 3)
            or quaternions.shape != (2, 4)
            or not np.isfinite(positions).all()
            or not np.isfinite(quaternions).all()
            or not np.all(np.abs(np.linalg.norm(quaternions, axis=1) - 1) <= 1e-3)
            or not np.isfinite([dt, max_velocity]).all()
            or min(dt, max_velocity) <= 0
        ):
            raise ValueError("Wrist reference requires finite poses, unit WXYZ and positive timing")
        q = pin.neutral(self.model)
        q[self.q_indices] = planned
        pin.framesForwardKinematics(self.model, self.data, q)
        targets = [
            pin.SE3(rotation, position)
            for rotation, position in zip(
                Rotation.from_quat(quaternions, scalar_first=True).as_matrix(),
                positions,
                strict=True,
            )
        ] + [self.data.oMf[self.frames[2]].copy()]
        previous = planned if self.previous is None else self.previous
        upper = self.q_indices[12:]
        q[upper] = previous[12:]
        lo = np.maximum(self.lower[12:], previous[12:] - max_velocity * dt)
        hi = np.minimum(self.upper[12:], previous[12:] + max_velocity * dt)
        # Position/orientation units are explicit: 0.2 m/rad for wrists, a softer
        # torso prior. The learned root and leg references are not optimization DOFs.
        weights = np.array([1, 1, 1, 0.2, 0.2, 0.2] * 2 + [0.25] * 3 + [0.1] * 3)
        # Damping regularizes the Newton step. A separate motion cost
        # keeps a redundant arm near the last *published* posture when
        # several joint configurations reach the same wrist poses.
        continuity = continuity_m_per_rad**2
        damping = (1e-4 + continuity) * np.eye(len(upper))
        for _ in range(12):
            pin.computeJointJacobians(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)
            errors, jacobians = [], []
            try:
                for frame, target in zip(self.frames, targets, strict=True):
                    delta = self.data.oMf[frame].actInv(target)
                    residual = pin.log6(delta)
                    errors.append(residual.vector)
                    local = pin.getFrameJacobian(self.model, self.data, frame, pin.LOCAL)
                    # Jlog6(delta.inverse()) can be NaN near identity in Pinocchio
                    # 4.1. Differentiate the inverse map instead: Jexp6(-log(delta))
                    # is the inverse of that Jacobian, including translation coupling.
                    jacobians.append(
                        np.linalg.solve(pin.Jexp6(-residual), -local[:, self.v_indices])
                    )
                error = np.concatenate(errors) * weights
                jacobian = np.vstack(jacobians) * weights[:, None]
                gradient = jacobian.T @ error + continuity * (q[upper] - previous[12:])
                update = -np.linalg.solve(jacobian.T @ jacobian + damping, gradient)
                if not np.isfinite(update).all():
                    raise FloatingPointError("Non-finite wrist update")
            except (FloatingPointError, np.linalg.LinAlgError):
                # Discard this solve only. Keep planner legs and the last delivered
                # upper body, including in lookahead. Retry on the next sample.
                self.rejected_solves += 1
                q[upper] = previous[12:]
                break
            candidate = np.clip(q[upper] + np.clip(update, -0.1, 0.1), lo, hi)
            increment = np.max(np.abs(candidate - q[upper]))
            if increment < 1e-8:
                break
            q[upper] = candidate
            # Nine future poses share a 20 ms tick with the current solve and
            # policy inference. Keep the final bounded step, then stop refining
            # a prediction once every joint has changed by less than 0.1 mrad.
            if self._preview and increment < 1e-4:
                break
        pin.framesForwardKinematics(self.model, self.data, q)
        for index in range(2):
            actual = self.data.oMf[self.frames[index]]
            self.position_error_m[index] = np.linalg.norm(actual.translation - positions[index])
            self.orientation_error_rad[index] = np.linalg.norm(
                pin.log3(actual.rotation.T @ targets[index].rotation)
            )
        result = planned.copy()
        result[12:] = q[upper]
        self.previous = result.copy()
        return result
