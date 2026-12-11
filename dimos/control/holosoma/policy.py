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

"""Device-free Holosoma inference in the G1 hardware joint order.

The caller owns the control clock, feedback freshness, actuator limits and
serialization. This adapter opens no robot connection and starts no threads.
Observations, history, alignment, action scaling and gains belong to the pinned
upstream library; no SONIC or HGPT policy constants are substituted.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import holosoma_inference as inference
from holosoma_inference.tracking.contract import parse_tracker_contract
from holosoma_inference.tracking.reference import ReferenceMotion
import numpy as np
from numpy.typing import NDArray

from dimos.control.components import make_humanoid_joints, split_joint_name
from dimos.control.holosoma.models import Variant

FloatArray = NDArray[np.float64]
Backend = Literal["cpu", "cuda", "tensorrt"]
SparseMode = Literal["two_point", "three_point", "five_point"]
CONTROL_RATE = 50.0
JOINT_NAMES = tuple(f"{split_joint_name(name)[1]}_joint" for name in make_humanoid_joints("g1"))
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


class Tracker:
    def __init__(self, path: Path, variant: Variant, backend: Backend = "cpu") -> None:
        history = "repeat_first_valid_obs" if variant == "local" else "zero_pad"
        self.native = inference.Policy.from_live_model(
            str(path), backend=backend, intra_op_threads=1, history_initialization=history
        )
        self.contract = parse_tracker_contract(self.native.model_metadata)
        if tuple(self.native.dof_names) != JOINT_NAMES:
            raise ValueError("Holosoma native output must use the G1 hardware joint order")
        expected_kind = "local" if variant == "local" else "global"
        if self.contract.kind != expected_kind or self.contract.control_rate_hz != CONTROL_RATE:
            raise ValueError("Holosoma variant or control rate does not match the checkpoint")
        if self.contract.uses("pose_validity") != (variant == "global_superodom"):
            raise ValueError("Holosoma root-pose validity contract does not match the variant")
        self.variant = variant
        self.native.set_control_interval(1.0 / CONTROL_RATE)
        self._reference_set = False
        self._sparse_mode: SparseMode | None = None
        self._elapsed: float | None = None

    def load_reference(self, path: Path) -> ReferenceMotion:
        return ReferenceMotion.load(
            path,
            dof_names=JOINT_NAMES,
            anchor_body=self.contract.anchor_body,
            joint_velocity=self.contract.reference_joint_velocity,
            control_rate_hz=CONTROL_RATE,
            anchor_position=self.native.uses_root_position,
        )

    def set_reference(
        self, reference: ReferenceMotion, frame: int, *, sparse: SparseReference | None = None
    ) -> None:
        """Supply the trained lookahead without clearing episode history/alignment.

        ReferenceMotion must be in JOINT_NAMES order. Independent clips require
        reset(); streaming windows do not. This follows upstream NativeTrackerRunner.
        """
        if reference.fps != CONTROL_RATE or frame < 0:
            raise ValueError("Holosoma references require 50 Hz and a nonnegative frame")
        frames = [frame + offset for offset in self.native.lookahead_offsets]
        window = inference.ReferenceWindow()
        if sparse is not None:
            if sparse.mode not in self.native.sparse_modes:
                raise ValueError(f"{self.variant} does not support sparse mode {sparse.mode}")
            pos, quat = keypoint_arrays(
                sparse.positions, sparse.orientations, (len(frames), 6), "sparse reference"
            )
            window.tracking_mode = sparse.mode
            window.keypoint_pos_w = pos.reshape(-1, 3)
            window.keypoint_quat_wxyz = quat.reshape(-1, 4)
        window.q = np.concatenate(
            [finite(reference.joint_pos(f), (29,), "reference q") for f in frames]
        )
        window.dq = np.concatenate(
            [finite(reference.joint_vel(f), (29,), "reference dq") for f in frames]
        )
        window.quat = [
            quaternion(reference.anchor_quat_w(f), "reference orientation") for f in frames
        ]
        current = inference.PolicyReferenceFrame()
        current.q = finite(reference.joint_pos(frame), (29,), "current reference q")
        current.dq = finite(reference.joint_vel(frame), (29,), "current reference dq")
        current.quat = quaternion(reference.anchor_quat_w(frame), "current reference orientation")
        if self.native.uses_root_position:
            window.pos = [finite(reference.anchor_pos_w(f), (3,), "reference root") for f in frames]
            current.pos = finite(reference.anchor_pos_w(frame), (3,), "current reference root")
        window.current = current
        self.native.set_reference(window)
        self._sparse_mode = sparse.mode if sparse else None
        self._reference_set = True

    def reset(self) -> None:
        """Clear history/action feedback and recapture alignment on the next step."""
        self.native.reset()
        self._elapsed = None

    def step(
        self,
        q: NDArray[Any],
        dq: NDArray[Any],
        quat_wxyz: NDArray[Any],
        gyro_body: NDArray[Any],
        *,
        elapsed_seconds: float,
        root: RootState | None = None,
        keypoints: KeypointPoses | None = None,
    ) -> MotorTargets:
        if not self._reference_set:
            raise ValueError("Set a Holosoma reference before stepping")
        if not np.isfinite(elapsed_seconds) or elapsed_seconds < 0:
            raise ValueError("Elapsed time must be finite and nonnegative")
        if self._elapsed is not None and elapsed_seconds <= self._elapsed:
            raise ValueError("Holosoma control time must advance; reset before a new episode")
        if self.variant == "global_mocap" and root is None:
            raise ValueError("Global Mocap requires a valid world pelvis pose and velocity")
        state = inference.RobotState()
        state.dof_pos = finite(q, (29,), "joint positions")
        state.dof_vel = finite(dq, (29,), "joint velocities")
        state.base_quat_wxyz = quaternion(quat_wxyz, "pelvis orientation")
        state.base_ang_vel = finite(gyro_body, (3,), "body angular velocity")
        if self._sparse_mode:
            if keypoints is None:
                raise ValueError("Sparse tracking requires actual world robot keypoint poses")
            positions, orientations = keypoint_arrays(
                keypoints.positions, keypoints.orientations, (6,), "robot keypoints"
            )
            state.keypoint_pos_w = positions
            state.keypoint_quat_wxyz = orientations
        if root is not None:
            state.base_pos = finite(root.position, (3,), "world pelvis position")
            state.base_lin_vel = finite(root.velocity, (3,), "world pelvis velocity")
        self.native.set_root_pose_valid(root is not None)
        self.native.set_elapsed_seconds(elapsed_seconds)
        command = self.native.step(state)
        self._elapsed = elapsed_seconds
        return MotorTargets(
            **{
                name: finite(np.asarray(getattr(command, name)), (29,), f"motor {name}").copy()
                for name in ("q", "dq", "tau", "kp", "kd")
            }
        )
