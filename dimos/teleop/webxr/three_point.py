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

"""Calibrated head-relative wrist targets for humanoid policy adapters.

NVIDIA's producer uses pelvis-relative wrists and neck from a body skeleton,
not the viewer pose. With only two grips and a headset, pelvis and torso motion
are unobservable. Hold the measured torso target, use head translation as a root
proxy, and calibrate wrist displacement and grip frames against measured FK.
Head orientation supplies heading on entry only; looking around is not a torso
command. Full-body tracking remains the path for measured torso/leg motion.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.teleop.utils.teleop_transforms import WEBXR_TO_ROBOT_FRAME

POINT_NAMES = ("left", "right", "head")
THREE_POINT_TIMEOUT = 0.15
MAX_PENDING_FRAMES = 16

PoseSample = tuple[NDArray[np.float64], Rotation, float, float]


class ThreePointReference:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._poses: dict[str, PoseSample] = {}
        self._pending: dict[float, dict[str, PoseSample]] = {}
        self._capture_ts = -math.inf
        self._calibration: (
            tuple[NDArray[np.float64], Rotation, NDArray[np.float64], Rotation] | None
        ) = None
        self.reason: str | None = None
        self._receipts: dict[str, tuple[float, float | None]] = {}
        self._received = self._ignored = self._invalid = self._completed = 0
        self._completed_at: float | None = None
        self._assembly_ms = self._max_assembly_ms = self._max_complete_gap_ms = 0.0

    def pose(self, pose: PoseStamped, now: float) -> None:
        name = pose.frame_id
        if name not in POINT_NAMES:
            return
        self._received += 1
        self._receipts[name] = (now, pose.ts if math.isfinite(pose.ts) else None)
        # All three sources carry one XR-frame timestamp, but arrive on
        # independent streams. Late or duplicated committed frames are inert.
        if pose.ts <= self._capture_ts:
            self._ignored += 1
            return
        position = np.asarray(tuple(pose.position), dtype=np.float64)
        quaternion = np.asarray(tuple(pose.orientation), dtype=np.float64)
        if (
            not np.isfinite(position).all()
            or not np.isfinite(quaternion).all()
            or not math.isfinite(pose.ts)
            or abs(np.linalg.norm(quaternion) - 1) > 0.01
        ):
            self._invalid += 1
            self._poses.pop(name, None)
            self._pending.clear()
            if math.isfinite(pose.ts):
                self._capture_ts = pose.ts
            self.reason = f"Invalid {name} tracking pose"
            return
        frame = self._pending.setdefault(pose.ts, {})
        # A repeated publication cannot refresh the original receipt lease.
        frame.setdefault(name, (position, Rotation.from_quat(quaternion), pose.ts, now))
        if all(point in frame for point in POINT_NAMES):
            self._poses = frame
            self._capture_ts = pose.ts
            self._completed += 1
            self._assembly_ms = (
                max(sample[3] for sample in frame.values())
                - min(sample[3] for sample in frame.values())
            ) * 1000
            self._max_assembly_ms = max(self._max_assembly_ms, self._assembly_ms)
            if self._completed_at is not None:
                self._max_complete_gap_ms = max(
                    self._max_complete_gap_ms, (now - self._completed_at) * 1000
                )
            self._completed_at = now
        self._pending = {
            ts: samples
            for ts, samples in sorted(self._pending.items())[-MAX_PENDING_FRAMES:]
            if ts > self._capture_ts
            and all(0 <= now - sample[3] <= THREE_POINT_TIMEOUT for sample in samples.values())
        }

    def fresh(self, now: float) -> bool:
        if not all(name in self._poses for name in POINT_NAMES):
            self.reason = "Need tracked head and both controllers"
            return False
        samples = [self._poses[name] for name in POINT_NAMES]
        if not all(0 <= now - sample[3] <= THREE_POINT_TIMEOUT for sample in samples):
            self.reason = "Head or controller tracking timed out"
            return False
        # Hold the last complete capture while the next one is in flight.
        # Its earliest receipt still expires at the original 150 ms deadline.
        self.reason = None
        return True

    def calibrate(self, robot_points: NDArray[np.float64], now: float) -> None:
        """Align the three tracked points to root-relative robot FK once on entry."""
        if not self.fresh(now):
            raise ValueError(self.reason)
        if robot_points.shape != (3, 7) or not np.isfinite(robot_points).all():
            raise ValueError("Three-point calibration needs three finite robot FK poses")
        basis = Rotation.from_matrix(WEBXR_TO_ROBOT_FRAME[:3, :3])
        head = self._poses["head"][1]
        forward = basis.apply(head.apply([0, 0, -1]))
        if np.linalg.norm(forward[:2]) < 0.2:
            raise ValueError("Look forward to calibrate three-point tracking")
        heading = Rotation.from_euler("z", -math.atan2(forward[1], forward[0])) * basis
        positions = np.stack([self._poses[name][0] for name in POINT_NAMES])
        rotations = Rotation.concatenate([self._poses[name][1] for name in POINT_NAMES[:2]])
        # XR grip axes are not SMPL wrist axes. Resolve their fixed local mount
        # on entry instead of treating raw grip quaternions as skeleton poses.
        grip_to_wrist = (heading * rotations).inv() * Rotation.from_quat(robot_points[:2, 3:])
        self._calibration = (
            positions[:2] - positions[2],
            grip_to_wrist,
            robot_points.copy(),
            heading,
        )
        self.reason = None

    def targets(self) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
        if self._calibration is None:
            raise ValueError("Three-point tracking has not been calibrated")
        initial_relative_positions, grip_to_wrist, robot, heading = self._calibration
        positions = np.stack([self._poses[name][0] for name in POINT_NAMES])
        rotations = Rotation.concatenate([self._poses[name][1] for name in POINT_NAMES[:2]])
        position_targets = robot[:, :3].copy()
        position_targets[:2] += heading.apply(
            positions[:2] - positions[2] - initial_relative_positions
        )
        # Equivalent to NVIDIA's offset * calibrated_wrist once the grip's
        # local frame is aligned: the initial aligned wrist is already robot FK,
        # so that offset is identity. Preserve the physical world rotation axes.
        orientation_targets = Rotation.concatenate(
            [heading * rotations * grip_to_wrist, Rotation.from_quat(robot[2, 3:])]
        )
        return (
            position_targets.astype(np.float32).reshape(9),
            orientation_targets.as_quat(scalar_first=True).astype(np.float32).reshape(12),
        )

    def status(self, now: float) -> dict[str, Any]:
        newest = max(self._pending, default=None)
        return {
            "calibrated": self._calibration is not None,
            "capture_time_s": self._capture_ts if math.isfinite(self._capture_ts) else None,
            "pending_frames": len(self._pending),
            "point_age_ms": {
                name: (now - sample[3]) * 1000 for name, sample in self._poses.items()
            },
            "reason": self.reason,
            "delivery": {
                "scope": "since reference reset; ages use backend monotonic receipt time",
                "received_messages": self._received,
                "ignored_old_messages": self._ignored,
                "invalid_poses": self._invalid,
                "completed_frames": self._completed,
                "receipt_age_ms": {
                    name: (now - sample[0]) * 1000 for name, sample in self._receipts.items()
                },
                "received_capture_time_s": {
                    name: sample[1] for name, sample in self._receipts.items()
                },
                "latest_pending_capture_time_s": newest,
                "latest_pending_missing": [
                    name for name in POINT_NAMES if name not in self._pending[newest]
                ]
                if newest is not None
                else [],
                "last_assembly_ms": self._assembly_ms,
                "max_assembly_ms": self._max_assembly_ms,
                "max_complete_gap_ms": self._max_complete_gap_ms,
            },
        }
