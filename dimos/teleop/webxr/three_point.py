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

"""Anatomical whole-body 3-point retargeting for humanoid policy adapters.

Maps an operator's standing room-anchored head and both hands directly into the
humanoid's pelvis-relative 3-point VR targets with proportional human-to-G1
scaling, bounded torso lean/crouch from head translation, canonical 1:1 wrist
orientation, and smooth cubic entry/exit ramps.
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
THREE_POINT_TIMEOUT = 0.35
MAX_PENDING_FRAMES = 16
HAND_SCALE = 0.78
ENTRY_RAMP_SECONDS = 0.6
EXIT_RAMP_SECONDS = 0.6

_HAND_MIN = np.array([-0.25, -0.72, -0.35], dtype=np.float64)
_HAND_MAX = np.array([0.75, 0.72, 0.80], dtype=np.float64)
_HEAD_DELTA_MIN = np.array([-0.12, -0.15, -0.24], dtype=np.float64)
_HEAD_DELTA_MAX = np.array([0.22, 0.15, 0.08], dtype=np.float64)
_NECK_LINK_LENGTH_M = 0.35
# If the operator walks or sits far enough to drag the room anchor past this
# displacement outside the lean/crouch box, smoothly recenter the anchor to
# their new head position so hands and torso never stay pinned to clip rails.
_RELOCATE_THRESHOLD_M = 0.15
_RECENTER_TAU_S = 0.8
_RECENTER_DONE_M = 0.015

PoseSample = tuple[NDArray[np.float64], Rotation, float, float]


def _smoothstep(u: float) -> float:
    x = max(0.0, min(1.0, u))
    return x * x * (3.0 - 2.0 * x)


def _slerp_rotations(start: Rotation, end: Rotation, alpha: float) -> Rotation:
    if alpha <= 0.0:
        return start
    if alpha >= 1.0:
        return end
    rel = end * start.inv()
    return Rotation.from_rotvec(rel.as_rotvec() * alpha) * start


class ThreePointReference:
    def __init__(
        self,
        *,
        hand_scale: float = HAND_SCALE,
        entry_ramp_seconds: float = ENTRY_RAMP_SECONDS,
        exit_ramp_seconds: float = EXIT_RAMP_SECONDS,
        wrist_offsets: tuple[tuple[float, float, float], tuple[float, float, float]] = (
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        ),
        hand_z_offset: float = 0.0,
    ) -> None:
        self.hand_scale = float(hand_scale)
        self.entry_ramp_seconds = float(entry_ramp_seconds)
        self.exit_ramp_seconds = float(exit_ramp_seconds)
        self.wrist_offsets = np.asarray(wrist_offsets, dtype=np.float64).reshape(2, 3)
        self.hand_z_offset = float(hand_z_offset)
        self.reset()

    def reset(self) -> None:
        self._poses: dict[str, PoseSample] = {}
        self._pending: dict[float, dict[str, PoseSample]] = {}
        self._capture_ts = -math.inf
        self._calibration: (
            tuple[NDArray[np.float64], NDArray[np.float64], Rotation, Rotation, float] | None
        ) = None
        self._anchor_home: NDArray[np.float64] | None = None
        self._recentering = False
        self._last_target_now: float | None = None
        self._last_positions: NDArray[np.float64] | None = None
        self._last_orientations: Rotation | None = None
        self._exit_start: tuple[NDArray[np.float64], Rotation, float] | None = None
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
        """Anchor standing head position, forward heading, and entry FK once on entry."""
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
        head_origin = self._poses["head"][0].copy()
        self._calibration = (head_origin, robot_points.copy(), heading, basis.inv(), now)
        self._anchor_home = head_origin.copy()
        self._recentering = False
        self._last_target_now = now
        self._last_positions = robot_points[:, :3].copy()
        self._last_orientations = Rotation.from_quat(robot_points[:, 3:])
        self._exit_start = None
        self.reason = None

    def targets(self, now: float | None = None) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
        if self._calibration is None:
            raise ValueError("Three-point tracking has not been calibrated")
        head_origin, robot_entry, heading, basis_inv, calibrated_at = self._calibration
        positions = np.stack([self._poses[name][0] for name in POINT_NAMES])
        rotations = Rotation.concatenate([self._poses[name][1] for name in POINT_NAMES[:2]])
        robot_head_0 = robot_entry[2, :3]

        # Keep head_origin fixed inside the normal lean/crouch box so leaning
        # forward moves the torso without pulling stationary hands backward.
        # If the operator walks or sits outside the box, leash head_origin along
        # the boundary immediately (preventing rail-pinning) and smoothly
        # recenter once relocation exceeds _RELOCATE_THRESHOLD_M.
        rel_head_raw = heading.apply(positions[2] - head_origin)
        scaled_head = self.hand_scale * rel_head_raw
        clamped_head = np.clip(scaled_head, _HEAD_DELTA_MIN, _HEAD_DELTA_MAX)
        overflow_robot = (scaled_head - clamped_head) / self.hand_scale
        if np.any(overflow_robot != 0.0):
            head_origin = head_origin + heading.inv().apply(overflow_robot)
            if (
                self._anchor_home is not None
                and float(np.linalg.norm(head_origin - self._anchor_home)) >= _RELOCATE_THRESHOLD_M
            ):
                self._recentering = True
        if self._recentering and now is not None and self._last_target_now is not None:
            dt = max(0.0, min(0.25, now - self._last_target_now))
            if dt > 0.0:
                blend = 1.0 - math.exp(-dt / _RECENTER_TAU_S)
                head_origin = head_origin + blend * (positions[2] - head_origin)
            if float(np.linalg.norm(positions[2] - head_origin)) <= _RECENTER_DONE_M:
                self._anchor_home = head_origin.copy()
                self._recentering = False
        self._calibration = (head_origin, robot_entry, heading, basis_inv, calibrated_at)
        if now is not None:
            self._last_target_now = now

        # Canonical 1:1 wrist orientation in robot pelvis frame via similarity
        # transform (heading * R_grip * basis^-1): controller held upright pointing
        # forward maps to robot wrist identity (+X forward, +Y left, +Z up).
        hand_rotations = heading * rotations * basis_inv

        rel_hands = heading.apply(positions[:2] - head_origin)
        wrist_origin = robot_head_0 + np.array([0.0, 0.0, self.hand_z_offset], dtype=np.float64)
        wrist_positions = wrist_origin + self.hand_scale * rel_hands
        # Project each physical wrist target into the policy's virtual landmark
        # frame (e.g. SONIC's +0.18 m forward offset along wrist +X).
        if np.any(self.wrist_offsets != 0.0):
            wrist_positions = wrist_positions + np.vstack(
                [hand_rotations[i].apply(self.wrist_offsets[i]) for i in range(2)]
            )
        hand_targets = np.clip(wrist_positions, _HAND_MIN, _HAND_MAX)

        rel_head = heading.apply(positions[2] - head_origin)
        head_delta = np.clip(self.hand_scale * rel_head, _HEAD_DELTA_MIN, _HEAD_DELTA_MAX)
        target_positions = np.vstack([hand_targets, (robot_head_0 + head_delta)[None, :]])

        # Match torso lean orientation to head_delta over the 0.35 m neck chain
        # so leaning forward/sideways engages waist pitch/roll without fighting
        # an upright torso quaternion constraint.
        torso_entry = Rotation.from_quat(robot_entry[2, 3:])
        if abs(head_delta[0]) > 1e-6 or abs(head_delta[1]) > 1e-6:
            torso_pitch = math.atan2(float(head_delta[0]), _NECK_LINK_LENGTH_M)
            torso_roll = math.atan2(float(-head_delta[1]), _NECK_LINK_LENGTH_M)
            torso_rot = Rotation.from_euler("xy", [torso_roll, torso_pitch]) * torso_entry
        else:
            torso_rot = torso_entry
        target_orientations = Rotation.concatenate([hand_rotations, torso_rot])

        if now is None or self.entry_ramp_seconds <= 0.0:
            alpha = 1.0
        else:
            alpha = _smoothstep((now - calibrated_at) / self.entry_ramp_seconds)

        if alpha < 1.0:
            entry_positions = robot_entry[:, :3]
            entry_orientations = Rotation.from_quat(robot_entry[:, 3:])
            out_positions = (1.0 - alpha) * entry_positions + alpha * target_positions
            out_orientations = _slerp_rotations(entry_orientations, target_orientations, alpha)
        else:
            out_positions = target_positions
            out_orientations = target_orientations

        self._last_positions = out_positions.copy()
        self._last_orientations = out_orientations
        return (
            out_positions.astype(np.float32).reshape(9),
            out_orientations.as_quat(scalar_first=True).astype(np.float32).reshape(12),
        )

    def begin_exit(self, now: float) -> bool:
        """Start a smooth return from the last commanded 3-point target back to entry FK."""
        if (
            self._calibration is None
            or self._last_positions is None
            or self._last_orientations is None
            or self.exit_ramp_seconds <= 0.0
        ):
            self._exit_start = None
            return False
        self._exit_start = (self._last_positions.copy(), self._last_orientations, now)
        return True

    def exit_targets(
        self, now: float
    ) -> tuple[NDArray[np.float32], NDArray[np.float32], bool]:
        """Step the smooth exit ramp back toward entry FK; returns (pos, orn, done)."""
        if self._calibration is None or self._exit_start is None:
            raise ValueError("Three-point exit ramp is not active")
        _, robot_entry, _, _, _ = self._calibration
        start_pos, start_orn, started_at = self._exit_start
        phase = (now - started_at) / self.exit_ramp_seconds
        alpha = _smoothstep(phase)
        goal_pos = robot_entry[:, :3]
        goal_orn = Rotation.from_quat(robot_entry[:, 3:])
        out_positions = (1.0 - alpha) * start_pos + alpha * goal_pos
        out_orientations = _slerp_rotations(start_orn, goal_orn, alpha)
        self._last_positions = out_positions.copy()
        self._last_orientations = out_orientations
        done = phase >= 1.0
        if done:
            self._exit_start = None
        return (
            out_positions.astype(np.float32).reshape(9),
            out_orientations.as_quat(scalar_first=True).astype(np.float32).reshape(12),
            done,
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
