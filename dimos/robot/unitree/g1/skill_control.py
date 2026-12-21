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

"""Clean 10 Hz continuous skill-policy control seam over frozen SONIC + Dex1.

Policies emit pelvis-relative wrist/grip targets, continuous Dex1 openings in
[0, 1], torso pitch/yaw, and optional base twist. This module interpolates
single actions or multi-step action chunks smoothly at 50 Hz directly into
``BodyTarget`` without conflicting tracking overrides, clipped jaw offsets,
or arbitrary task-specific abort thresholds (DEC-220, DEC-224).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any, Literal, Protocol, runtime_checkable

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.carry import ACTION_STRIDE, GRIP_PIVOT_M
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, FloatArray, finite

SkillVerb = Literal["pick", "place", "carry", "reset"]


def _normalize_quats(quats: NDArray[Any]) -> FloatArray:
    arr = finite(quats, (2, 4), "wrist_quat")
    norms = np.linalg.norm(arr, axis=-1, keepdims=True)
    if np.any(norms < 1e-6):
        raise ValueError("wrist_quat contains a near-zero quaternion")
    return np.asarray(arr / norms, dtype=np.float64)


def _slerp_wxyz(a: FloatArray, b: FloatArray, alpha: float) -> FloatArray:
    """Shortest-arc SLERP between two unit WXYZ quaternions."""
    q0 = a / np.linalg.norm(a)
    q1 = b / np.linalg.norm(b)
    if float(np.dot(q0, q1)) < 0.0:
        q1 = -q1
    r0 = Rotation.from_quat(q0, scalar_first=True)
    r1 = Rotation.from_quat(q1, scalar_first=True)
    delta = (r1 * r0.inv()).as_rotvec()
    out = (Rotation.from_rotvec(alpha * delta) * r0).as_quat(scalar_first=True)
    return np.asarray(out, dtype=np.float64)


def _step_quat_limited(current: FloatArray, target: FloatArray, max_angle_rad: float) -> FloatArray:
    """Move ``current`` toward ``target`` by at most ``max_angle_rad`` (WXYZ)."""
    q0 = current / np.linalg.norm(current)
    q1 = target / np.linalg.norm(target)
    if float(np.dot(q0, q1)) < 0.0:
        q1 = -q1
    r0 = Rotation.from_quat(q0, scalar_first=True)
    r1 = Rotation.from_quat(q1, scalar_first=True)
    rotvec = (r1 * r0.inv()).as_rotvec()
    angle = float(np.linalg.norm(rotvec))
    if angle <= max_angle_rad or angle < 1e-12:
        return np.asarray(q1, dtype=np.float64)
    out = (Rotation.from_rotvec(rotvec * (max_angle_rad / angle)) * r0).as_quat(scalar_first=True)
    return np.asarray(out, dtype=np.float64)


def wrist_to_grip(
    wrists: NDArray[Any], wrist_quat: NDArray[Any], *, pivot_m: float = GRIP_PIVOT_M
) -> FloatArray:
    """Map pelvis-frame wrist link origins ``(2, 3)`` to Dex1 pad midpoints ``(2, 3)``."""
    pos = finite(wrists, (2, 3), "wrists")
    rot = Rotation.from_quat(_normalize_quats(wrist_quat), scalar_first=True)
    return np.asarray(pos + rot.apply([pivot_m, 0.0, 0.0]), dtype=np.float64)


def grip_to_wrist(
    grips: NDArray[Any], wrist_quat: NDArray[Any], *, pivot_m: float = GRIP_PIVOT_M
) -> FloatArray:
    """Map pelvis-frame Dex1 pad midpoints ``(2, 3)`` to wrist link origins ``(2, 3)``."""
    pos = finite(grips, (2, 3), "grips")
    rot = Rotation.from_quat(_normalize_quats(wrist_quat), scalar_first=True)
    return np.asarray(pos - rot.apply([pivot_m, 0.0, 0.0]), dtype=np.float64)


@dataclass(frozen=True)
class SkillGoal:
    """Task-agnostic goal passed to a skill policy on start."""

    verb: SkillVerb
    target_id: str
    hand: int | None = None
    target_pos_pelvis: FloatArray | None = None
    target_quat_pelvis: FloatArray | None = None
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class SkillProprioception:
    """Deployable proprioceptive state derived strictly from BodyState and Dex1 motors."""

    ts: float
    encoder_q: FloatArray
    wrists: FloatArray
    wrist_quat: FloatArray
    grips: FloatArray
    openings: tuple[float, float]
    finger_shaft_rad: tuple[float, float]
    finger_effort: tuple[float, float]
    torso_pitch: float
    pelvis_quat_wxyz: FloatArray | None = None
    pelvis_pos: FloatArray | None = None


@dataclass(frozen=True)
class SkillSensorPacket:
    """Deployable camera observations with explicit acquisition timestamps."""

    head_rgb: NDArray[np.uint8] | None = None
    head_depth: NDArray[np.float32] | None = None
    head_ts: float | None = None
    head_intrinsics: tuple[float, float, float, float] | None = None
    left_wrist_rgb: NDArray[np.uint8] | None = None
    left_wrist_ts: float | None = None
    right_wrist_rgb: NDArray[np.uint8] | None = None
    right_wrist_ts: float | None = None


@dataclass(frozen=True)
class SkillAction:
    """One 10 Hz continuous skill command in pelvis coordinates over frozen SONIC + Dex1."""

    wrists: FloatArray
    wrist_quat: FloatArray
    openings: tuple[float, float]
    pitch: float = 0.0
    yaw: float | None = None
    drive: FloatArray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    height: float | None = None
    gravity: bool = True
    continuity_m_per_rad: float = 0.15
    done: bool = False

    def __post_init__(self) -> None:
        object.__setattr__(self, "wrists", finite(self.wrists, (2, 3), "wrists"))
        object.__setattr__(self, "wrist_quat", _normalize_quats(self.wrist_quat))
        object.__setattr__(self, "drive", finite(self.drive, (3,), "drive"))
        left, right = self.openings
        if not (np.isfinite(left) and np.isfinite(right)):
            raise ValueError("openings must be finite")
        object.__setattr__(
            self,
            "openings",
            (float(np.clip(left, 0.0, 1.0)), float(np.clip(right, 0.0, 1.0))),
        )
        if not np.isfinite(self.pitch):
            raise ValueError("pitch must be finite")
        if self.yaw is not None and not np.isfinite(self.yaw):
            raise ValueError("yaw must be finite")

    @classmethod
    def from_grips(
        cls,
        grips: NDArray[Any],
        wrist_quat: NDArray[Any],
        openings: tuple[float, float],
        *,
        pitch: float = 0.0,
        yaw: float | None = None,
        drive: NDArray[Any] | None = None,
        height: float | None = None,
        gravity: bool = True,
        continuity_m_per_rad: float = 0.15,
        done: bool = False,
        pivot_m: float = GRIP_PIVOT_M,
    ) -> SkillAction:
        """Construct a command directly from left/right Dex1 pad midpoint poses."""
        quats = _normalize_quats(wrist_quat)
        return cls(
            wrists=grip_to_wrist(grips, quats, pivot_m=pivot_m),
            wrist_quat=quats,
            openings=openings,
            pitch=pitch,
            yaw=yaw,
            drive=np.zeros(3, dtype=np.float64)
            if drive is None
            else np.asarray(drive, dtype=float),
            height=height,
            gravity=gravity,
            continuity_m_per_rad=continuity_m_per_rad,
            done=done,
        )


@runtime_checkable
class SkillPolicy(Protocol):
    """Common interface for privileged teachers, visuomotor students, and RL policies."""

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None: ...

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction | Sequence[SkillAction]: ...


def observe_proprioception(
    kinematics: KeypointKinematics,
    body_state: BodyState,
    hands: tuple[JointState | None, JointState | None] = (None, None),
    *,
    pelvis_quat_wxyz: FloatArray | None = None,
    pelvis_pos: FloatArray | None = None,
) -> SkillProprioception:
    """Build deployable proprioception strictly from ``BodyState`` and Dex1 motor states."""
    local = kinematics.local(body_state.encoder_q)
    wrists = local.positions[4:6].copy()
    wrist_quat = local.orientations[4:6].copy()
    grips = wrist_to_grip(wrists, wrist_quat)
    shafts = tuple(
        float(h.position[0]) if h is not None and h.position else float("nan") for h in hands
    )
    efforts = tuple(
        float(h.effort[0]) if h is not None and h.effort else float("nan") for h in hands
    )
    quat = pelvis_quat_wxyz
    pos = pelvis_pos
    if body_state.odom is not None:
        if quat is None:
            o = body_state.odom.orientation
            quat = np.array([o.w, o.x, o.y, o.z], dtype=np.float64)
        if pos is None:
            p = body_state.odom.position
            pos = np.array([p.x, p.y, p.z], dtype=np.float64)
    return SkillProprioception(
        ts=body_state.ts,
        encoder_q=body_state.encoder_q.copy(),
        wrists=wrists,
        wrist_quat=wrist_quat,
        grips=grips,
        openings=body_state.openings,
        finger_shaft_rad=(shafts[0], shafts[1]),
        finger_effort=(efforts[0], efforts[1]),
        torso_pitch=float(body_state.encoder_q[14]),
        pelvis_quat_wxyz=None if quat is None else np.asarray(quat, dtype=np.float64),
        pelvis_pos=None if pos is None else np.asarray(pos, dtype=np.float64),
    )


@dataclass(frozen=True)
class ExecutorLimits:
    """Physical per-second rate limits for smooth 50 Hz interpolation into SONIC IK."""

    max_wrist_speed_mps: float = 0.55
    max_wrist_omega_radps: float = 2.8
    max_pitch_rate_radps: float = 0.9
    max_opening_rate_per_s: float = 4.0
    max_drive_xy_mps: float = 0.6
    max_drive_yaw_radps: float = 0.8
    drive_xy_deadband_mps: float = 0.058
    drive_xy_release_mps: float = 0.045
    drive_yaw_deadband_radps: float = 0.050
    drive_yaw_release_radps: float = 0.032


class SkillChunkExecutor:
    """Execute 10 Hz single actions or multi-step action chunks smoothly at 50 Hz.

    Outputs ``BodyTarget`` directly to ``SonicDex1Task`` with zero conflicting
    tracking overrides, no clipped jaw offsets, and immediate operator-override
    respect via ``BodyState.generation``.
    """

    def __init__(
        self,
        *,
        stride: int = ACTION_STRIDE,
        control_rate_hz: float = CONTROL_RATE,
        limits: ExecutorLimits = ExecutorLimits(),
    ) -> None:
        if stride < 1:
            raise ValueError("stride must be >= 1")
        self.stride = stride
        self.dt = 1.0 / control_rate_hz
        self.limits = limits
        self.execution_id: str | None = None
        self.generation: int = -1
        self.active: bool = False
        self.done: bool = False
        self.cancelled_reason: str | None = None
        self.tick_count: int = 0
        self.decision_count: int = 0
        self._queue: deque[SkillAction] = deque()
        self._segment_start: SkillAction | None = None
        self._segment_goal: SkillAction | None = None
        self._substep: int = 0
        self._current_wrists: FloatArray = np.zeros((2, 3), dtype=np.float64)
        self._current_quat: FloatArray = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (2, 1))
        self._current_openings: tuple[float, float] = (1.0, 1.0)
        self._current_pitch: float = 0.0
        self._current_drive: FloatArray = np.zeros(3, dtype=np.float64)

    def start(self, execution_id: str, body_state: BodyState, proprio: SkillProprioception) -> None:
        """Initialize smoothly at the robot's currently measured wrist and jaw state."""
        if body_state.blocking_reason is not None:
            raise ValueError(body_state.blocking_reason)
        self.execution_id = execution_id
        self.generation = body_state.generation
        self.active = True
        self.done = False
        self.cancelled_reason = None
        self.tick_count = 0
        self.decision_count = 0
        self._queue.clear()
        self._current_wrists = proprio.wrists.copy()
        self._current_quat = _normalize_quats(proprio.wrist_quat)
        self._current_openings = (
            float(np.clip(proprio.openings[0], 0.0, 1.0)),
            float(np.clip(proprio.openings[1], 0.0, 1.0)),
        )
        self._current_pitch = float(proprio.torso_pitch)
        self._current_drive = np.zeros(3, dtype=np.float64)
        initial = SkillAction(
            wrists=self._current_wrists.copy(),
            wrist_quat=self._current_quat.copy(),
            openings=self._current_openings,
            pitch=self._current_pitch,
        )
        self._segment_start = initial
        self._segment_goal = initial
        self._substep = self.stride

    def cancel(self, reason: str = "Skill cancelled") -> BodyTarget | None:
        """Release active motion cleanly without issuing a speculative jump."""
        if not self.active or self.execution_id is None:
            self.active = False
            self.cancelled_reason = reason
            return None
        self.active = False
        self.cancelled_reason = reason
        self._queue.clear()
        return BodyTarget(
            generation=self.generation,
            execution_id=self.execution_id,
            drive=np.zeros(3, dtype=np.float64),
            height=None,
            wrists=None,
            wrist_quat=None,
            pitch=self._current_pitch,
            yaw=None,
            continuity_m_per_rad=0.15,
            openings=self._current_openings,
            gravity=True,
            running=False,
            cancelled_reason=reason,
        )

    def enqueue(self, output: SkillAction | Sequence[SkillAction]) -> None:
        """Append a precomputed policy action or chunk to the 10 Hz execution queue."""
        self._enqueue(output)
        self.decision_count += 1

    def _enqueue(self, output: SkillAction | Sequence[SkillAction]) -> None:
        if isinstance(output, SkillAction):
            self._queue.append(output)
        else:
            if not output:
                raise ValueError("Policy returned an empty action chunk")
            self._queue.extend(output)

    def _advance_command(self, target: SkillAction, alpha: float) -> None:
        assert self._segment_start is not None
        lim = self.limits
        dt = self.dt

        # Interpolate along the 10 Hz segment, then apply physical rate limits only.
        raw_wrists = self._segment_start.wrists + alpha * (
            target.wrists - self._segment_start.wrists
        )
        max_dp = lim.max_wrist_speed_mps * dt
        for side in (0, 1):
            dp = raw_wrists[side] - self._current_wrists[side]
            dist = float(np.linalg.norm(dp))
            if dist > max_dp and dist > 1e-12:
                dp = dp * (max_dp / dist)
            self._current_wrists[side] = self._current_wrists[side] + dp

        max_da = lim.max_wrist_omega_radps * dt
        for side in (0, 1):
            desired_q = _slerp_wxyz(
                self._segment_start.wrist_quat[side], target.wrist_quat[side], alpha
            )
            self._current_quat[side] = _step_quat_limited(
                self._current_quat[side], desired_q, max_da
            )

        max_do = lim.max_opening_rate_per_s * dt
        next_openings = []
        for side in (0, 1):
            raw_o = self._segment_start.openings[side] + alpha * (
                target.openings[side] - self._segment_start.openings[side]
            )
            delta_o = float(np.clip(raw_o - self._current_openings[side], -max_do, max_do))
            next_openings.append(float(np.clip(self._current_openings[side] + delta_o, 0.0, 1.0)))
        self._current_openings = (next_openings[0], next_openings[1])

        raw_pitch = self._segment_start.pitch + alpha * (target.pitch - self._segment_start.pitch)
        max_dpitch = lim.max_pitch_rate_radps * dt
        self._current_pitch += float(
            np.clip(raw_pitch - self._current_pitch, -max_dpitch, max_dpitch)
        )

        # Apply hysteresis deadband to 10 Hz drive goals (held steady across the 5 substeps)
        # so small policy wobbles near SONIC's 0.05 m/s walk / 0 rad/s turn cutoffs never
        # trigger rapid stop<->walk replan storms inside motion_stream.
        if self._substep == 1:
            vx = float(np.clip(target.drive[0], -lim.max_drive_xy_mps, lim.max_drive_xy_mps))
            vy = float(np.clip(target.drive[1], -lim.max_drive_xy_mps, lim.max_drive_xy_mps))
            wz = float(np.clip(target.drive[2], -lim.max_drive_yaw_radps, lim.max_drive_yaw_radps))
            prev_xy_moving = float(np.hypot(self._current_drive[0], self._current_drive[1])) > 0.0
            xy_speed = float(np.hypot(vx, vy))
            xy_thresh = lim.drive_xy_release_mps if prev_xy_moving else lim.drive_xy_deadband_mps
            if xy_speed < xy_thresh:
                vx = 0.0
                vy = 0.0
            prev_yaw_moving = abs(float(self._current_drive[2])) > 0.0
            yaw_thresh = (
                lim.drive_yaw_release_radps if prev_yaw_moving else lim.drive_yaw_deadband_radps
            )
            if abs(wz) < yaw_thresh:
                wz = 0.0
            self._current_drive = np.array([vx, vy, wz], dtype=np.float64)

    def ticks_until_query(self, body_state: BodyState) -> int | None:
        """Return 50 Hz ticks remaining until ``step()`` will invoke ``policy.act()``, or None."""
        if (
            not self.active
            or self.execution_id is None
            or body_state.generation != self.generation
            or body_state.blocking_reason is not None
        ):
            return None
        if (self._segment_goal is not None and self._segment_goal.done) or any(
            a.done for a in self._queue
        ):
            return None
        return self.stride * len(self._queue) + max(0, self.stride - self._substep)

    def needs_policy_query(self, body_state: BodyState) -> bool:
        """Return True if the next ``step(body_state, ...)`` call will invoke ``policy.act``."""
        return self.ticks_until_query(body_state) == 0

    def step(
        self,
        body_state: BodyState,
        proprio: SkillProprioception,
        policy: SkillPolicy,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> BodyTarget | None:
        """Advance one 50 Hz control tick, querying ``policy`` whenever the chunk queue needs a step."""
        if not self.active or self.execution_id is None:
            return None
        if body_state.generation != self.generation:
            self.active = False
            self.cancelled_reason = body_state.cancelled_reason or "Preempted by operator"
            self._queue.clear()
            return None
        if body_state.blocking_reason is not None:
            self.active = False
            self.cancelled_reason = body_state.blocking_reason
            self._queue.clear()
            return None

        if self._substep >= self.stride:
            if not self._queue:
                self._enqueue(policy.act(proprio, sensors=sensors, privileged=privileged))
                self.decision_count += 1
            next_goal = self._queue.popleft()
            self._segment_start = SkillAction(
                wrists=self._current_wrists.copy(),
                wrist_quat=self._current_quat.copy(),
                openings=self._current_openings,
                pitch=self._current_pitch,
                drive=self._current_drive.copy(),
            )
            self._segment_goal = next_goal
            self._substep = 0

        assert self._segment_goal is not None
        self._substep += 1
        alpha = self._substep / self.stride
        self._advance_command(self._segment_goal, alpha)
        self.tick_count += 1

        finished = self._segment_goal.done and self._substep >= self.stride and not self._queue
        if finished:
            self.done = True
            self.active = False

        return BodyTarget(
            generation=self.generation,
            execution_id=self.execution_id,
            drive=self._current_drive.copy(),
            height=self._segment_goal.height,
            wrists=self._current_wrists.copy(),
            wrist_quat=self._current_quat.copy(),
            pitch=self._current_pitch,
            yaw=self._segment_goal.yaw,
            continuity_m_per_rad=self._segment_goal.continuity_m_per_rad,
            openings=self._current_openings,
            gravity=self._segment_goal.gravity,
            running=not finished,
        )
