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

"""Body-tracking reference ownership, called under the SONIC control lock."""

from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.control.sonic.sonic_pipeline import POLICY_DT, SonicPipeline
from dimos.control.sonic.webxr.retargeting import PoseStreamGapError, WebXRSonicPoseStream
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.three_point import THREE_POINT_TIMEOUT, ThreePointReference

TRACKING_TIMEOUT = 1.0
TRANSITION_SECONDS = 1.0
# SONIC mode-1 virtual hand landmarks sit 18 cm forward of wrist_yaw_link
# (matching upstream GatherVR3PointPosition VR_3POINT_OFFSETS). Projecting
# operator hand targets by this rotated offset puts the physical G1 wrist
# where the operator's hand is instead of 18 cm short behind the chest.
SONIC_VR_WRIST_OFFSETS: tuple[tuple[float, float, float], tuple[float, float, float]] = (
    (0.18, -0.025, 0.0),
    (0.18, 0.025, 0.0),
)
SONIC_HAND_SCALE = 0.80
# Compensate for human eye-to-shoulder drop (~24 cm) vs G1 neck-to-shoulder (~10 cm).
SONIC_HAND_Z_OFFSET = 0.06


class WebXRReference:
    """A+X selects full-body; left stick click selects SONIC three-point tracking."""

    def __init__(self) -> None:
        self.stream = WebXRSonicPoseStream()
        self.three_point = ThreePointReference(
            hand_scale=SONIC_HAND_SCALE,
            wrist_offsets=SONIC_VR_WRIST_OFFSETS,
            hand_z_offset=SONIC_HAND_Z_OFFSET,
        )
        self.reset()

    def reset(self) -> None:
        self.stream.reset()
        self.three_point.reset()
        self.mode = "planner"
        self.reason: str | None = None
        self._frame_id: str | None = None
        self._body_at: float | None = None
        self._buttons_at: float | None = None
        self._refill_started_at: float | None = None
        self._toggle_ready = False
        self._toggle = False
        self._stick_ready = False
        self._three_toggle = False
        self._exit = False
        self._applied_generation = -1

    @property
    def owns_reference(self) -> bool:
        return self.mode != "planner" or self._toggle or self._three_toggle

    @property
    def needs_three_point_calibration(self) -> bool:
        return self._three_toggle and self.mode in ("planner", "three_point_returning")

    def body(self, snapshot: BodyTrackingSnapshot, now: float) -> None:
        if self._frame_id is not None and snapshot.frame_id != self._frame_id:
            self._lose_tracking("WebXR reference space changed")
        self._frame_id = snapshot.frame_id
        try:
            self.stream.push(snapshot)
        except PoseStreamGapError as exc:
            if exc.gap_seconds > TRACKING_TIMEOUT or (
                self._body_at is not None and now - self._body_at > TRACKING_TIMEOUT
            ):
                self._lose_tracking(str(exc))
                return
            # push() has already primed a new window. Keep the last valid
            # reference during a bounded refill, never interpolate over the gap.
            self._applied_generation = -1
            if self.mode in ("pose", "entering"):
                if self._refill_started_at is None:
                    self._refill_started_at = now
                self.reason = "Refilling WebXR pose window"
        except ValueError as exc:
            self._lose_tracking(str(exc))
            return
        self._body_at = now

    def buttons(self, buttons: Buttons, now: float, *, enabled: bool) -> None:
        self._buttons_at = now
        if not buttons.left_thumbstick:
            self._stick_ready = True
        elif self._stick_ready:
            self._stick_ready = False
            if enabled and not any(
                (
                    buttons.left_primary,
                    buttons.right_primary,
                    buttons.left_secondary,
                    buttons.right_secondary,
                )
            ):
                self._three_toggle = True
        if not any(
            (
                buttons.left_primary,
                buttons.right_primary,
                buttons.left_secondary,
                buttons.right_secondary,
            )
        ):
            self._toggle_ready = True
        elif buttons.left_primary and buttons.right_primary and self._toggle_ready:
            self._toggle_ready = False
            self._toggle = enabled and not (buttons.left_secondary or buttons.right_secondary)

    def stop(self, reason: str = "Operator stopped pose tracking") -> None:
        self._exit = True
        self._toggle = False
        self._three_toggle = False
        self._stick_ready = False
        self._toggle_ready = False
        self._refill_started_at = None
        self.reason = reason

    def _lose_tracking(self, reason: str) -> None:
        # Missing optional body data must not interrupt controller-only tracking.
        if self.mode in ("pose", "entering", "returning") or self._toggle:
            self.stop(reason)
        elif self.mode != "three_point":
            self.reason = reason
        self.stream.reset()
        self._body_at = None

    def tick(
        self,
        policy: SonicPipeline,
        command: NDArray[np.float32],
        now: float,
        robot_points: NDArray[np.float64] | None = None,
    ) -> NDArray[np.float32]:
        fresh = all(
            t is not None and 0 <= now - t <= TRACKING_TIMEOUT
            for t in (self._body_at, self._buttons_at)
        )
        if self.mode in ("pose", "entering") and not fresh:
            self._lose_tracking("WebXR body or controller input timed out")
        if self._refill_started_at is not None and now - self._refill_started_at > TRACKING_TIMEOUT:
            self._lose_tracking("WebXR pose window refill timed out")
        controllers_fresh = (
            self._buttons_at is not None and 0 <= now - self._buttons_at <= THREE_POINT_TIMEOUT
        )
        if self.mode == "three_point" and (
            not controllers_fresh or not self.three_point.fresh(now)
        ):
            self.stop(self.three_point.reason or "Controller buttons timed out")
        if self._three_toggle:
            self._three_toggle = False
            if self.mode == "three_point":
                self.stop("Operator stopped three-point tracking")
            elif self.mode in ("planner", "three_point_returning"):
                try:
                    if not controllers_fresh or robot_points is None:
                        raise ValueError("Need fresh controllers and robot feedback")
                    self.three_point.calibrate(robot_points, now)
                except ValueError as exc:
                    self.reason = str(exc)
                else:
                    self.mode = "three_point"
                    self.reason = None
                    self._exit = False
            else:
                self.reason = "Use A+X to leave full-body mode before selecting three-point"
        if self._toggle:
            self._toggle = False
            if self.mode in ("planner", "three_point"):
                if fresh and self.stream.ready:
                    policy.clear_vr_3point()
                    policy.set_pose_window(self.stream.fields())
                    policy.begin_pose_transition(TRANSITION_SECONDS)
                    self._applied_generation = self.stream.generation
                    self.mode = "entering"
                    self._exit = False
                    self.reason = None
                else:
                    self.reason = "Need a fresh complete body window and controllers"
            else:
                self.stop()
        if self._exit:
            self._exit = False
            if self.mode == "three_point":
                if self.three_point.begin_exit(now):
                    self.mode = "three_point_returning"
                else:
                    policy.clear_vr_3point()
                    self.mode = "planner"
                return np.zeros(3, dtype=np.float32)
            elif self.mode in ("pose", "entering"):
                policy.return_to_planner(TRANSITION_SECONDS)
                self.mode = "returning"
        if self.mode == "three_point":
            positions, orientations = self.three_point.targets(now)
            policy.set_vr_3point(positions, orientations, t_now=now)
        elif self.mode == "three_point_returning":
            positions, orientations, done = self.three_point.exit_targets(now)
            if done:
                policy.clear_vr_3point()
                self.mode = "planner"
            else:
                policy.set_vr_3point(positions, orientations, t_now=now)
            return np.zeros(3, dtype=np.float32)
        elif self.mode in ("pose", "entering"):
            if self.stream.generation != self._applied_generation and self.stream.ready:
                policy.set_pose_window(self.stream.fields())
                self._applied_generation = self.stream.generation
                self._refill_started_at = None
                self.reason = None
            if not policy.reference_transition_active:
                self.mode = "pose"
            policy.apply_heading_increment(float(command[2]) * POLICY_DT)
        elif self.mode == "returning" and not policy.reference_transition_active:
            self.mode = "planner"
            self.stream.reset()
            self._toggle_ready = False
            return np.zeros(3, dtype=np.float32)
        return command if self.mode in ("planner", "three_point") else np.zeros(3, dtype=np.float32)

    def status(self, now: float) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "reason": self.reason,
            "buffered_frames": self.stream.buffered_frames,
            "body_age_ms": None if self._body_at is None else (now - self._body_at) * 1000,
            "refilling": self._refill_started_at is not None,
            "three_point": self.three_point.status(now),
        }
