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

"""Learned Dex1 pickup shared by stepped and streaming execution."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, KeypointPoses, SparseReference
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Head, Tensor, observe, pinch
from dimos.robot.unitree.g1.visual_motion import MotionObservation, MotionUpdate, VisualMotion
from dimos.robot.unitree.g1.wrist_policy import WristPolicy


@dataclass(frozen=True)
class PickupRequest:
    """Measured hand and body state plus the uncorrected pickup reference."""

    execution_id: str
    progress: float
    aperture: float
    shaft: float
    effort: float
    is_closing: bool
    actual: KeypointPoses
    reference: SparseReference
    surface: float
    placing: bool = False
    hand: int = 0
    wrist_led: bool = False
    pocket_xy_m: tuple[float, float] | None = None
    motion: MotionObservation | None = None


@dataclass(frozen=True)
class PickupResponse:
    """One camera decision. XY is a correction in metres in world axes."""

    execution_id: str
    decision: int
    xy: tuple[float, float]
    rate: float
    opening: float
    motion: MotionUpdate | None = None


@dataclass
class PickupCommand:
    xy: Float = field(default_factory=lambda: np.zeros(2))
    offset: Float = field(default_factory=lambda: np.zeros(3))
    rate: float = 1.0
    opening: float = 1.0

    def apply(self, response: PickupResponse) -> None:
        self.xy[:] = response.xy
        self.rate = response.rate
        self.opening = response.opening

    def smooth(self) -> None:
        """Advance the wrist correction once per control tick, including during lift."""
        self.offset[:2] += (self.xy - self.offset[:2]) / 5.0

    def delay(self, elapsed: float, dt: float) -> float:
        """Shift the trajectory clock without rewinding past the pregrasp."""
        return min(elapsed, dt * (1.0 - self.rate))


class PickupPolicy:
    """Head-depth grasp control with optional wrist RGB alignment during reach and insertion."""

    def __init__(
        self,
        path: Path,
        origin_m: tuple[float, ...],
        rotation_xyzw: tuple[float, ...],
        intrinsics: tuple[float, float, float, float],
        *,
        wrist_onnx: Path | None = None,
        motion_onnx: Path | None = None,
    ) -> None:
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.model = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.eye = WristPolicy(wrist_onnx, options) if wrist_onnx is not None else None
        self.motion = VisualMotion(motion_onnx, options) if motion_onnx is not None else None
        self.wrist_decisions = 0
        self.place_decisions = 0
        self.head = Head(
            np.asarray(origin_m), Rotation.from_quat(rotation_xyzw), np.asarray(intrinsics)
        )
        self.frame: tuple[float, Tensor] | None = None
        self.last: Tensor | None = None
        self.execution_id: str | None = None
        self.reset(1.0)

    def depth(self, z: Tensor, ts: float) -> None:
        self.frame = ts, z

    def wrist(self, rgb: NDArray[np.uint8], ts: float, hand: int = 0) -> None:
        assert self.eye is not None
        self.eye.observe(rgb, ts, hand)

    def reset(self, opening: float) -> None:
        self.last = None
        self.command = PickupCommand(opening=opening)
        self.stamp = -float("inf")
        self.wrist_stamp = -float("inf")
        self.narrowest = float("inf")
        self.decisions = 0

    def infer(self, request: PickupRequest) -> PickupResponse | None:
        """Combine the established grip servo and the continuous wrist student."""
        query = request.motion
        if query is None:
            return self._grasp(request)
        assert self.motion is not None and self.eye is not None
        response = self._grasp(request) if query.phase in ("lower", "close", "set") else None
        if request.hand not in self.eye.frames:
            return response
        stamp, rgb = self.eye.frames[request.hand]
        motion = self.motion.infer(query, stamp, rgb)
        if motion is None:
            return response
        if response is not None:
            return replace(response, motion=motion)
        # An exposure can update motion without changing the last grasp command.
        return PickupResponse(
            request.execution_id,
            0,
            tuple(self.command.xy),
            self.command.rate,
            self.command.opening,
            motion,
        )

    def _grasp(self, request: PickupRequest) -> PickupResponse | None:
        """Sample the latest depth on the trained 5 Hz observation clock."""
        if request.execution_id != self.execution_id:
            self.reset(request.aperture)
            self.execution_id = request.execution_id
        if request.placing:
            return self._insert(request)
        if self.frame is None:
            return None
        ts, z = self.frame
        if self.decisions and round((ts - self.stamp) * CONTROL_RATE) < STRIDE:
            return None
        if (
            self.eye is not None
            and not request.is_closing
            and (
                request.hand not in self.eye.frames
                or self.eye.frames[request.hand][0] <= self.wrist_stamp
            )
        ):
            return None
        patch, h = observe(
            self.head,
            z,
            request.actual.positions,
            request.actual.orientations,
            request.reference.positions[0],
            request.reference.orientations[0],
            request.surface,
            self.command.xy,
            hand=request.hand,
        )
        shaft = request.shaft
        if request.is_closing:
            # Reopening after an empty close is not evidence of a grasp.
            self.narrowest = min(self.narrowest, shaft)
            shaft = self.narrowest
        state = np.array(
            [[request.progress, request.aperture, shaft, request.effort, request.is_closing]],
            dtype="f",
        )
        history = np.stack([h if self.last is None else self.last, h])
        value = self.model.run(
            ["command"], dict(depth=patch[None], history=history[None], grasp=state)
        )[0][0]
        self.stamp = ts
        self.decisions += 1
        self.last = h
        x, y = value[:2] * 0.01
        rate, opening = float(value[2]), float(value[3])
        if request.wrist_led:
            # The depth model was trained on the near row. At full reach
            # follow the planned descent and let the eye in hand steer it.
            rate = 1.0
            if request.is_closing:
                x, y = self.command.xy
            else:
                opening = request.aperture
        if self.eye is not None and not request.is_closing:
            self.wrist_stamp = self.eye.frames[request.hand][0]
            attitude = Rotation.from_quat(
                request.actual.orientations[4 + request.hand], scalar_first=True
            )
            delta = self.eye.displacement(attitude, request.hand)
            self.wrist_decisions += 1
            # As the pump obscures the head view, center laterally between
            # the fingers. The pinch reaches the near face before closure.
            blend = request.progress**2
            error = np.array([0.06, 0.22]) * (delta - [0.012, 0.0])
            if request.wrist_led:
                # Decay the previous correction as the pinch converges.
                x, y = 0.87 * self.command.xy + blend * error
            else:
                x, y = (1 - blend) * np.array([x, y]) + blend * (self.command.xy + error)
        response = PickupResponse(
            request.execution_id,
            self.decisions,
            (float(x), float(y)),
            rate,
            opening,
        )
        self.command.apply(response)
        return response

    def _insert(self, request: PickupRequest) -> PickupResponse | None:
        """Compensate for where the object settled in the fingers during transport."""
        if self.eye is None or request.hand not in self.eye.frames:
            return None
        ts = self.eye.frames[request.hand][0]
        if np.isfinite(self.wrist_stamp) and round((ts - self.wrist_stamp) * CONTROL_RATE) < STRIDE:
            return None
        self.wrist_stamp = ts
        turn = Rotation.from_quat(request.actual.orientations[4 + request.hand], scalar_first=True)
        displacement = self.eye.displacement(turn, request.hand)
        # The reference assumes a chamber 20 mm forward along the closed
        # hand. Move opposite to any excess offset, preserving the release.
        if request.pocket_xy_m is None:
            xy = (np.array([0.020, 0.0]) - displacement) * np.array([0.35, 0.65])
        else:
            # Measure the bottle in the same frame as the observed pocket.
            # Wrist yaw errors alone can shift the pads by centimetres.
            grip = pinch(request.actual.positions[4 + request.hand], turn)
            error = np.asarray(request.pocket_xy_m) - grip[:2] - displacement
            xy = 0.66 * self.command.xy + np.array([0.24, 0.33]) * error
            self.command.xy[:] = xy
        self.decisions += 1
        self.place_decisions += 1
        return PickupResponse(
            request.execution_id,
            self.decisions,
            (float(xy[0]), float(xy[1])),
            1.0,
            request.aperture,
        )
