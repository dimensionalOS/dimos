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

"""Learned left Dex1 pickup shared by stepped and streaming execution."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, KeypointPoses, SparseReference
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Head, Tensor, observe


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


@dataclass(frozen=True)
class PickupResponse:
    """One camera decision. XY is a correction in metres in world axes."""

    execution_id: str
    decision: int
    xy: tuple[float, float]
    rate: float
    opening: float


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
    """One ONNX graph. Each action consumes one metric camera frame and measured feedback."""

    def __init__(
        self,
        path: Path,
        origin_m: tuple[float, ...],
        rotation_xyzw: tuple[float, ...],
        intrinsics: tuple[float, float, float, float],
    ) -> None:
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.model = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.head = Head(
            np.asarray(origin_m), Rotation.from_quat(rotation_xyzw), np.asarray(intrinsics)
        )
        self.frame: tuple[float, Tensor] | None = None
        self.last: Tensor | None = None
        self.execution_id: str | None = None
        self.reset(1.0)

    def depth(self, z: Tensor, ts: float) -> None:
        self.frame = ts, z

    def reset(self, opening: float) -> None:
        self.last = None
        self.command = PickupCommand(opening=opening)
        self.stamp = -float("inf")
        self.narrowest = float("inf")
        self.decisions = 0

    def infer(self, request: PickupRequest) -> PickupResponse | None:
        """Sample the latest depth on the trained 5 Hz observation clock."""
        if request.execution_id != self.execution_id:
            self.reset(request.aperture)
            self.execution_id = request.execution_id
        if self.frame is None:
            return None
        ts, z = self.frame
        if self.decisions and round((ts - self.stamp) * CONTROL_RATE) < STRIDE:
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
        response = PickupResponse(
            request.execution_id,
            self.decisions,
            (float(x), float(y)),
            float(value[2]),
            float(value[3]),
        )
        self.command.apply(response)
        return response
