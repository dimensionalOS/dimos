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

"""Learned left Dex1 pickup in the stepped and operator SONIC simulations."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing import PackingProgram
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Head, Tensor, observe


@dataclass
class PickupCommand:
    xy: Float = field(default_factory=lambda: np.zeros(2))
    offset: Float = field(default_factory=lambda: np.zeros(3))
    rate: float = 1.0
    opening: float = 1.0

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
        self.command = PickupCommand()
        self.stamp = -float("inf")
        self.narrowest = float("inf")
        self.decisions = 0

    def depth(self, z: Tensor, ts: float) -> None:
        self.frame = ts, z

    def reset(self, opening: float) -> None:
        self.last = None
        self.command = PickupCommand(opening=opening)
        self.stamp = -float("inf")
        self.narrowest = float("inf")
        self.decisions = 0

    def step(
        self,
        program: PackingProgram,
        now: float,
        actual: KeypointPoses,
        reference: SparseReference,
        progress: float,
    ) -> None:
        cmd = self.command
        if program.phase in ("lower", "close") and self.frame is not None:
            ts, z = self.frame
            if not self.decisions or round((ts - self.stamp) * CONTROL_RATE) >= STRIDE:
                patch, h = observe(
                    self.head,
                    z,
                    actual.positions,
                    actual.orientations,
                    reference.positions[0],
                    reference.orientations[0],
                    program.feedback.site.source.height,
                    cmd.xy,
                )
                hand = program.feedback._fresh_hands(now)[program.hand]
                # Once the jaws have passed each other without gripping, a
                # reopening cannot be evidence of a newly held bottle.
                shaft = float(hand.position[0])
                if program.phase == "close":
                    self.narrowest = min(self.narrowest, shaft)
                    shaft = self.narrowest
                state = np.array(
                    [
                        [
                            progress,
                            program._pickup_opening,
                            shaft,
                            hand.effort[0],
                            float(program.phase == "close"),
                        ]
                    ],
                    dtype="f",
                )
                hist = np.stack([h if self.last is None else self.last, h])
                value = self.model.run(
                    ["command"], dict(depth=patch[None], history=hist[None], grasp=state)
                )[0][0]
                cmd.xy[:] = value[:2] * 0.01
                cmd.rate = float(value[2])
                cmd.opening = float(value[3])
                self.stamp = ts
                self.decisions += 1
                self.last = h
        cmd.offset[:2] += (cmd.xy - cmd.offset[:2]) / 5.0
