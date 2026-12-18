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


"""Learned hand-relative alignment for the selected Dex1 camera."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.pickup_observation import Float


class WristPolicy:
    """Infer the horizontal chamber displacement from the measured pinch in metres."""

    def __init__(self, path: Path, options: ort.SessionOptions) -> None:
        self.model = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.frames: dict[int, tuple[float, NDArray[np.uint8]]] = {}

    def observe(self, rgb: NDArray[np.uint8], ts: float, hand: int) -> None:
        self.frames[hand] = (
            ts,
            np.asarray(cv2.resize(rgb, (80, 60), interpolation=cv2.INTER_AREA), dtype=np.uint8),
        )

    def displacement(self, turn: Rotation, hand: int) -> Float:
        roll, pitch, yaw = turn.as_euler("xyz")
        inputs = dict(
            rgb=self.frames[hand][1][None],
            attitude=np.array([[roll, pitch - np.deg2rad(33)]], dtype="f") * 10,
        )
        local = self.model.run(["offset_cm"], inputs)[0][0]
        return np.asarray(
            Rotation.from_euler("z", yaw).apply([*local, 0.0])[:2] * 0.01, dtype=np.float64
        )
