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

"""Planar, hand-relative changes to the existing SONIC pickup reference."""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.packing import WristCorrection, WristFeedback


class Reach(WristCorrection):
    """Feed a survey-aligned displacement to the ordinary measured wrist servo."""

    def __init__(self, hand: int) -> None:
        super().__init__()
        self.hand = hand
        self.request = np.zeros(3)
        self.offset = np.zeros(3)
        self.pelvis = Rotation.identity()

    def continue_from(self, correction: WristCorrection) -> None:
        """Keep the live translation and rotation filters when the reach starts after a step."""
        self.translation = correction.translation
        self.rotation = correction.rotation

    def apply(
        self,
        config: WristFeedback,
        measured: KeypointPoses,
        positions: FloatArray,
        orientations: FloatArray,
    ) -> tuple[FloatArray, FloatArray]:
        self.offset += (self.request - self.offset) / 5
        targets = positions.copy()
        targets[self.hand] += self.pelvis.inv().apply(self.offset)
        return super().apply(config, measured, targets, orientations)
