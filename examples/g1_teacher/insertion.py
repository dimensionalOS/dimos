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

"""A placement reference that clears the pumps and descends toward a pocket in the moving tote."""

from __future__ import annotations

from dataclasses import dataclass, replace

from delivery_motion import PIVOT, POCKETS, Array, Follower, Reach, Segment, View, ease
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.body_reference import BodyTarget


@dataclass(frozen=True)
class Insertion:
    """Reference parameters in the tote frame. Time is measured in 50 Hz control ticks."""

    open_height_m: float
    pitch_deg: float
    offset_m: float = 0.0
    hover_m: float = 0.242
    descent_ticks: int = 105
    smooth_ticks: float = 19.0
    gain: float = 0.40
    vertical: float = 0.36


class Lower(Follower):
    """Keep the original pickup. Smooth the pivot and wrist, then track the in-hand base.

    The tote is crowded enough for a later foot to touch a pump during
    insertion. Vary the approach angle about the grasp pivot independently of
    the target for the base. Hold the final correction through finger opening.
    """

    def __init__(
        self,
        segment: Segment,
        targets: list[BodyTarget | None],
        style: Reach,
        shape: Insertion,
    ) -> None:
        super().__init__(segment, targets, style)
        self.shape = shape
        e = segment.ticks
        self.begin = e["move"] + 65
        self.hold = e["release"] - 15
        self.end = e["retract"]
        ticks = np.arange(self.begin, self.end)
        blend = (ease((ticks - self.begin) / 96) * ease((self.end - ticks) / 114))[:, None]
        down = ease((ticks - e["set"]) / shape.descent_ticks)

        pocket = POCKETS[segment.index].copy()
        pocket[0] += shape.offset_m
        pocket[2] = shape.open_height_m
        aim = np.repeat(pocket[None], len(ticks), 0)
        aim[:, 2] += (1 - down) * (shape.hover_m - pocket[2])
        local = self.placed[self.begin - segment.start : self.end - segment.start]
        local += blend * (aim - local)

        active = slice(self.begin - self.first, self.end - self.first)

        def smooth(values: Array) -> None:
            curve = gaussian_filter1d(values, shape.smooth_ticks, axis=0, mode="nearest")
            values[active] += blend * (curve[active] - values[active])

        wrist = Rotation.from_quat(self.rotations, scalar_first=True)
        grip = self.positions + wrist.apply(PIVOT)
        q = wrist.as_quat(scalar_first=True)
        q = np.where(q[:, :1] < 0, -q, q)
        smooth(grip)
        smooth(q)
        change = Rotation.from_euler("y", shape.pitch_deg * blend, degrees=True)
        q[active] = (change * Rotation.from_quat(q[active], scalar_first=True)).as_quat(
            scalar_first=True
        )
        adjusted = Rotation.from_quat(q, scalar_first=True)
        self.positions = grip - adjusted.apply(PIVOT)
        self.rotations = adjusted.as_quat(scalar_first=True)
        self.style = replace(style, insertion=shape.vertical)

    def _correct(self, i: int, view: View) -> None:
        if i < self.begin or i >= self.end:
            super()._correct(i, view)
        elif i < self.hold:
            h = self.segment.hand
            assert h is not None
            desired = view.tote_rotation @ self.placed[i - self.segment.start]
            error = desired - view.bottle_from_tote
            self.aim[h] = self.correction[h] + self.shape.gain * error * np.array(
                [1.0, 1.0, self.shape.vertical]
            )
            np.clip(self.aim, -0.09, 0.09, out=self.aim)
