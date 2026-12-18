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

"""One observation path for offline learning and real camera packets in the pilot."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

SIDE = 64
CELL = 0.0025
STRIDE = 10
PITCH = np.deg2rad(33.0)
Float = NDArray[np.float64]
Tensor = NDArray[np.float32]


@dataclass(frozen=True)
class Head:
    """Registered optical frame in the torso and metric depth intrinsics."""

    origin: Float
    rotation: Rotation
    lens: Float

    def crop(
        self, depth: Tensor, chest: Float, turn: Rotation, center: Float, surface: float
    ) -> Tensor:
        """Rasterize the native depth returns around a measured pinch point in gravity axes."""
        xyz = chest + turn.apply(self.origin)
        attitude = (turn * self.rotation).as_matrix()
        # Project the six faces' extremal corners to limit unprojection work.
        fx, fy, cx, cy = self.lens
        half = SIDE * CELL / 2
        corners = np.array(
            [
                [center[0] + x, center[1] + y, surface + z]
                for x in (-half, half)
                for y in (-half, half)
                for z in (0.0, 0.205)
            ]
        )
        local = (corners - xyz) @ attitude
        uv = local[:, :2] / local[:, 2:] * [fx, fy] + [cx, cy]
        x0, y0 = np.clip(np.floor(uv.min(0)).astype(int), 0, depth.shape[::-1])
        x1, y1 = np.clip(np.ceil(uv.max(0)).astype(int) + 1, 0, depth.shape[::-1])
        v, u = np.mgrid[y0:y1, x0:x1]
        z = depth[y0:y1, x0:x1].ravel()
        xy1 = np.column_stack(((u.ravel() - cx) / fx, (v.ravel() - cy) / fy, np.ones_like(z)))
        cloud = (xy1 * z[:, None]) @ attitude.T + (xyz - [center[0], center[1], surface])
        ix, iy = np.floor(cloud[:, :2] / CELL + SIDE / 2).astype(int).T
        h = cloud[:, 2]
        keep = (
            (ix >= 0) & (ix < SIDE) & (iy >= 0) & (iy < SIDE) & (h > 0.005) & (h < 0.205) & (z > 0)
        )
        view = np.zeros((SIDE, SIDE), dtype=np.float32)
        np.maximum.at(view, (ix[keep], iy[keep]), h[keep] / 0.18)
        return view


def pinch(position: Float, rotation: Rotation) -> Float:
    return np.asarray(position + rotation.apply([0.154, 0, 0]), dtype=np.float64)


def observe(
    head: Head,
    depth: Tensor,
    positions: Float,
    wxyz: Float,
    reference: Float,
    reference_wxyz: Float,
    surface: float,
    previous: Float,
    *,
    hand: int = 0,
) -> tuple[Tensor, Tensor]:
    """The sensor policy gets a depth patch and a measured tracking history only."""
    turn = Rotation.from_quat(wxyz, scalar_first=True)
    wrist = 4 + hand
    mid = pinch(positions[wrist], turn[wrist])
    goal = pinch(reference[wrist], Rotation.from_quat(reference_wxyz[wrist], scalar_first=True))
    angles = turn[wrist].as_euler("xyz") - [0, PITCH, 0]
    state = np.r_[(goal - mid) * 100, angles * 10, (mid[2] - surface - 0.093) * 10, previous * 100]
    return head.crop(depth, positions[1], turn[1], mid, surface), state.astype(np.float32)
