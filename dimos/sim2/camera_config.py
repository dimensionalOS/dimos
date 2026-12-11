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

"""Camera device parameters in optical coordinates: +X right, +Y down, +Z forward."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CameraConfig:
    frame_id: str
    hz: float = 15
    width: int = 320
    height: int = 240
    fx: float = 188.36
    fy: float = 188.36
    cx: float = 160
    cy: float = 120
    min_depth_m: float = 0.0
    max_depth_m: float = math.inf
    # What the camera has. A missing image is neither rendered nor published.
    color: bool = True
    depth: bool = True
    stamp_tolerance: float | None = None

    def __post_init__(self) -> None:
        if not 0 <= self.min_depth_m < self.max_depth_m:
            raise ValueError("invalid camera depth range")
        if not (self.color or self.depth):
            raise ValueError("a camera has color, depth or both")
        if min(self.width, self.height, self.fx, self.fy, self.hz) <= 0 or not all(
            map(math.isfinite, (self.fx, self.fy, self.cx, self.cy, self.hz))
        ):
            raise ValueError("invalid camera intrinsics/rate")
