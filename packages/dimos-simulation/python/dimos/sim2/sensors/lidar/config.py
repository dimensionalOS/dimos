# Copyright 2026-2027 Dimensional Inc.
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

"""What a sim2 lidar is, independently of what casts it: its scan pattern, timing, ranges and returns."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class UniformScan:
    """A plain test pattern: rays evenly round a turn, cycling through a few elevations."""

    # Rays a sweep: more draws a denser cloud at more cost a cast.
    rays_per_scan: int = 720
    # The elevations (radians) the rays cycle through.
    elevations: tuple[float, ...] = (-0.65, -0.3, 0.0, 0.15)


@dataclass(frozen=True)
class LidarConfig:
    # A rigid body with a pose in WorldState. A TF-only site has no pose row.
    frame_id: str
    # Makes the scan pattern: UniformScan, airy.AiryScan or mid360.Mid360Scan.
    pattern: Callable[[], object] = UniformScan
    scan_hz: float = 10
    motion_hz: float = 200
    min_range: float = 0.05
    max_range: float = 40
    max_pose_gap_ns: int = 10_000_000
    # Gaussian range noise (m) of a lidar with no response.
    range_std: float = 0
    seed: int = 0
    # Makes the returns (a returns.LidarReturns): None keeps every hit out to max_range, noised by range_std.
    response: Callable[[], Any] | None = None
    # Optical exclusions refer to links in the shared model, never whole robots.
    excluded_bodies: tuple[str, ...] = ()
    publish_truth: bool = True
    # The frame of the world-registered truth cloud: rename it for a stack whose world frame is called otherwise (e.g. map).
    world_frame_id: str = "world"
