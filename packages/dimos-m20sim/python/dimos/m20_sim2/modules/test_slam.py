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

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.m20_sim2.modules.slam import deskew


def test_a_sweep_cast_while_the_lidar_tilts_lands_flat_on_flat_ground_once_deskewed() -> None:
    # A lidar 1 m over the floor (z = 0) rolls 6 degrees over a 100 ms sweep, its pose sampled every 5 ms of a sim at half real time.
    stamp_ns = 1_000_000_000
    sim_times_ns = np.arange(0, 105_000_000, 5_000_000, dtype=np.int64)
    times_ns = stamp_ns + 2 * sim_times_ns
    rolls = np.radians(6.0) * sim_times_ns / 100e6
    quats = Rotation.from_euler("x", rolls[:, None]).as_quat()
    positions = np.tile([0.0, 0.0, 1.0], (len(times_ns), 1))
    # Rays fan out ahead and down, each fired at its own time and cast, as LidarSweep casts, from the pose held at its 20 ms step's start.
    motion_period_ns = 20_000_000
    count = 2000
    fired_sim_ns = np.linspace(0, 99_000_000, count).astype(np.int64)
    offsets_ns = (2 * fired_sim_ns).astype(np.uint32)
    azimuth = np.linspace(-1.0, 1.0, count)
    rays = np.stack([np.cos(azimuth), np.sin(azimuth), np.full(count, -0.4)], axis=1)
    held = (
        np.searchsorted(
            sim_times_ns, fired_sim_ns // motion_period_ns * motion_period_ns, side="right"
        )
        - 1
    )
    rotation = Rotation.from_quat(quats[held])
    world_rays = rotation.apply(rays)
    hits = positions[held] + world_rays * (-positions[held, 2:3] / world_rays[:, 2:3])
    points = rotation.inv().apply(hits - positions[held]).astype(np.float32)

    def floor_z(cloud: np.ndarray) -> np.ndarray:
        return Rotation.from_quat(quats[0]).apply(cloud)[:, 2] + positions[0, 2]

    def deskewed(period_ns: int) -> np.ndarray:
        return deskew(
            points, offsets_ns, stamp_ns, times_ns, sim_times_ns, positions, quats, period_ns
        )

    # Placed with the sweep start's pose alone, the late points sit well off the floor ...
    assert np.abs(floor_z(points)).max() > 0.1
    # ... as they do deskewed with the pose at each point's own firing time instead of its step's ...
    assert np.abs(floor_z(deskewed(1))).max() > 0.01
    # ... and deskewed with the poses the sweep was cast from, every point lands on it.
    np.testing.assert_allclose(floor_z(deskewed(motion_period_ns)), 0.0, atol=1e-4)
