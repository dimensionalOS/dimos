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
    # A lidar 1 m over the floor (z = 0) rolls 6 degrees over a 100 ms sweep, its pose sampled every 5 ms.
    stamp_ns = 1_000_000_000
    times_ns = stamp_ns + np.arange(0, 105_000_000, 5_000_000, dtype=np.int64)
    rolls = np.radians(6.0) * (times_ns - stamp_ns) / 100e6
    quats = Rotation.from_euler("x", rolls[:, None]).as_quat()
    positions = np.tile([0.0, 0.0, 1.0], (len(times_ns), 1))
    # Rays fan out ahead and down, each fired at its own time and cast from the pose held then.
    count = 2000
    offsets_ns = np.linspace(0, 99_000_000, count).astype(np.uint32)
    azimuth = np.linspace(-1.0, 1.0, count)
    rays = np.stack([np.cos(azimuth), np.sin(azimuth), np.full(count, -0.4)], axis=1)
    held = np.searchsorted(times_ns, stamp_ns + offsets_ns.astype(np.int64), side="right") - 1
    rotation = Rotation.from_quat(quats[held])
    world_rays = rotation.apply(rays)
    hits = positions[held] + world_rays * (-positions[held, 2:3] / world_rays[:, 2:3])
    points = rotation.inv().apply(hits - positions[held]).astype(np.float32)

    def floor_z(cloud: np.ndarray) -> np.ndarray:
        return Rotation.from_quat(quats[0]).apply(cloud)[:, 2] + positions[0, 2]

    # Placed with the sweep start's pose alone, the late points sit well off the floor ...
    assert np.abs(floor_z(points)).max() > 0.1
    # ... and deskewed into that pose, every point lands on it.
    flat = deskew(points, offsets_ns, stamp_ns, times_ns, positions, quats)
    np.testing.assert_allclose(floor_z(flat), 0.0, atol=1e-4)
