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

import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.deeprobotics.m20.sim2.modules.slam import deskew
from dimos.sim2.constants import NS_PER_SECOND

# The index of the sweep start's pose in tilting_sweep's history.
START = 2


def tilting_sweep(stamp_ns: int, first_fired_ns: int = 0):
    """A lidar 1 m over the floor (z = 0) rolls 6 degrees, speeding up, over a 100 ms sweep from ``stamp_ns`` whose first ray fires ``first_fired_ns`` of sim time in, its pose sampled every 5 ms of a sim at half real time, its rays cast as LidarSweep casts them."""
    # the history reaches 10 ms back before the sweep, as a running sim's does
    sim_times_ns = np.arange(-10_000_000, 105_000_000, 5_000_000, dtype=np.int64)
    times_ns = stamp_ns + 2 * sim_times_ns
    # speeding up, so a pose one sample off does not cancel out
    rolls = np.radians(6.0) * (sim_times_ns / 100e6) ** 2
    quats = Rotation.from_euler("x", rolls[:, None]).as_quat()
    positions = np.tile([0.0, 0.0, 1.0], (len(times_ns), 1))
    # Rays fan out ahead and down, each fired at its own time and cast, as LidarSweep casts, from the latest pose at its 20 ms step's first firing.
    motion_period_ns = 20_000_000
    count = 2000
    fired_sim_ns = np.linspace(first_fired_ns, 99_000_000, count).astype(np.int64)
    offsets_ns = (2 * fired_sim_ns).astype(np.uint32)
    azimuth = np.linspace(-1.0, 1.0, count)
    rays = np.stack([np.cos(azimuth), np.sin(azimuth), np.full(count, -0.4)], axis=1)
    _, first_in_step, step = np.unique(
        fired_sim_ns // motion_period_ns, return_index=True, return_inverse=True
    )
    held = np.searchsorted(sim_times_ns, fired_sim_ns[first_in_step][step], side="right") - 1
    rotation = Rotation.from_quat(quats[held])
    world_rays = rotation.apply(rays)
    hits = positions[held] + world_rays * (-positions[held, 2:3] / world_rays[:, 2:3])
    points = rotation.inv().apply(hits - positions[held]).astype(np.float32)
    return points, offsets_ns, times_ns, sim_times_ns, positions, quats, motion_period_ns


def test_a_sweep_cast_while_the_lidar_tilts_lands_flat_on_flat_ground_once_deskewed() -> None:
    stamp_ns = 1_000_000_000
    points, offsets_ns, times_ns, sim_times_ns, positions, quats, motion_period_ns = tilting_sweep(
        stamp_ns
    )

    def floor_z(cloud: np.ndarray) -> np.ndarray:
        return Rotation.from_quat(quats[START]).apply(cloud)[:, 2] + positions[START, 2]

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


def test_a_unix_time_stamp_sent_as_float_seconds_still_finds_the_cast_poses() -> None:
    # This Unix time comes back from float seconds 128 ns early: the bucket starts must still find their poses.
    cast_stamp_ns = 1_766_000_000_123_456_128
    points, offsets_ns, times_ns, sim_times_ns, positions, quats, motion_period_ns = tilting_sweep(
        cast_stamp_ns
    )
    stamp_s = cast_stamp_ns / 1e9
    stamp_ns = round(stamp_s * NS_PER_SECOND)
    # As SimSlam does: the float's spacing bounds how far the stamp can be off.
    slack_ns = math.ceil(np.spacing(stamp_s) * NS_PER_SECOND)
    assert stamp_ns != cast_stamp_ns
    deskewed = deskew(
        points,
        offsets_ns,
        stamp_ns,
        times_ns,
        sim_times_ns,
        positions,
        quats,
        motion_period_ns,
        slack_ns,
    )
    floor_z = Rotation.from_quat(quats[START]).apply(deskewed)[:, 2] + positions[START, 2]
    np.testing.assert_allclose(floor_z, 0.0, atol=1e-4)


def test_a_step_whose_first_ray_fires_after_a_pose_sample_is_deskewed_with_that_pose() -> None:
    # The first ray fires 7 ms in, after the 5 ms pose: the first step was cast from it, not from the sweep start's.
    stamp_ns = 1_000_000_000
    points, offsets_ns, times_ns, sim_times_ns, positions, quats, motion_period_ns = tilting_sweep(
        stamp_ns, first_fired_ns=7_000_000
    )
    deskewed = deskew(
        points, offsets_ns, stamp_ns, times_ns, sim_times_ns, positions, quats, motion_period_ns
    )
    floor_z = Rotation.from_quat(quats[START]).apply(deskewed)[:, 2] + positions[START, 2]
    np.testing.assert_allclose(floor_z, 0.0, atol=1e-4)
