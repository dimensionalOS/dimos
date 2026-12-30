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
import pytest

from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.state import BODY_WIDTH, body_names, hashed_id

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


@pytest.fixture
def lidar(world):
    module = SimLidarModule(
        scene=world,
        usd=world,
        sensor=LidarConfig("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"),
        raycaster=MujocoRaycaster,
    )
    module.open_sensor(world)
    yield module
    module.close_sensor()
    module.dispose()


def test_site_only_frame_is_rejected_at_open(lidar):
    sweep = LidarSweep(LidarConfig("site_only"), lambda _: None)
    with pytest.raises(ValueError, match="site_only.*rigid body"):
        sweep.open(lidar.raycaster)


def test_scan_uses_timed_geometry_history_and_rejects_gap(poses, lidar):
    scans = []
    for tick in range(51):
        sample = lidar.measure(poses(tick * 2_000_000))
        if sample is not None:
            scans.append(sample)
    assert len(scans) == 1
    cloud, world_cloud = scans[0]
    assert cloud.ts == 0
    assert len(cloud) > 30
    assert cloud.frame_id == "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"
    assert world_cloud.frame_id == "world"
    assert len(world_cloud) == len(cloud)
    assert np.ptp(cloud.offset_times_u32()) > 80_000_000
    assert lidar.measure(poses(300_000_000)) is None
    restarted = poses(0)
    restarted.header.clock_id = hashed_id("restarted")
    assert lidar.measure(restarted) is None
    assert lidar.statistics()["gaps"] >= 2


def test_raw_scan_retains_motion_while_world_hits_use_each_firing_pose(poses, lidar):
    for tick in range(51):
        sample = poses(tick * 2_000_000)
        index = body_names(sample).index(
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"
        )
        sample.body_values[index * BODY_WIDTH] += tick * 0.002
        scan = lidar.measure(sample)
    assert scan is not None
    raw, world = scan
    origins = world.points_f32() - raw.points_f32()
    assert np.ptp(origins[:, 0]) > 0.06
    np.testing.assert_allclose(origins[:, 2], 0.20, atol=1e-5)
    decoded = type(raw).lcm_decode(raw.lcm_encode())
    np.testing.assert_array_equal(decoded.offset_times_u32(), raw.offset_times_u32())
    np.testing.assert_array_equal(decoded.lines_u8(), raw.lines_u8())
    assert (
        decoded.frame_id == "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"
    )
