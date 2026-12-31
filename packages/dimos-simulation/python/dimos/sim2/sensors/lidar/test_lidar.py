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
from pydantic import ValidationError
import pytest

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.conftest import STEP_NS
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules import lidar as lidar_module
from dimos.sim2.sensors.lidar.modules.lidar import LidarModuleConfig, SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuRaySceneRaycaster
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.state import (
    body_ids,
    body_names,
    body_rows,
    joint_ids,
    joint_rows,
    world_state,
)

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


@pytest.fixture
def lidar(world, mujoco_usd):
    module = SimLidarModule(
        scene=world,
        usd=world,
        sensor=LidarConfig("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"),
        raycaster=MujocoRaycaster,
        sim_step_ns=STEP_NS,
    )
    module.build()
    module.open_sensor(world)
    yield module
    module.close_sensor()
    module.dispose()


class _UncompilableGpu(GpuRaySceneRaycaster):
    """A GPU raycaster on a machine whose GPU cannot compile its shaders."""

    def __init__(self) -> None:
        """No GPU scene to make: load() fails first."""

    def load(self, *_scene: object, **_kwargs: object) -> None:
        raise RuntimeError("shader compilation failed")

    def close(self) -> None:
        """Nothing was loaded."""


def test_auto_lidar_falls_back_to_mujoco_when_the_gpu_fails_and_embree_is_missing(
    world, mujoco_usd, mocker
):
    mocker.patch.object(lidar_module, "ray_scene_native", side_effect=ImportError("no Embree"))
    module = SimLidarModule(
        scene=world,
        usd=world,
        sensor=LidarConfig("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"),
        raycaster=_UncompilableGpu,
        lidar_backend="auto",
        sim_step_ns=STEP_NS,
    )
    try:
        module.build()
        module.open_sensor(world)
        assert isinstance(module.raycaster, MujocoRaycaster)
    finally:
        module.close_sensor()
        module.dispose()


def test_site_only_frame_is_rejected_at_open(lidar):
    sweep = LidarSweep(LidarConfig("site_only"), lambda _: None)
    with pytest.raises(ValueError, match="site_only.*rigid body"):
        sweep.open(lidar.raycaster, STEP_NS)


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
    # A restarted simulator's time starts over.
    assert lidar.measure(poses(0)) is None
    assert lidar.statistics()["gaps"] >= 2


def shifted(sample: WorldState, frame: str, dx: float) -> WorldState:
    """``sample`` with the body ``frame`` moved ``dx`` along x."""
    rows = body_rows(sample)
    rows[body_names(sample).index(frame), 0] += dx
    joints, properties = joint_rows(sample), sample.cbor_observations
    return world_state(sample, body_ids(sample), rows, joint_ids(sample), joints, properties)


def test_raw_scan_retains_motion_while_world_hits_use_each_firing_pose(poses, lidar):
    for tick in range(51):
        frame = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"
        sample = shifted(poses(tick * 2_000_000), frame, tick * 0.002)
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


@pytest.mark.parametrize("settings", [{}, {"sensor": None}, {"sensor": {"scan_hz": 10}}])
def test_implicit_lidar_model_validates_sensor_before_describing_it(settings):
    with pytest.raises(ValidationError):
        LidarModuleConfig.model_validate(settings)
