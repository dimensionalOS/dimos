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

from functools import partial

import numpy as np
import pytest

from dimos.sim2.sensors.lidar.airy import AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.mid360 import Mid360Returns, Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderModule
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import GpuRaySceneRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster

LEFT = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"
RIGHT = LEFT.replace("left_mount", "right_mount")


@pytest.fixture
def calibration(tmp_path):
    path = tmp_path / "fourier.npz"
    np.savez(
        path,
        f1=0.0,
        f2=0.0,
        m1=0,
        m2=0,
        coefs=np.array([[[1.0, 0, 0]], [[0.0, 1, 0]], [[-1.0, 0, 0]], [[0.0, -1, 0]]]),
    )
    return path


def test_decimation_keeps_four_channels_and_absolute_firing_times(calibration):
    scan = Mid360Scan(calibration, downsample=10)
    first, offsets, lines = scan.rays(0, 100_000_000)
    second, next_offsets, next_lines = scan.rays(100_000_000, 100_000_000)
    assert len(first) == 2000
    np.testing.assert_array_equal(lines[:8], [0, 1, 2, 3, 0, 1, 2, 3])
    np.testing.assert_array_equal(
        offsets[:8], [0, 5000, 10000, 15000, 200000, 205000, 210000, 215000]
    )
    np.testing.assert_array_equal(first, second)
    np.testing.assert_array_equal(offsets, next_offsets)
    np.testing.assert_array_equal(lines, next_lines)


def test_return_model_drops_misses_and_grazing_rays_without_fabricating_hits():
    response = Mid360Returns(noise_floor_m=0, noise_per_m=0)
    measured = response.measure(
        np.array([2.0, 2.0, -1.0]), np.array([1.0, 0.0, 1.0]), np.random.default_rng(0)
    )
    np.testing.assert_array_equal(measured, [2.0, -1.0, -1.0])


@pytest.fixture
def patterns(calibration):
    return {"mid360": partial(Mid360Scan, calibration), "airy": partial(AiryScan, 3)}


@pytest.mark.self_hosted
@pytest.mark.parametrize(
    ("pattern", "backend", "caster"),
    [
        ("mid360", "auto", RaySceneRaycaster),
        ("airy", "auto", GpuRaySceneRaycaster),
        ("mid360", "gpu", GpuRaySceneRaycaster),
        ("airy", "embree", RaySceneRaycaster),
    ],
)
def test_scan_preference_only_applies_in_auto_mode(
    world, mujoco_usd, patterns, pattern, backend, caster, request
):
    lidar = SimLidarModule(
        scene=world,
        usd=world,
        sensor=LidarConfig(LEFT, pattern=patterns[pattern], publish_truth=False),
        lidar_backend=backend,
    )
    request.addfinalizer(lidar.dispose)
    request.addfinalizer(lidar.close_sensor)
    lidar.build()
    lidar.open_sensor(world)
    assert type(lidar.raycaster) is caster


@pytest.mark.self_hosted
@pytest.mark.parametrize(
    ("second", "caster"), [("mid360", RaySceneRaycaster), ("airy", GpuRaySceneRaycaster)]
)
def test_auto_shares_one_scene_across_scan_patterns(
    world, mujoco_usd, patterns, second, caster, request, mocker
):
    renderer = LidarRenderModule(lidars=("left", "right"), lidar_backend="auto")
    request.addfinalizer(renderer.dispose)
    request.addfinalizer(renderer.close_sensor)
    renderer.build()
    for frame, pattern in ((LEFT, "mid360"), (RIGHT, second)):
        sensor = LidarConfig(frame, pattern=patterns[pattern], publish_truth=False)
        renderer.add_lidar(sensor, mocker.Mock(), mocker.Mock(), frame)
    renderer.open_sensor(world)
    assert renderer.statistics()["scene_loads"] == 1
    assert type(renderer._sweeps[LEFT].raycaster) is caster
    assert renderer._sweeps[LEFT].raycaster is renderer._sweeps[RIGHT].raycaster
