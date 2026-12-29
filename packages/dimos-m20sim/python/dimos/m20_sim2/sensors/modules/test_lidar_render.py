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

"""Both Airy twins' sweeps from one renderer on one scene: the clouds a renderer each casts, and one renderer in the M20's blueprint."""

from dataclasses import dataclass, replace
from functools import partial

import numpy as np
import pytest

from dimos.m20_sim2.blueprints.m20_sim2 import m20_twins
from dimos.m20_sim2.scenes.modules.aic_loop import AicLoop
from dimos.m20_sim2.sensors.modules.airy import AiryScan, M20AirySim, M20AirySimConfig
from dimos.m20_sim2.sensors.modules.lidar_render import (
    M20LidarRenderConfig,
    M20LidarRenderModule,
)
from dimos.m20_sim2.sensors.ray_scene import RaySceneRaycaster
from dimos.sim2.conftest import backend, mujoco_usd, poses, world  # noqa: F401
from dimos.sim2.state import BODY_WIDTH


def lidar_frame(side):
    return f"world/world/{side}_mount/cartesian_pusher/base_link/carriage/tool/lidar"


@dataclass(frozen=True)
class _DownwardAiry(AiryScan):
    """The Airy's pattern turned to look down, so the pushers' ground and boxes are in view."""

    def turn(self) -> np.ndarray:
        return super().turn() * [1.0, 1.0, -1.0]

    def rays(self, start_ns: int, duration_ns: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        directions, offsets, lines = super().rays(start_ns, duration_ns)
        return directions * [1.0, 1.0, -1.0], offsets, lines


def airy(side):
    """The Airy twin's sensor (its pattern turned down) on a pusher's lidar frame."""
    sensor = M20AirySimConfig.model_validate({}).sensor
    return replace(sensor, frame_id=lidar_frame(side), pattern=partial(_DownwardAiry, 3))


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@pytest.mark.self_hosted  # MuJoCo's native USD importer (and, for gpu, a GPU with ray queries).
@pytest.mark.parametrize("caster", ["embree", "gpu"])
def test_one_renderer_casts_both_airys_as_a_renderer_each_does(world, poses, request, caster):
    sides = ("left", "right")
    shared = M20LidarRenderModule(lidars=sides, lidar_backend=caster)
    alone = {side: M20LidarRenderModule(lidars=(side,), lidar_backend=caster) for side in sides}
    got = {side: Recorder() for side in sides}
    expected = {side: Recorder() for side in sides}
    for side in sides:
        shared.add_lidar(airy(side), got[side], Recorder(), side)
        alone[side].add_lidar(airy(side), expected[side], Recorder(), side)
    for module in (shared, *alone.values()):
        module.open_sensor(world)
        request.addfinalizer(module.dispose)
        request.addfinalizer(module.close_sensor)
    # Two sweeps, both lidars sliding along x, 2 ms a sample.
    for tick in range(101):
        sample = poses(tick * 2_000_000)
        for side in sides:
            index = sample.body_ids.index(lidar_frame(side))
            sample.body_values[index * BODY_WIDTH] += tick * 0.002
        for module in (shared, *alone.values()):
            module.acquire(sample, latest=True)
    assert shared.statistics()["scene_loads"] == 1
    for side in sides:
        assert len(got[side].messages) == len(expected[side].messages) == 2
        for mine, theirs in zip(got[side].messages, expected[side].messages, strict=True):
            assert (mine.frame_id, mine.ts) == (lidar_frame(side), theirs.ts)
            assert len(mine) > 1000
            assert (caster == "gpu") == all(
                sweep.gpu is not None for sweep in shared._sweeps.values()
            )
            np.testing.assert_array_equal(mine.points_f32(), theirs.points_f32())
            np.testing.assert_array_equal(mine.offset_times_u32(), theirs.offset_times_u32())
            np.testing.assert_array_equal(mine.lines_u8(), theirs.lines_u8())


def test_the_m20s_blueprint_has_one_renderer_for_both_airys():
    atoms = m20_twins(AicLoop.mounts.robot_open).solidify().active_blueprints
    airys = [a for a in atoms if a.module is M20AirySim]
    renderers = [a for a in atoms if a.module is M20LidarRenderModule]
    assert len(airys) == 2 and len(renderers) == 1
    assert set(renderers[0].kwargs["lidars"]) == {a.name for a in airys}
    # Each twin keeps its own lidar and IMU streams.
    declared = {name for cls in M20AirySim.__mro__ for name in getattr(cls, "__annotations__", {})}
    assert {"lidar", "imu"} <= declared


def test_auto_casts_on_the_gpu_where_one_has_ray_queries_else_on_embree(mocker):
    native = mocker.patch("dimos.m20_sim2.sensors.modules.lidar_render.gpu_ray_scene_native")
    gpu = mocker.patch("dimos.m20_sim2.sensors.modules.lidar_render.GpuRaySceneRaycaster")
    warning = mocker.patch("dimos.m20_sim2.sensors.modules.lidar_render.logger.warning")
    native.return_value.adapter.return_value = "a GPU (Vulkan)"
    assert M20LidarRenderConfig(lidars=("lidar",)).raycaster() is gpu.return_value
    native.return_value.adapter.side_effect = RuntimeError("no GPU adapter")
    assert type(M20LidarRenderConfig(lidars=("lidar",)).raycaster()) is RaySceneRaycaster
    warning.assert_called_once()
    assert "no GPU adapter" in warning.call_args.args[0]
