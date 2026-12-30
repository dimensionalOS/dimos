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

"""One lidar renderer casting several lidars' sweeps on one scene: the same clouds as a lidar each, on each device's own streams."""

from contextlib import ExitStack
from queue import Queue
import uuid

import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.physics.interface import capture
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarDevice, SimLidarModule
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.state import entity_id, source_id

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


def lidar_frame(side):
    return f"world/world/{side}_mount/cartesian_pusher/base_link/carriage/tool/lidar"


class Recorder:
    """A transport that keeps what is published on it."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def moving(poses, tick):
    """A sample 2 ms a tick, both lidars sliding along x and noise on, as sim2's motion test moves one."""
    sample = poses(tick * 2_000_000, sequence=tick)
    bodies = {b.entity_id: b for b in sample.bodies}
    for side in ("left", "right"):
        bodies[entity_id(lidar_frame(side))].pose.position.x += tick * 0.002
    return sample


def sensor(side):
    return LidarConfig(lidar_frame(side), range_std=0.01, seed=7)


def assert_same_cloud(actual, expected):
    assert (actual.frame_id, actual.ts) == (expected.frame_id, expected.ts)
    np.testing.assert_array_equal(actual.points_f32(), expected.points_f32())
    np.testing.assert_array_equal(actual.offset_times_u32(), expected.offset_times_u32())


def test_one_renderer_casts_each_lidars_sweep_as_a_lidar_of_its_own_does(world, poses, request):
    singles = {
        side: SimLidarModule(scene=world, usd=world, sensor=sensor(side), raycaster=MujocoRaycaster)
        for side in ("left", "right")
    }
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left", "right"))
    outputs = {side: (Recorder(), Recorder()) for side in singles}
    for side, (lidar, pointcloud) in outputs.items():
        render.add_lidar(sensor(side), lidar, pointcloud, side)
    for module in (*singles.values(), render):
        module.open_sensor(world)
        request.addfinalizer(module.dispose)
        request.addfinalizer(module.close_sensor)
    expected = {side: [] for side in singles}
    # Two sweeps: 0-100 ms and 100-200 ms.
    for tick in range(101):
        sample = moving(poses, tick)
        for side, module in singles.items():
            clouds = module.measure(sample)
            if clouds is not None:
                expected[side].append(clouds)
        render.acquire(sample, latest=True)
    assert render.statistics()["scene_loads"] == 1
    assert render.statistics()["lidars"] == 2
    for side, (lidar, pointcloud) in outputs.items():
        assert len(expected[side]) == 2
        assert len(lidar.messages) == len(pointcloud.messages) == 2
        for (raw, world_cloud), got_raw, got_world in zip(
            expected[side], lidar.messages, pointcloud.messages, strict=True
        ):
            assert len(raw) > 30 and got_raw.frame_id == lidar_frame(side)
            assert_same_cloud(got_raw, raw)
            assert_same_cloud(got_world, world_cloud)
    # Each lidar's rays from its own pose: the two sweeps differ.
    left, right = (outputs[side][1].messages[0].points_f32() for side in ("left", "right"))
    assert left.shape != right.shape or not np.array_equal(left, right)


def test_a_sweep_due_behind_a_queue_waits_and_a_newer_one_replaces_it(world, poses, request):
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left",))
    lidar, pointcloud = Recorder(), Recorder()
    render.add_lidar(sensor("left"), lidar, pointcloud, "left")
    render.open_sensor(world)
    request.addfinalizer(render.dispose)
    request.addfinalizer(render.close_sensor)
    # The sweeps due at 100 and 200 ms come while observations are still queued.
    for tick in range(101):
        render.acquire(moving(poses, tick), latest=False)
    assert lidar.messages == []
    render.acquire(moving(poses, 101), latest=True)
    assert render.statistics()["dropped_sweeps"] == 1
    assert [m.ts for m in lidar.messages] == [pytest.approx(0.1)]


@pytest.mark.parametrize(
    ("next_tick", "producer", "sequence"),
    [(0, "sim/observations", 51), (51, "other-producer", 0)],
)
def test_queued_sweep_cannot_cross_a_world_reset_or_source_change(
    world, poses, request, next_tick, producer, sequence
):
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left",))
    request.addfinalizer(render.dispose)
    lidar = Recorder()
    render.add_lidar(sensor("left"), lidar, Recorder(), "left")
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    for tick in range(51):
        render.acquire(moving(poses, tick), latest=False)
    reset = moving(poses, next_tick)
    reset.header.source_id = source_id(producer)
    reset.header.sequence = sequence
    render.acquire(reset)
    assert not lidar.messages


def test_native_renderer_hides_only_the_casting_lidars_housing(mujoco_usd, world, request):
    render = LidarRenderModule(raycaster=RaySceneRaycaster, lidars=("left", "right"))
    request.addfinalizer(render.dispose)
    request.addfinalizer(render.close_sensor)
    body = "world/world/right_mount/cartesian_pusher/base_link/carriage"
    other = lidar_frame("left")
    for frame in (body, other):
        render.add_lidar(LidarConfig(frame), Recorder(), Recorder(), frame)
    render.open_sensor(world)
    assert not render._sweeps[body].raycaster.sees(body)
    assert render._sweeps[other].raycaster.sees(body)


def test_lidars_leaving_out_different_bodies_get_a_scene_each(mujoco_usd, world, request):
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left", "right", "camera"))
    request.addfinalizer(render.dispose)
    carriage = "world/world/right_mount/cartesian_pusher/base_link/carriage"
    camera = lidar_frame("left").replace("/lidar", "/camera")
    for config in (
        sensor("left"),
        sensor("right"),
        LidarConfig(camera, excluded_bodies=(carriage,)),
    ):
        render.add_lidar(config, Recorder(), Recorder(), config.frame_id)
    with pytest.raises(ValueError, match="duplicate lidar frame"):
        render.add_lidar(sensor("left"), Recorder(), Recorder(), "again")
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    assert render.statistics()["scene_loads"] == 2


class LidarScene(SimHardwareModule):
    mounts = Mounts(
        left=lidar_frame("left").rsplit("/", 1)[0], right=lidar_frame("right").rsplit("/", 1)[0]
    )


@pytest.fixture
def lidars(mujoco_usd, world, tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    devices = [
        SimLidarDevice.attach(
            getattr(LidarScene.mounts, side),
            instance_name=side,
            sensor=LidarConfig("lidar"),
        ).remappings(
            [
                (SimLidarDevice, "lidar", f"{side}/lidar"),
                (SimLidarDevice, "pointcloud", f"{side}/pointcloud"),
            ]
        )
        for side in ("left", "right")
    ]
    blueprint = autoconnect(
        LidarScene.blueprint(instance_name="scene", usd=world),
        *devices,
        LidarRenderModule.blueprint(raycaster=MujocoRaycaster, lidars=("left/left", "right/right")),
    ).global_config(
        viewer="none",
        transport="zenoh",
        n_workers=4,
        zenoh_domain="sim2-lidars-" + uuid.uuid4().hex,
    )
    blueprint = blueprint.solidify()
    deployed = ModuleCoordinator.build(
        blueprint, parsed_config=BlueprintConfigParser(blueprint).parse()
    )
    try:
        yield deployed
    finally:
        deployed.stop()


def test_two_mounted_lidars_publish_their_own_sweeps_in_their_own_frames(lidars):
    render = lidars.get_instance(LidarRenderModule)
    scene = compose_scene(
        [
            lidars.get_instance(d.instance_name)
            for d in lidars.list_modules()
            if "get_usd" in d.rpc_names
        ]
    )
    messages = {side: Queue() for side in ("left", "right")}
    with ExitStack() as cleanup:
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, 2_000_000)
        observations = lidars.transports[("observations", WorldState)]
        cleanup.callback(observations.stop)
        for side, queue in messages.items():
            transport = lidars.transports[(f"{side}/lidar", PointCloud2)]
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(queue.put))
        # A sweep's worth of poses, 5 ms apart from 1 s: the one at 1.1 s makes both lidars' first whole sweep due.
        for tick in range(21):
            observations.publish(
                capture(
                    backend,
                    SampleHeader(
                        source_id=source_id("lidar-test"),
                        time_ns=1_000_000_000 + tick * 5_000_000,
                        sequence=tick,
                    ),
                    scene_revision(scene),
                    acquired_at_wall_ns=3_000_000_000 + tick * 10_000_000,
                )
            )
        clouds = {side: queue.get(timeout=30) for side, queue in messages.items()}
    frames = {
        side: lidars.get_instance(f"{side}/{side}").lidar_config("LidarRenderModule").frame_id
        for side in clouds
    }
    assert frames["left"] != frames["right"]
    for side, cloud in clouds.items():
        assert cloud.frame_id == frames[side]
        assert cloud.ts == pytest.approx(3.0)
        assert len(cloud) > 30
        assert lidars.get_instance(f"{side}/{side}").statistics()["acquisitions"] == 1
    stats = render.statistics()
    assert (stats["scene_loads"], stats["lidars"], stats["error"]) == (1, 2, "")


def test_native_scene_excludes_the_mounted_lidar_frame(world, mocker, request):
    load = mocker.patch.object(RaySceneRaycaster, "load")
    lidar = SimLidarModule(
        instance_name="robot/top/lidar",
        sensor=LidarConfig("link", excluded_bodies=("robot/head",)),
        raycaster=RaySceneRaycaster,
    )
    request.addfinalizer(lidar.dispose)
    request.addfinalizer(lidar.close_sensor)
    lidar.open_sensor(world)
    load.assert_called_once_with(world, ("robot/head", "robot/top/lidar/link"))


def test_mounted_lidar_discovers_its_namespaced_renderer(mocker):
    device = SimLidarDevice(instance_name="robot/top/lidar", sensor=LidarConfig("lidar"))
    owner = mocker.Mock(instance_name="robot/LidarRenderModule", rpcs=["lidar_statistics"])
    try:
        device._bind_renderer(owner)
        assert device.lidar_config(owner.instance_name).frame_id.startswith("robot/top/")
        device.statistics()
        owner.lidar_statistics.assert_called_once()
        with pytest.raises(ValueError, match="belongs"):
            device.lidar_config("other/LidarRenderModule")
    finally:
        device.dispose()
