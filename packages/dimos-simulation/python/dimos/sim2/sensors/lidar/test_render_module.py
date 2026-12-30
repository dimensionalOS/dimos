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
from dataclasses import replace
from queue import Queue
import uuid

import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module_events import ModuleEvent
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.conftest import STEP_NS
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarDevice, SimLidarModule
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.state import (
    body_ids,
    body_names,
    body_rows,
    joint_ids,
    joint_rows,
    named_world_state,
    unix_time,
    world_state,
)

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


def lidar_frame(side):
    return f"world/world/{side}_mount/cartesian_pusher/base_link/carriage/tool/lidar"


class Recorder:
    """A transport that keeps what is published on it."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def shifted(sample: WorldState, frame: str, dx: float) -> WorldState:
    """``sample`` with the body ``frame`` moved ``dx`` along x."""
    rows = body_rows(sample)
    rows[body_names(sample).index(frame), 0] += dx
    joints, properties = joint_rows(sample), sample.cbor_observations
    return world_state(sample, body_ids(sample), rows, joint_ids(sample), joints, properties)


def moving(poses, tick):
    """A sample 2 ms a tick, both lidars sliding along x and noise on, as sim2's motion test moves one."""
    sample = poses(tick * 2_000_000)
    for side in ("left", "right"):
        sample = shifted(sample, lidar_frame(side), tick * 0.002)
    return sample


def sensor(side):
    return LidarConfig(lidar_frame(side), range_std=0.01, seed=7)


def assert_same_cloud(actual, expected):
    assert (actual.frame_id, actual.ts) == (expected.frame_id, expected.ts)
    np.testing.assert_array_equal(actual.points_f32(), expected.points_f32())
    np.testing.assert_array_equal(actual.offset_times_u32(), expected.offset_times_u32())


def test_one_renderer_casts_each_lidars_sweep_as_a_lidar_of_its_own_does(world, poses, request):
    singles = {
        side: SimLidarModule(
            scene=world,
            usd=world,
            sensor=sensor(side),
            raycaster=MujocoRaycaster,
            sim_step_ns=STEP_NS,
        )
        for side in ("left", "right")
    }
    render = LidarRenderModule(
        raycaster=MujocoRaycaster, lidars=("left", "right"), sim_step_ns=STEP_NS
    )
    outputs = {side: (Recorder(), Recorder()) for side in singles}
    for side, (lidar, pointcloud) in outputs.items():
        render.add_lidar(sensor(side), lidar, pointcloud, side)
    for module in (*singles.values(), render):
        module.build()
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
    # MuJoCo's rays are cast on the CPU, so no sweep is a GPU one.
    assert (render.statistics()["lidars"], render.statistics()["gpu_lidars"]) == (2, 0)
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
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left",), sim_step_ns=STEP_NS)
    lidar, pointcloud = Recorder(), Recorder()
    render.add_lidar(sensor("left"), lidar, pointcloud, "left")
    render.build()
    render.open_sensor(world)
    request.addfinalizer(render.dispose)
    request.addfinalizer(render.close_sensor)
    # The sweeps due at 100 and 200 ms come while observations are still queued.
    for tick in range(101):
        render.acquire(moving(poses, tick), latest=False)
    assert lidar.messages == []
    render.acquire(moving(poses, 101), latest=True)
    assert render.statistics()["dropped_sweeps"] == 1
    assert [message.ts for message in lidar.messages] == [pytest.approx(0.1)]


def test_queued_sweep_cannot_cross_a_world_reset(world, poses, request):
    render = LidarRenderModule(raycaster=MujocoRaycaster, lidars=("left",), sim_step_ns=STEP_NS)
    request.addfinalizer(render.dispose)
    lidar = Recorder()
    render.add_lidar(sensor("left"), lidar, Recorder(), "left")
    render.build()
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    for tick in range(51):
        render.acquire(moving(poses, tick), latest=False)
    # A reset simulator's time starts over.
    render.acquire(moving(poses, 0))
    assert not lidar.messages


def native_sweeps(world, poses, request, configs):
    """The first sweep of each of ``configs``, all cast on one native renderer."""
    render = LidarRenderModule(
        raycaster=RaySceneRaycaster,
        lidars=tuple(config.frame_id for config in configs),
        sim_step_ns=STEP_NS,
    )
    request.addfinalizer(render.dispose)
    clouds = {config.frame_id: Recorder() for config in configs}
    for config in configs:
        render.add_lidar(config, clouds[config.frame_id], Recorder(), config.frame_id)
    render.build()
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    for tick in range(51):
        render.acquire(moving(poses, tick))
    return {frame: recorder.messages[0] for frame, recorder in clouds.items()}


def test_native_renderer_hides_only_the_casting_lidars_housing(world, poses, request):
    carriage = "world/world/right_mount/cartesian_pusher/base_link/carriage"
    # Mounted on that carriage, so its housing is in this lidar's view.
    mounted = LidarConfig(lidar_frame("right"))
    shared = native_sweeps(world, poses, request, [LidarConfig(carriage), mounted])
    (alone,) = native_sweeps(world, poses, request, [mounted]).values()
    (blind,) = native_sweeps(
        world, poses, request, [replace(mounted, excluded_bodies=(carriage,))]
    ).values()
    assert_same_cloud(shared[mounted.frame_id], alone)
    assert len(blind.points_f32()) < len(alone.points_f32())


def test_lidars_leaving_out_different_bodies_get_a_scene_each(mujoco_usd, world, request):
    render = LidarRenderModule(
        raycaster=MujocoRaycaster, lidars=("left", "right", "camera"), sim_step_ns=STEP_NS
    )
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
    render.build()
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    assert render.statistics()["scene_loads"] == 2


def fake_device(mocker, name, config):
    """A lidar device's RPCs as the renderer reads them: its sensor and its output transports."""
    device = mocker.Mock(instance_name=name, rpcs=["lidar_config"])
    device.lidar_config.return_value = config
    device.get_stream_descriptors.return_value = [
        mocker.Mock(transport=mocker.Mock()) for _ in ("lidar", "pointcloud")
    ]
    for port, descriptor in zip(
        ("lidar", "pointcloud"), device.get_stream_descriptors.return_value, strict=True
    ):
        descriptor.name = port
    return device


def sent(device, port):
    """What the renderer published on ``device``'s ``port``."""
    (descriptor,) = (
        each for each in device.get_stream_descriptors.return_value if each.name == port
    )
    return [call.args[0] for call in descriptor.transport.build.return_value.publish.call_args_list]


def test_a_restarted_device_is_cast_with_its_new_sensor_on_its_new_outputs(
    world, poses, mocker, request
):
    render = LidarRenderModule(
        scene=world, raycaster=MujocoRaycaster, lidars=("left",), sim_step_ns=STEP_NS
    )
    request.addfinalizer(render.dispose)
    device = fake_device(mocker, "left", sensor("left"))
    mocker.patch.object(render, "watch_modules")
    mocker.patch.object(render, "_start_sensor")
    render._configure([device])
    render.build()
    render.open_sensor(world)
    request.addfinalizer(render.close_sensor)
    faster = replace(sensor("left"), scan_hz=20, publish_truth=False)
    restarted = fake_device(mocker, "left", faster)
    mocker.patch.object(render, "module_client", return_value=restarted)
    render._on_device_event(ModuleEvent("module_stopped", "left", "rpc/left", 0))
    render._on_device_event(ModuleEvent("module_started", "left", "rpc/left2", 1))
    # 50 ms of poses: a whole sweep at the restarted lidar's 20 Hz, half of one at the old 10 Hz.
    for tick in range(26):
        render.acquire(moving(poses, tick))
    assert len(sent(restarted, "lidar")) == 1
    assert sent(restarted, "pointcloud") == []
    assert sent(device, "lidar") == []
    device.get_stream_descriptors.return_value[
        0
    ].transport.build.return_value.stop.assert_called_once()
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
        LidarRenderModule.blueprint(
            raycaster=MujocoRaycaster, lidars=("left/left", "right/right"), sim_step_ns=STEP_NS
        ),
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
            lidars.get_instance(module.instance_name)
            for module in lidars.list_modules()
            if "attached_to" in module.rpc_names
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
            bodies = backend.read_bodies()
            observations.publish(
                named_world_state(
                    WorldState(
                        header=SampleHeader(
                            time_ns=1_000_000_000 + tick * 5_000_000,
                            sequence=(1_000_000_000 + tick * 5_000_000) // STEP_NS,
                        ),
                        timestamp=unix_time(3_000_000_000 + tick * 10_000_000),
                        model_revision=scene_revision(scene),
                    ),
                    list(backend.body_ids),
                    bodies,
                )
            )
        # Each lidar's first sweep arrives (pytest's own timeout ends a test that never gets one).
        clouds = {side: queue.get() for side, queue in messages.items()}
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
