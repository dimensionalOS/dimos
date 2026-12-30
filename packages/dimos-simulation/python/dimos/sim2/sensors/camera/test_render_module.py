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

"""Real worker/transport checks for composed cameras sharing a rendering owner."""

from collections import defaultdict
from contextlib import ExitStack
from queue import Queue
import threading
import time
import uuid

import numpy as np
import pytest
from reactivex.disposable import Disposable
from reactivex.subject import Subject

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module_events import ModuleEvent, ModuleEventWatcher
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.modules.sim import SimConfig
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import (
    CompressedCameraModuleConfig,
    SimCameraModule,
    SimColorCameraModule,
    SimCompressedCameraModule,
    SimDepthCameraModule,
)
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.state import measured_ns, named_world_state, unix_time

# A frame age no test reaches.
NEVER = float(np.finfo(np.float32).max)
# The physics step the scenes here run at: the simulator's default.
STEP_NS = SimConfig.model_fields["dt_ns"].default
# The default camera, whose image sizes and intrinsics the checks below expect.
DEFAULT_VIEW = CameraConfig("view")
COLOR_SHAPE = (DEFAULT_VIEW.height, DEFAULT_VIEW.width, 3)
DEPTH_SHAPE = (DEFAULT_VIEW.height, DEFAULT_VIEW.width)


def mount(name):
    return f"world/world/{name}_mount/cartesian_pusher/base_link/carriage/tool/camera"


class CameraScene(SimHardwareModule):
    mounts = Mounts(left=mount("left"), right=mount("right"))


def device_name(name):
    return f"{name}/{name}"


def camera_frame(name):
    return f"{name}/view"


def composed(deployment):
    return compose_scene(
        [
            deployment.get_instance(descriptor.instance_name)
            for descriptor in deployment.list_modules()
            if "attached_to" in descriptor.rpc_names
        ]
    )


@pytest.fixture
def camera_blueprint(world, request):
    def camera(name, hz, device=SimCameraModule):
        color, depth = device is not SimDepthCameraModule, device is not SimColorCameraModule
        ports = [
            port for port, enabled in (("color_image", color), ("depth_image", depth)) if enabled
        ]
        return device.attach(
            getattr(CameraScene.mounts, name),
            instance_name=name,
            # The pushers' camera bodies have optical axes. Frames never expire here, however long the renderer takes to start; a separate test checks expiry.
            sensor=CameraConfig(
                "view", hz=hz, color=color, depth=depth, mount_axes="ros", stamp_tolerance=NEVER
            ),
        ).remappings([(device, port, f"{name}/{port}") for port in (*ports, "camera_info")])

    left = camera("left", 10)
    right = camera("right", 5, getattr(request, "param", SimCameraModule))
    return autoconnect(
        CameraScene.blueprint(instance_name="scene", usd=world),
        left,
        right,
        CameraRenderModule.blueprint(
            renderer=MujocoRenderer,
            stop_timeout=None,
            cameras=(device_name("left"), device_name("right")),
        ),
    ).global_config(
        viewer="none",
        transport="zenoh",
        n_workers=5,
        zenoh_domain="sim2-cameras-" + uuid.uuid4().hex,
    )


@pytest.fixture
def cameras(mujoco_usd, camera_blueprint, tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    blueprint = camera_blueprint.solidify()
    parsed = BlueprintConfigParser(blueprint).parse()
    deployed = ModuleCoordinator.build(blueprint, parsed_config=parsed)
    try:
        yield deployed
    finally:
        deployed.stop()


@pytest.mark.self_hosted
def test_two_mounted_cameras_share_one_scene_and_keep_topics_rates_and_timestamps(
    cameras, tmp_path
):
    render = cameras.get_instance(CameraRenderModule)
    scene = composed(cameras)
    messages = defaultdict(Queue)
    with ExitStack() as cleanup:
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, STEP_NS)
        observations = cameras.transports[("observations", WorldState)]
        cleanup.callback(observations.stop)
        for name in ("left", "right"):
            for port, kind in (
                ("color_image", Image),
                ("depth_image", Image),
                ("camera_info", CameraInfo),
            ):
                transport = cameras.transports[(f"{name}/{port}", kind)]
                cleanup.callback(transport.stop)
                cleanup.callback(transport.subscribe(messages[name, port].put))
        samples = defaultdict(list)
        stamps = []
        for step in range(5):
            bodies = backend.read_bodies()
            acquired = time.time_ns()
            stamps.append(acquired / NS_PER_SECOND)
            observations.publish(
                named_world_state(
                    WorldState(
                        header=SampleHeader(time_ns=step * 100_000_000),
                        timestamp=unix_time(acquired),
                        model_revision=scene_revision(scene),
                    ),
                    list(backend.body_ids),
                    bodies,
                )
            )
            names = ("left", "right") if step % 2 == 0 else ("left",)
            for name in names:
                for port in ("color_image", "depth_image", "camera_info"):
                    msg = messages[name, port].get()
                    assert msg.frame_id == camera_frame(name)
                    assert msg.ts == pytest.approx(stamps[step], abs=1e-6)
                    samples[name, port].append(msg)
    assert render.statistics()["scene_loads"] == 1
    assert render.statistics()["cameras"] == 2
    assert render.statistics()["error"] == ""
    assert [message.ts for message in samples["left", "color_image"]] == pytest.approx(
        stamps, abs=1e-6
    )
    assert [message.ts for message in samples["right", "color_image"]] == pytest.approx(
        stamps[::2], abs=1e-6
    )
    assert cameras.get_instance(device_name("left")).statistics()["acquisitions"] == 5
    assert cameras.get_instance(device_name("right")).statistics()["acquisitions"] == 3
    assert samples["left", "color_image"][0].shape == COLOR_SHAPE
    assert samples["right", "depth_image"][0].shape == DEPTH_SHAPE
    np.testing.assert_allclose(
        samples["left", "camera_info"][0].K,
        [DEFAULT_VIEW.fx, 0, DEFAULT_VIEW.cx, 0, DEFAULT_VIEW.fy, DEFAULT_VIEW.cy, 0, 0, 1],
    )


@pytest.mark.self_hosted
@pytest.mark.parametrize("camera_blueprint", [SimCompressedCameraModule], indirect=True)
def test_compressed_camera_sends_jpeg_color_beside_a_raw_camera(cameras, tmp_path):
    scene = composed(cameras)
    messages = defaultdict(Queue)
    with ExitStack() as cleanup:
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, STEP_NS)
        observations = cameras.transports[("observations", WorldState)]
        cleanup.callback(observations.stop)
        for stream, kind in (
            ("left/color_image", Image),
            ("right/color_image", CompressedImage),
            ("right/depth_image", Image),
        ):
            transport = cameras.transports[(stream, kind)]
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(messages[stream].put))
        bodies = backend.read_bodies()
        acquired = time.time_ns()
        observations.publish(
            named_world_state(
                WorldState(
                    header=SampleHeader(time_ns=300_000_000),
                    timestamp=unix_time(acquired),
                    model_revision=scene_revision(scene),
                ),
                list(backend.body_ids),
                bodies,
            )
        )
        raw = messages["left/color_image"].get()
        jpeg = messages["right/color_image"].get()
        depth = messages["right/depth_image"].get()
    assert isinstance(raw, Image) and raw.shape == COLOR_SHAPE
    assert isinstance(jpeg, CompressedImage) and jpeg.format == "jpeg"
    assert jpeg.frame_id == camera_frame("right") and jpeg.ts == pytest.approx(
        acquired / NS_PER_SECOND, abs=1e-6
    )
    # Under a quarter of the raw pixels' bytes, and still a picture of the scene.
    assert len(jpeg.data) < raw.data.nbytes / 4
    decoded = jpeg.decode()
    assert decoded.shape == COLOR_SHAPE and decoded.data.std() > 5
    # JPEG cannot carry metric depth: it stays raw.
    assert depth.shape == DEPTH_SHAPE and depth.data.dtype == np.float32
    assert cameras.get_instance(device_name("right")).jpeg_quality() == (
        CompressedCameraModuleConfig.model_fields["jpeg_quality"].default
    )
    assert cameras.get_instance(device_name("left")).jpeg_quality() is None


@pytest.mark.self_hosted
@pytest.mark.parametrize(
    "camera_blueprint", [SimColorCameraModule, SimDepthCameraModule], indirect=True
)
def test_a_camera_with_one_image_has_only_that_stream(cameras, camera_blueprint, tmp_path):
    scene = composed(cameras)
    right = next(
        a for a in camera_blueprint.solidify().active_blueprints if a.name == device_name("right")
    )
    color_only = right.module is SimColorCameraModule
    own = ("right/color_image", CompressedImage) if color_only else ("right/depth_image", Image)
    messages = defaultdict(Queue)
    with ExitStack() as cleanup:
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, STEP_NS)
        observations = cameras.transports[("observations", WorldState)]
        cleanup.callback(observations.stop)
        # The RGB-D camera on the left is served as before, beside it.
        for stream, kind in (own, ("left/color_image", Image), ("left/depth_image", Image)):
            transport = cameras.transports[(stream, kind)]
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(messages[stream].put))
        bodies = backend.read_bodies()
        acquired = time.time_ns()
        observations.publish(
            named_world_state(
                WorldState(
                    header=SampleHeader(time_ns=300_000_000),
                    timestamp=unix_time(acquired),
                    model_revision=scene_revision(scene),
                ),
                list(backend.body_ids),
                bodies,
            )
        )
        image = messages[own[0]].get()
        assert messages["left/color_image"].get().shape == COLOR_SHAPE
        assert messages["left/depth_image"].get().shape == DEPTH_SHAPE
    assert image.frame_id == camera_frame("right") and image.ts == pytest.approx(
        acquired / NS_PER_SECOND, abs=1e-6
    )
    if color_only:
        decoded = image.decode()
        assert decoded.shape == COLOR_SHAPE and decoded.data.std() > 5
    else:
        assert image.shape == DEPTH_SHAPE and image.data.dtype == np.float32
    ports = {
        port.name for port in cameras.get_instance(device_name("right")).get_stream_descriptors()
    }
    assert {"color_image", "depth_image"} & ports == {own[0].split("/")[1]}
    assert "camera_info" in ports
    assert cameras.get_instance(device_name("right")).statistics()["acquisitions"] == 1


@pytest.mark.self_hosted
def test_a_depth_device_cannot_have_a_color_only_sensor(world, tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    blueprint = autoconnect(
        SimCameraModule.blueprint(sensor=CameraConfig("camera_optical", depth=False)),
        CameraRenderModule.blueprint(
            scene=world, renderer=MujocoRenderer, stop_timeout=None, cameras=("SimCameraModule",)
        ),
    ).global_config(
        viewer="none", n_workers=1, zenoh_domain="sim2-depth-mismatch-" + uuid.uuid4().hex
    )
    with pytest.raises(ValueError, match="publishes depth_image exactly when"):
        ModuleCoordinator.build(blueprint)


@pytest.mark.self_hosted
def test_renderer_cannot_take_a_camera_assigned_to_another_owner(world, tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    blueprint = autoconnect(
        SimCameraModule.blueprint(sensor=CameraConfig("camera_optical"), renderer_name="other"),
        CameraRenderModule.blueprint(
            scene=world, renderer=MujocoRenderer, stop_timeout=None, cameras=("SimCameraModule",)
        ),
    ).global_config(
        viewer="none", n_workers=1, zenoh_domain="sim2-wrong-renderer-" + uuid.uuid4().hex
    )
    with pytest.raises(ValueError, match="no camera renderer named"):
        ModuleCoordinator.build(blueprint)


EMPTY_SCENE = UsdModel.from_layer('#usda 1.0\ndef Xform "world" {}\n')


class Discovery:
    """The module events ``module`` watches, sent by hand; ``clients`` holds the module at each RPC address."""

    def __init__(self, mocker, module, clients):
        self.watchers = []
        mocker.patch.object(
            module, "watch_modules", side_effect=lambda callback, *_: self.watchers.append(callback)
        )
        mocker.patch.object(
            module, "module_client", side_effect=lambda event: clients[event.rpc_name]
        )

    def send(self, event, name, rpc_name=None, rpcs=()):
        for watcher in list(self.watchers):
            watcher(ModuleEvent(event, name, rpc_name or f"rpc/{name}", 0, rpcs=rpcs))


def blank_renderer(mocker):
    """A renderer drawing blank frames on demand."""
    renderer = mocker.Mock()
    renderer.render.side_effect = lambda sample, names: {
        name: (np.zeros(COLOR_SHAPE, np.uint8), np.zeros(DEPTH_SHAPE, np.float32)) for name in names
    }
    return renderer


def fake_device(mocker, frame, *, jpeg_quality=None, camera=None):
    """A camera device's RPCs as the renderer reads them: its camera, JPEG quality and output transports."""
    device = mocker.Mock(instance_name=frame, rpcs=["camera_config"])
    device.camera_config.return_value = camera or CameraConfig(frame, hz=10, stamp_tolerance=NEVER)
    device.jpeg_quality.return_value = jpeg_quality
    device.get_stream_descriptors.return_value = [
        mocker.Mock(transport=mocker.Mock()) for _ in ("color_image", "depth_image", "camera_info")
    ]
    for port, descriptor in zip(
        ("color_image", "depth_image", "camera_info"),
        device.get_stream_descriptors.return_value,
        strict=True,
    ):
        descriptor.name = port
    return device


def sent(device, port):
    """What the renderer published on ``device``'s ``port``."""
    (descriptor,) = (d for d in device.get_stream_descriptors.return_value if d.name == port)
    return [call.args[0] for call in descriptor.transport.build.return_value.publish.call_args_list]


@pytest.fixture
def deploy(mocker, request):
    """Start a renderer as deployed beside ``clients`` (RPC address: module); it serves ``cameras``."""

    def start(clients, cameras, *, deployed=None, scene=EMPTY_SCENE, renderer=None, **config):
        module = CameraRenderModule(
            scene=scene,
            renderer=renderer or (lambda: blank_renderer(mocker)),
            cameras=cameras,
            deployed_modules=deployed or cameras,
            stop_timeout=None,
            **config,
        )
        request.addfinalizer(module.stop)
        discovery = Discovery(mocker, module, clients)
        ready = threading.Event()
        mocker.patch.object(module, "announce_ready", side_effect=ready.set)
        # Tests mostly hand samples to acquire() while the worker waits for its next one; ``observations`` reaches the worker.
        observations = Subject()
        request.addfinalizer(observations.dispose)
        mocker.patch.object(
            module.observations,
            "subscribe",
            side_effect=lambda receive: observations.subscribe(receive).dispose,
        )
        module.start()
        discovery.observations = observations
        return module, discovery, ready

    return start


@pytest.fixture
def served(mocker, deploy):
    """A renderer serving the fake devices "a" and "b" once both have started, its scene loaded."""
    devices = {name: fake_device(mocker, name) for name in ("a", "b")}
    module, discovery, ready = deploy(
        {f"rpc/{name}": device for name, device in devices.items()}, ("a", "b")
    )
    for name in devices:
        discovery.send("module_started", name)
    assert ready.wait()
    return module, devices, discovery


def sample_at(time_ns):
    return WorldState(header=SampleHeader(time_ns=time_ns), timestamp=unix_time(time.time_ns()))


@pytest.mark.parametrize(("times", "renders"), [([100.2], 0), ([100.0, 100.2], 1)])
def test_age_limit_applies_before_and_after_a_render(mocker, deploy, times, renders):
    device = fake_device(mocker, "a", camera=CameraConfig("a", hz=10))
    module, discovery, ready = deploy({"rpc/a": device}, ("a",))
    discovery.send("module_started", "a")
    assert ready.wait()
    clock = mocker.patch("dimos.sim2.sensors.camera.modules.render_module.time")
    clock.time.side_effect = times
    clock.monotonic.return_value = 10.0
    sample = WorldState(
        header=SampleHeader(time_ns=0),
        timestamp=unix_time(100_000_000_000),
    )
    module.acquire(sample)
    assert module.renderer.render.call_count == renders
    assert module.statistics()["stale_images"] == 1
    assert module.statistics()["acquisitions"] == 0


@pytest.mark.parametrize(
    "draws_distortion, expected",
    [
        (True, ("equidistant", [0.04, -0.016, 0.0, 0.0])),
        (False, ("plumb_bob", [0.0] * 5)),
    ],
)
def test_camera_info_carries_the_lens_distortion_the_renderer_draws(
    mocker, deploy, draws_distortion, expected
):
    fisheye = CameraConfig(
        "a",
        hz=10,
        stamp_tolerance=NEVER,
        distortion_model="equidistant",
        distortion=(0.04, -0.016, 0.0, 0.0),
    )
    device = fake_device(mocker, "a", camera=fisheye)
    module, discovery, ready = deploy({"rpc/a": device}, ("a",), draws_distortion=draws_distortion)
    discovery.send("module_started", "a")
    assert ready.wait()
    module.acquire(sample_at(0))
    (info,) = sent(device, "camera_info")
    assert (info.distortion_model, list(info.D)) == expected


def started_device(mocker, renderer_name, **config):
    """A camera device started beside a renderer deployed as ``renderer_name``, which is a mock that has started."""
    device = SimCameraModule(
        sensor=CameraConfig("camera_optical"),
        deployed_modules=(renderer_name, config.get("instance_name") or "SimCameraModule"),
        **config,
    )
    owner = mocker.Mock(instance_name=renderer_name)
    discovery = Discovery(mocker, device, {f"rpc/{renderer_name}": owner})
    for name in device.inputs:
        device.set_transport(name, mocker.Mock())
    device.start()
    discovery.send("module_started", renderer_name, rpcs=("camera_statistics",))
    return device, owner


def test_mounted_camera_finds_its_namespaced_owner(mocker):
    device, owner = started_device(
        mocker, "robot/CameraRenderModule", instance_name="robot/left/camera"
    )
    try:
        assert device.camera_config(owner.instance_name).frame_id.startswith("robot/left/")
        device.statistics()
        owner.camera_statistics.assert_called_once()
        with pytest.raises(ValueError, match="belongs"):
            device.camera_config("other/CameraRenderModule")
    finally:
        device.stop()


def test_a_stopped_renderer_never_launches_its_sensor(mocker, deploy):
    renderer = mocker.Mock()
    module, discovery, _ = deploy({"rpc/a": fake_device(mocker, "a")}, ("a",), renderer=renderer)
    module.stop()
    discovery.send("module_started", "a")
    renderer.assert_not_called()


def pipelined_renderer(mocker):
    """A pipelined renderer: each render hands back the render before's cameras, each image filled with the sample time it was drawn at, in ms."""
    renderer = mocker.Mock(pipelined=True)
    drawing = {}

    def render(sample, names):
        nonlocal drawing
        drawn, drawing = drawing, {name: sample.header.time_ns // 1_000_000 for name in names}
        return {
            name: (np.full(COLOR_SHAPE, at, np.uint8), np.zeros(DEPTH_SHAPE, np.float32))
            for name, at in drawn.items()
        }

    renderer.render.side_effect = render
    return renderer


def test_a_pipelined_frame_is_sent_stamped_with_the_sample_that_drew_it(mocker, deploy):
    devices = {name: fake_device(mocker, name) for name in ("a", "b")}
    module, discovery, ready = deploy(
        {f"rpc/{name}": device for name, device in devices.items()},
        ("a", "b"),
        renderer=lambda: pipelined_renderer(mocker),
    )
    for name in devices:
        discovery.send("module_started", name)
    assert ready.wait()
    samples = [sample_at(time_ms * 1_000_000) for time_ms in (0, 100, 200)]
    for sample in samples:
        module.acquire(sample)
    # Nothing from the first render; then each image beside the stamp of the sample whose poses drew it.
    drawn = [
        (at, measured_ns(sample) / NS_PER_SECOND)
        for at, sample in zip((0, 100), samples[:2], strict=True)
    ]
    for device in devices.values():
        sent_images = [
            (int(image.data[0, 0, 0]), image.ts) for image in sent(device, "color_image")
        ]
        assert sent_images == pytest.approx(drawn)
        assert [info.ts for info in sent(device, "camera_info")] == pytest.approx(
            [ts for _, ts in drawn]
        )


def test_one_camera_failing_to_send_leaves_the_others_served(served):
    module, devices, _ = served
    color = devices["a"].get_stream_descriptors.return_value[0].transport.build.return_value
    color.publish.side_effect = RuntimeError("no broker")
    module.acquire(sample_at(0))
    module.acquire(sample_at(100_000_000))
    assert len(sent(devices["b"], "color_image")) == 2
    assert module.statistics()["publish_errors"] == 2
    assert "no broker" in module.statistics()["error"]


def test_a_restarted_simulator_keeps_cameras_rendering(served):
    module, devices, _ = served
    module.acquire(sample_at(500_000_000))
    # The restarted simulator's clock begins again at zero.
    module.acquire(sample_at(0))
    assert len(sent(devices["a"], "camera_info")) == 2


def test_a_frame_rendered_while_shutting_down_is_not_sent(served):
    module, devices, discovery = served
    render = module.renderer.render.side_effect
    interrupted, rendered = threading.Event(), threading.Event()
    module.renderer.cancel.side_effect = interrupted.set
    stopping = threading.Thread(target=module.stop)

    def render_then_stop(sample, names):
        # stop() has begun once it interrupts the renderer; it then waits for this frame.
        stopping.start()
        assert interrupted.wait()
        rendered.set()
        return render(sample, names)

    module.renderer.render.side_effect = render_then_stop
    discovery.observations.on_next(sample_at(0))
    assert rendered.wait()
    stopping.join()
    assert sent(devices["a"], "color_image") == sent(devices["b"], "color_image") == []


def test_a_stopped_device_is_no_longer_served(served):
    module, devices, discovery = served
    discovery.send("module_stopped", "b")
    module.acquire(sample_at(0))
    assert len(sent(devices["a"], "color_image")) == 1
    assert sent(devices["b"], "color_image") == []
    for descriptor in devices["b"].get_stream_descriptors.return_value:
        descriptor.transport.build.return_value.stop.assert_called_once()


@pytest.fixture
def restarted(mocker, served):
    """Device "b" as it is after a restart at a new RPC address."""
    module, devices, discovery = served
    device = fake_device(mocker, "b", jpeg_quality=40)
    module.module_client.side_effect = lambda event: (
        device if event.rpc_name == "rpc/b2" else devices[event.name]
    )
    return device


def test_a_restarted_device_is_served_on_its_new_outputs_and_quality(served, restarted):
    module, devices, discovery = served
    discovery.send("module_stopped", "b")
    discovery.send("module_started", "b", "rpc/b2")
    module.acquire(sample_at(0))
    (color,) = sent(restarted, "color_image")
    assert isinstance(color, CompressedImage)
    assert sent(devices["b"], "color_image") == []
    # The same camera: the loaded scene still has it.
    assert module.statistics()["scene_loads"] == 1


def test_a_rewired_output_is_where_frames_go_next(served, mocker):
    module, devices, _ = served
    old = devices["a"].get_stream_descriptors.return_value
    devices["a"].get_stream_descriptors.return_value = new = [
        mocker.Mock(transport=mocker.Mock()) for _ in old
    ]
    for descriptor, previous in zip(new, old, strict=True):
        descriptor.name = previous.name
    module.rebind_camera("a")
    module.acquire(sample_at(0))
    assert len(sent(devices["a"], "color_image")) == 1
    old[0].transport.build.return_value.publish.assert_not_called()
    old[0].transport.build.return_value.stop.assert_called_once()


def test_outputs_built_before_a_failing_one_are_stopped(mocker, deploy):
    device = fake_device(mocker, "a")
    color, depth, _ = device.get_stream_descriptors.return_value
    depth.transport.build.side_effect = RuntimeError("no such topic")
    module, discovery, _ = deploy({"rpc/a": device}, ("a",))
    discovery.send("module_started", "a")
    assert "no such topic" in module.statistics()["error"]
    color.transport.build.return_value.stop.assert_called_once()


def test_a_renderer_that_cannot_start_reports_a_crash(mocker, deploy, request):
    not_a_camera = mocker.Mock(instance_name="missing", rpcs=[])
    # An RPC address of its own, so the watcher hears only this module.
    rpc_name = "camera-crash-" + uuid.uuid4().hex
    events = Queue()
    watcher = ModuleEventWatcher(events.put, rpc_name)
    watcher.start()
    request.addfinalizer(watcher.stop)
    module, discovery, _ = deploy({"rpc/missing": not_a_camera}, ("missing",), rpc_name=rpc_name)
    discovery.send("module_started", "missing")
    while (event := events.get()).event != "module_crashed":
        assert event.event == "module_started"
    assert "no camera device named 'missing'" in event.error
    assert "no camera device named 'missing'" in module.statistics()["error"]


def test_a_renderer_draws_the_scene_the_simulator_runs(mocker, deploy):
    world = mocker.Mock(rpcs=["get_world_usd", "snapshot"])
    world.get_world_usd.return_value = '#usda 1.0\ndef Xform "explicit" {}\n'
    module, discovery, ready = deploy(
        {"rpc/world": world, "rpc/a": fake_device(mocker, "a")},
        ("a",),
        deployed=("world", "a"),
        scene=None,
    )
    discovery.send("module_started", "world")
    discovery.send("module_started", "a")
    assert ready.wait()
    (scene, _), _ = module.renderer.load.call_args
    assert scene.usd == world.get_world_usd.return_value


def test_a_quick_restart_whose_stop_never_came_is_served_as_restarted(served, restarted):
    module, devices, discovery = served
    discovery.send("module_started", "b", "rpc/b2")
    module.acquire(sample_at(0))
    assert isinstance(sent(restarted, "color_image")[0], CompressedImage)
    assert sent(devices["b"], "color_image") == []


def test_a_failed_rebind_keeps_the_camera_served_as_it_was(served):
    module, devices, _ = served
    devices["b"].get_stream_descriptors.side_effect = RuntimeError("device unreachable")
    module.rebind_camera("b")
    module.acquire(sample_at(0))
    assert len(sent(devices["b"], "color_image")) == 1
    assert "device unreachable" in module.statistics()["error"]


def test_a_replacement_camera_that_cannot_load_leaves_the_others_rendering(
    served, restarted, mocker
):
    module, devices, discovery = served
    restarted.camera_config.return_value = CameraConfig("b", hz=5, stamp_tolerance=NEVER)

    def make_renderer():
        renderer = blank_renderer(mocker)

        def load(scene, cameras):
            if any(camera.hz == 5 for camera in cameras):
                raise RuntimeError("cannot load camera b")

        renderer.load.side_effect = load
        return renderer

    mocker.patch.object(module.config, "renderer", make_renderer)
    discovery.send("module_started", "b", "rpc/b2")
    module.acquire(sample_at(0))
    assert len(sent(devices["a"], "color_image")) == 1
    assert sent(restarted, "color_image") == []
    assert "cannot load camera b" in module.statistics()["error"]


def test_a_rewired_camera_keeps_its_capture_schedule(served):
    module, devices, _ = served
    module.acquire(sample_at(0))
    module.rebind_camera("a")
    # 50 ms later, inside a 10 Hz camera's period.
    module.acquire(sample_at(50_000_000))
    assert len(sent(devices["a"], "camera_info")) == 1


def test_a_stop_while_starting_leaves_no_outputs_open(mocker, deploy):
    devices = [fake_device(mocker, name) for name in ("a", "b")]
    module, discovery, _ = deploy({f"rpc/{d.instance_name}": d for d in devices}, ("a", "b"))
    # The renderer is stopped while it reads the second device.
    devices[1].jpeg_quality.side_effect = lambda: module.stop()
    discovery.send("module_started", "a")
    discovery.send("module_started", "b")
    for device in devices:
        for descriptor in device.get_stream_descriptors.return_value:
            descriptor.transport.build.return_value.stop.assert_called_once()


def test_an_unnamed_device_asks_for_a_rebind_by_its_deployed_name(mocker):
    device, owner = started_device(mocker, "CameraRenderModule")
    try:
        device.set_transport("camera_info", mocker.Mock())
        owner.rebind_camera.assert_called_once_with("SimCameraModule")
    finally:
        device.stop()


@pytest.fixture
def busy(mocker, served, request):
    """The served renderer with its event loop blocked, and its first acquisition held until released."""
    module, _, discovery = served
    received = []
    consuming, release, drained = threading.Event(), threading.Event(), threading.Event()

    def acquire(sample, *, latest):
        received.append(sample.header.time_ns)
        if len(received) == 1:
            consuming.set()
            assert release.wait()
        if latest and sample.header.time_ns > 0:
            drained.set()

    mocker.patch.object(module, "acquire", side_effect=acquire)
    blocked, unblock = threading.Event(), threading.Event()

    async def busy_loop():
        blocked.set()
        assert unblock.wait()

    future = module.spawn(busy_loop())
    request.addfinalizer(future.result)
    request.addfinalizer(unblock.set)
    request.addfinalizer(release.set)
    assert blocked.wait()
    return module, discovery.observations, received, consuming, release, drained


def test_sensor_retains_ordered_samples_while_dispatch_and_acquisition_are_busy(busy):
    module, source, received, consuming, release, drained = busy
    source.on_next(WorldState(header=SampleHeader(time_ns=0)))
    assert consuming.wait()
    for tick in range(1, 51):
        source.on_next(WorldState(header=SampleHeader(time_ns=tick * STEP_NS)))
    release.set()
    assert drained.wait()
    assert received == [tick * STEP_NS for tick in range(51)]
    assert module.statistics()["dropped_inputs"] == 0


def test_sensor_bounds_backlog_and_reports_each_overflow(busy):
    module, source, received, consuming, release, drained = busy
    backlog = module.config.observation_backlog
    source.on_next(WorldState(header=SampleHeader(time_ns=0)))
    assert consuming.wait()
    # Two more than the backlog holds: the two oldest waiting are dropped.
    for tick in range(1, backlog + 3):
        source.on_next(WorldState(header=SampleHeader(time_ns=tick * STEP_NS)))
    release.set()
    assert drained.wait()
    assert received == [0, *[tick * STEP_NS for tick in range(3, backlog + 3)]]
    assert module.statistics()["dropped_inputs"] == 2


def test_a_failing_interrupt_still_stops_the_worker_and_releases_the_module(served):
    module, _, _ = served
    renderer = module.renderer
    renderer.cancel.side_effect = RuntimeError("renderer gone")
    released = threading.Event()
    module.register_disposable(Disposable(released.set))
    with pytest.raises(RuntimeError, match="renderer gone"):
        module.stop()
    # stop() returned after the worker left its loop and closed its renderer.
    renderer.close.assert_called()
    assert released.is_set()
    renderer.cancel.side_effect = None
