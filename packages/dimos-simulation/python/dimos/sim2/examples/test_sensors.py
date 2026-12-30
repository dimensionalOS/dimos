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

from contextlib import ExitStack
import math
from queue import Queue
import uuid

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.utils.testing.waiting import wait_until
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

pytestmark = pytest.mark.self_hosted


_TOOL = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool"
_JOINT = "world/world/left_mount/cartesian_pusher/joints/slide_x"


class SensorScene(SimHardwareModule):
    mounts = Mounts(*(_TOOL + "/" + kind for kind in ("camera", "imu", "lidar")))


def moon(world: UsdModel) -> UsdModel:
    """``world`` with the Moon's gravity on its UsdPhysics Scene prim."""
    pxr = load_pxr()
    layer = layer_from(pxr, world.usd, "moon", None)
    stage = pxr.Usd.Stage.Open(layer)
    gravity = pxr.UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    gravity.CreateGravityDirectionAttr(pxr.Gf.Vec3f(0, 0, -1))
    gravity.CreateGravityMagnitudeAttr(1.62)
    return UsdModel.from_layer(str(layer.ExportToString()), world.source_path)


@pytest.fixture
def deployed_world(mujoco_usd, world, tmp_path, monkeypatch, command_horizon_ns):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    imu = SimImuModule.attach(SensorScene.mounts.imu, sensor=ImuConfig("imu")).remappings(
        [(SimImuModule, "imu", "imu")]
    )
    camera = SimCameraModule.attach(
        SensorScene.mounts.camera, sensor=CameraConfig("camera_optical", mount_axes="ros")
    )
    lidar = SimLidarModule.attach(
        SensorScene.mounts.lidar, sensor=LidarConfig("lidar"), raycaster=MujocoRaycaster
    )
    blueprint = autoconnect(
        SensorScene.blueprint(usd=moon(world), instance_name="scene"),
        SimModule.blueprint(
            backend=MujocoBackend,
            joint_ids=(_JOINT,),
            # The command fixture's commands last this long; the default horizon would refuse them.
            max_command_horizon_ns=command_horizon_ns,
        ),
        imu,
        camera,
        lidar,
        SimJointEncoderModule.blueprint(sensor=EncoderConfig((_JOINT,))),
        CameraRenderModule.blueprint(
            renderer=MujocoRenderer, cameras=tuple(a.name for a in camera.active_blueprints)
        ),
    ).global_config(
        viewer="none",
        transport="zenoh",
        n_workers=4,
        zenoh_domain="sim2-test-" + uuid.uuid4().hex,
    )
    deployment = ModuleCoordinator.build(blueprint)
    try:
        yield deployment
    finally:
        deployment.stop()


def test_separate_sensor_modules_run_with_standard_timestamps(deployed_world, command):
    sim = deployed_world.get_instance(SimModule)
    camera = deployed_world.get_instance(SimCameraModule)
    lidar = deployed_world.get_instance(SimLidarModule)

    def healthy() -> bool:
        """Fail at once, instead of waiting forever, when physics or a sensor has faulted."""
        errors = (sim.status()["error"], camera.statistics()["error"], lidar.statistics()["error"])
        assert errors == ("", "", ""), errors
        return True

    wait_until(lambda: healthy() and camera.statistics()["acquisitions"] >= 2, timeout=math.inf)
    wait_until(lambda: healthy() and lidar.statistics()["acquisitions"] >= 2, timeout=math.inf)
    # The deployed IMU believes in the scene's non-Earth gravity, which it reads from the world's USD.
    samples = Queue()
    transport = deployed_world.transports[("imu", Imu)]
    with ExitStack() as cleanup:
        cleanup.callback(transport.stop)
        cleanup.callback(transport.subscribe(samples.put))
        wait_until(lambda: healthy() and not samples.empty(), timeout=math.inf)
        sample = samples.get_nowait()
    assert sample.linear_acceleration.z == pytest.approx(1.62, abs=1e-6)
    before = sim.inspect()
    sim.submit(command(before, positions=(0.65,)))
    wait_until(
        lambda: healthy()
        and poses_by_id(sim.inspect())["world/world/box_mount/box/box"].position.x > 0.1,
        timeout=math.inf,
    )
    count = camera.statistics()["acquisitions"]
    wait_until(lambda: healthy() and camera.statistics()["acquisitions"] > count, timeout=math.inf)
    assert camera.statistics()["error"] == lidar.statistics()["error"] == ""
    assert sim.status()["error"] == sim.status()["publication_error"] == ""
