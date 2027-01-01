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

from contextlib import ExitStack
import math
from queue import Queue
import uuid

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.native_camera import native_camera
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.native import native_lidar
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
    camera = native_camera(
        SensorScene.mounts.camera, CameraConfig("camera_optical", mount_axes="ros")
    )
    lidar = native_lidar(SensorScene.mounts.lidar, LidarConfig("lidar"))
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
    received: dict[str, Queue] = {"camera": Queue(), "lidar": Queue(), "imu": Queue()}

    def healthy() -> bool:
        """Fail at once, instead of waiting forever, when physics has faulted."""
        assert sim.status()["error"] == "", sim.status()["error"]
        return True

    with ExitStack() as cleanup:
        for name, topic, message in (
            ("camera", f"{SensorScene.mounts.camera.name}/camera_info", CameraInfo),
            ("lidar", f"{SensorScene.mounts.lidar.name}/lidar", PointCloud2),
            ("imu", "imu", Imu),
        ):
            transport = deployed_world.transports[(topic, message)]
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(received[name].put))
        wait_until(lambda: healthy() and received["camera"].qsize() >= 2, timeout=math.inf)
        wait_until(lambda: healthy() and received["lidar"].qsize() >= 2, timeout=math.inf)
        # The deployed IMU believes in the scene's non-Earth gravity, which it reads from the world's USD.
        wait_until(lambda: healthy() and not received["imu"].empty(), timeout=math.inf)
        assert received["imu"].get_nowait().linear_acceleration.z == pytest.approx(1.62, abs=1e-6)
        before = sim.inspect()
        sim.submit(command(before, positions=(0.65,)))
        wait_until(
            lambda: healthy()
            and poses_by_id(sim.inspect())["world/world/box_mount/box/box"].position.x > 0.1,
            timeout=math.inf,
        )
        count = received["camera"].qsize()
        wait_until(lambda: healthy() and received["camera"].qsize() > count, timeout=math.inf)
    assert sim.status()["error"] == sim.status()["publication_error"] == ""
