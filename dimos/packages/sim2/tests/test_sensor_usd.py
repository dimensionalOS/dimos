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


import math
from pathlib import Path
import tempfile
from typing import Any, get_origin, get_type_hints
import uuid

import pytest

from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModule
from dimos.utils.usd_utils.frames import usd_frame_names

pytest.importorskip("pxr")

_SENSORS = [
    ("camera", {"left/sim_camera/camera_link", "left/sim_camera/camera_link/camera_optical"}),
    ("imu", {"left/sim_imu/imu_link"}),
    ("livox", {"left/mid360/lidar_link", "left/mid360/lidar_link/imu_link"}),
]


def _sensor(kind: str) -> Any:
    from dimos.packages.sim2.modules.camera.module import SimCamera
    from dimos.packages.sim2.modules.imu.module import SimImu
    from dimos.packages.sim2.modules.livox.module import LivoxSim

    sensor = {"camera": SimCamera, "imu": SimImu, "livox": LivoxSim}[kind]
    return sensor(instance_name=f"left/{kind}", check_usd_skeleton=False)


def _served_usd(sensor: Any) -> str:
    """The USD a sensor provides, fetched over its hardware_file streams as the world fetches it."""
    from dimos.core.transport_factory import make_transport
    from dimos.msgs.files.File import File
    from dimos.msgs.std_msgs.String import String
    from dimos.packages.sim2.protocols.hardware_file_client import (
        fetch_hardware_files,
        hardware_file_topics,
    )

    namespace = f"{sensor.namespace}_{uuid.uuid4().hex[:8]}"
    request_topic, response_topic = hardware_file_topics(namespace)
    sensor.hardware_file_request.transport = make_transport(request_topic, String)
    sensor.hardware_file_response.transport = make_transport(response_topic, File)
    sensor.provide_hardware_files()
    with tempfile.TemporaryDirectory() as cache:
        return fetch_hardware_files(namespace, Path(cache)).read_text()


@pytest.mark.parametrize(("kind", "frames"), _SENSORS)
def test_a_sensor_serves_its_usd_under_its_namespace(kind: str, frames: set[str]) -> None:
    sensor = _sensor(kind)
    try:
        usd = _served_usd(sensor)
    finally:
        sensor.stop()

    assert frames <= usd_frame_names(usd), f"{kind}'s layer names {sorted(usd_frame_names(usd))}"


def _streams(module: type, *, direction: type) -> dict[str, type]:
    hints = get_type_hints(module)
    return {name: hint.__args__[0] for name, hint in hints.items() if get_origin(hint) is direction}


def test_a_livox_is_hardware_sending_what_a_real_mid360_sends() -> None:
    from dimos.hardware.sensors.lidar.livox.module import Mid360
    from dimos.packages.sim2.modules.livox.module import LivoxSim
    from dimos.packages.sim2.protocols.sim import SimSensor

    assert issubclass(LivoxSim, HardwareModule)
    assert _streams(LivoxSim, direction=Out) == {
        **_streams(SimSensor, direction=Out),
        **_streams(Mid360, direction=Out),
    }
    # It reads the world where the real one reads its network.
    assert _streams(LivoxSim, direction=In) == _streams(SimSensor, direction=In)
    # Namespaced, it puts its namespace on its IMU frame too.
    lidar = _sensor("livox")
    try:
        assert lidar.frame_id == "left/mid360/lidar_link"
        assert lidar.imu_frame_id == "left/mid360/lidar_link/imu_link"
    finally:
        lidar.stop()


def test_a_camera_is_hardware_sending_what_a_real_camera_sends() -> None:
    from dimos.hardware.sensors.camera.module import WebcamModule
    from dimos.packages.sim2.modules.camera.module import SimCamera
    from dimos.packages.sim2.protocols.sim import SimSensor

    assert issubclass(SimCamera, HardwareModule)
    real = {
        name: kind for name, kind in _streams(WebcamModule, direction=Out).items() if name != "tf"
    }
    assert _streams(SimCamera, direction=Out) == {**_streams(SimSensor, direction=Out), **real}


def test_a_camera_looks_down_its_frame_s_x_and_its_camera_info_is_as_wide_as_its_images() -> None:
    from pxr import Sdf, Usd, UsdGeom

    camera = _sensor("camera")
    try:
        usd, config, lens_info = _served_usd(camera), camera.config, camera.lens()
    finally:
        camera.stop()
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    stage = Usd.Stage.Open(layer)
    optics = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Camera)]
    assert len(optics) == 1, "one camera, under the optical frame it looks from"
    assert optics[0].GetParent().GetName() == "camera_optical"
    # A USD camera looks down its -z; this one looks down its frame's +x, as a ROS camera_link does.
    lens = UsdGeom.Camera(optics[0])
    forward = lens.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).TransformDir((0, 0, -1))
    assert tuple(round(axis, 6) for axis in forward) == (1.0, 0.0, 0.0)
    rendered = 2 * math.atan(math.tan(math.radians(config.fovy) / 2) * config.width / config.height)
    assert 2 * math.atan(config.width / 2 / lens_info.K[0]) == pytest.approx(rendered)
    assert lens_info.frame_id == "left/camera_optical"


def test_a_camera_s_housing_collides_but_no_camera_draws_it() -> None:
    # Welded to a static world, its body fuses into the world's, so it could not be hidden from its own lens.
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    camera = _sensor("camera")
    try:
        usd = _served_usd(camera)
    finally:
        camera.stop()
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    stage = Usd.Stage.Open(layer)
    shapes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Gprim)]
    assert shapes, "the camera has a housing"
    for shape in shapes:
        assert shape.HasAPI(UsdPhysics.CollisionAPI)
        # MuJoCo's renderers (and usdcam, which follows them) draw geom groups 0-2 only.
        assert shape.GetAttribute("mjc:group").Get() == 3
