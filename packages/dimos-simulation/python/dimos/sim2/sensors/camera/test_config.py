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

import numpy as np
from pydantic import ValidationError
import pytest

from dimos.hardware.hardware_module import hardware_frame_ids, hardware_usd
from dimos.sim2.sensors.camera.config import LOOK_NAMESPACE, USD_CAMERA, CameraConfig, camera_usd
from dimos.sim2.sensors.camera.modules.camera import CameraModuleConfig
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def _frames(mount_axes: str) -> tuple[CameraModuleConfig, dict[str, np.ndarray]]:
    config = CameraModuleConfig(sensor=CameraConfig("front_optical", mount_axes=mount_axes))
    usd = config.usd
    poses = {
        role: usd_frame_pose(usd.usd, path, usd.asset_root)
        for role, path in {"link": "camera/camera_link", **config.tf_frames_local}.items()
    }
    return config, poses


@pytest.mark.parametrize(
    ("mount_axes", "forward", "up"),
    [
        ("world", [1, 0, 0], [0, 0, 1]),
        ("ros", [0, 0, 1], [0, -1, 0]),
        ("usd", [0, 0, -1], [0, 1, 0]),
    ],
)
def test_the_usd_camera_prim_looks_out_along_the_mount_axes_forward(mount_axes, forward, up):
    _, poses = _frames(mount_axes)
    lens, optical = poses[USD_CAMERA][:3, :3], poses["front_optical"][:3, :3]
    # A USD camera looks down its -Z with +Y up; the optical frame looks down +Z with +Y down.
    np.testing.assert_allclose(-lens[:, 2], forward, atol=1e-9)
    np.testing.assert_allclose(lens[:, 1], up, atol=1e-9)
    np.testing.assert_allclose(optical[:, 2], forward, atol=1e-9)
    np.testing.assert_allclose(-optical[:, 1], up, atol=1e-9)


def test_the_camera_prim_is_a_usd_camera_and_its_frames_are_static_tf_edges():
    config, _ = _frames("world")
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(pxr.Sdf.Layer.CreateAnonymous())
    stage.GetRootLayer().ImportFromString(config.usd.usd)
    assert stage.GetPrimAtPath("/" + config.tf_frames_local[USD_CAMERA]).IsA(pxr.UsdGeom.Camera)
    usd = hardware_usd(config.usd, config.tf_frames_local)
    lens, optical = config.tf_frames_local[USD_CAMERA], config.tf_frames_local["front_optical"]
    static = {(edge.parent, edge.child) for edge in usd.static_transforms()}
    assert {("camera/camera_link", lens), (lens, optical)} <= static
    ids = hardware_frame_ids(config.usd, config.tf_frames_local, "robot/front_camera")
    # Stamped as the real driver names the optical frame, under its mount's namespace.
    assert ids["front_optical"] == "robot/front_camera/front_optical"
    assert ids[USD_CAMERA] == "robot/front_camera/usd_camera"


def test_an_off_center_usd_camera_frames_the_principal_point_where_camera_info_does():
    camera = CameraConfig("front_optical", width=320, height=240, fx=200, fy=180, cx=100, cy=150)
    config = CameraModuleConfig(sensor=camera)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(pxr.Sdf.Layer.CreateAnonymous())
    stage.GetRootLayer().ImportFromString(config.usd.usd)
    prim = stage.GetPrimAtPath("/" + config.tf_frames_local[USD_CAMERA])
    # The view window at unit distance, in the camera's +X right, +Y up.
    window = pxr.UsdGeom.Camera(prim).GetCamera(pxr.Usd.TimeCode.Default()).frustum.GetWindow()
    left, bottom = window.GetMin()
    right, top = window.GetMax()
    # Pixel (u, v) is ((u - cx) / fx, -(v - cy) / fy) at unit distance: the image corners are the window's.
    assert left == pytest.approx(-camera.cx / camera.fx)
    assert right == pytest.approx((camera.width - camera.cx) / camera.fx)
    assert top == pytest.approx(camera.cy / camera.fy)
    assert bottom == pytest.approx(-(camera.height - camera.cy) / camera.fy)


@pytest.mark.parametrize("frame_id", ["camera", "camera_link", "front-camera_optical"])
def test_a_frame_id_the_device_cannot_name_is_a_config_error(frame_id):
    with pytest.raises(ValidationError, match="frame_id"):
        CameraModuleConfig(sensor=CameraConfig(frame_id))


@pytest.mark.parametrize("sensor", [{}, {"frame_id": "front_optical", "zoom": 2}])
def test_a_bad_sensor_is_a_config_error(sensor):
    with pytest.raises(ValidationError, match="sensor"):
        CameraModuleConfig(sensor=sensor)


def test_a_missing_sensor_is_a_config_error():
    with pytest.raises(ValidationError, match="sensor"):
        CameraModuleConfig()


def test_distortion_coefficients_must_fit_their_model():
    with pytest.raises(ValueError, match="distortion"):
        CameraConfig("view", distortion_model="equidistant")


def test_a_camera_s_look_settings_are_on_its_usd_camera_prim():
    pxr = load_pxr()
    camera = CameraConfig("view", look=(("contactShadow", 0.0),))
    stage = pxr.Usd.Stage.Open(layer_from(pxr, camera_usd(camera), "camera", None))
    (prim,) = (prim for prim in stage.Traverse() if prim.IsA(pxr.UsdGeom.Camera))
    assert prim.GetAttribute(f"{LOOK_NAMESPACE}contactShadow").Get() == 0


@pytest.mark.parametrize(
    "fields,reason",
    [
        ({"hz": 0}, "intrinsics/rate"),
        ({"fx": float("nan")}, "intrinsics/rate"),
        ({"mount_axes": "sideways"}, "mount_axes"),
        ({"frame_id": USD_CAMERA}, "names the USD Camera prim"),
    ],
)
def test_a_camera_that_cannot_be_drawn_is_refused(fields, reason):
    with pytest.raises(ValueError, match=reason):
        CameraConfig(**{"frame_id": "camera_optical", **fields})
