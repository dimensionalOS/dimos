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
from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

pytest.importorskip("mujoco")

from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera, RealSenseCameraConfig
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.protocol.rpc.spec import RPCSpec
from dimos.robot.unitree.g1.body_sim import G1_TORSO, G1BodySim
from dimos.robot.unitree.g1.hiking_depth import (
    HikingDepthRenderer,
    hiking_depth,
    hiking_real_camera,
    hiking_sim_camera,
)
from dimos.sim2.description import compose_usds
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.module import SimDepthCameraModule
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def test_usd_frustum_is_the_lower_half_of_the_sensor() -> None:
    pytest.importorskip("pxr")
    (atom,) = hiking_sim_camera("camera").blueprints
    pxr = load_pxr()
    layer = layer_from(pxr, atom.kwargs["usd"].usd, "Hiking camera", None)
    stage = pxr.Usd.Stage.Open(layer)
    path = "/" + atom.kwargs["tf_frames_local"]["camera_optical"] + "/optics"
    window = pxr.UsdGeom.Camera(stage.GetPrimAtPath(path)).GetCamera().frustum.window
    sensor = atom.kwargs["sensor"]
    np.testing.assert_allclose(window.min, [-sensor.cx / sensor.fx, -sensor.height / sensor.fy])
    np.testing.assert_allclose(window.max, [sensor.cx / sensor.fx, 0.0])


def test_realsense_uses_native_depth_profile() -> None:
    blueprint = hiking_real_camera()
    (camera,) = blueprint.blueprints
    assert camera.module is RealSenseCamera
    assert camera.kwargs["frame_id"] == "camera"
    assert (camera.kwargs["width"], camera.kwargs["height"], camera.kwargs["fps"]) == (480, 270, 60)
    assert camera.kwargs["enable_depth"]
    assert not camera.kwargs["enable_color"]
    assert not camera.kwargs["align_depth_to_color"]
    assert blueprint.remapping_map[("realsensecamera", "imu")] == "head_camera_imu"
    cfg = RealSenseCameraConfig(**camera.kwargs).to_config_dict()
    assert cfg["require_metric_depth"] and not cfg["require_metric_rgbd"]
    assert not RealSenseCameraConfig().to_config_dict()["require_metric_depth"]


def test_hiking_matches_d435_crop_and_units_without_retiming() -> None:
    full = (300 + np.arange(270 * 480).reshape(270, 480) % 2000).astype(np.uint16)
    image = Image.from_numpy(
        full, ImageFormat.DEPTH16, frame_id="camera_depth_optical_frame", ts=12.25
    )
    # Independent nearest-neighbour indices in the native 480x270 image.
    rows = (np.arange(18, 36) * 7.5).astype(int)
    cols = (np.arange(16, 48) * 7.5).astype(int)
    crop = full[rows[:, None], cols].astype(np.float32) / 1000
    expected = cv2.GaussianBlur(crop, (3, 3), 1) / 2.5
    output = hiking_depth(image)
    assert image.ts == 12.25
    assert output.shape == (18, 32) and output.dtype == np.float32
    np.testing.assert_allclose(output, expected, atol=1e-6)
    simulated = Image.from_numpy(crop, ImageFormat.DEPTH)
    np.testing.assert_allclose(hiking_depth(simulated), output, atol=1e-6)


def test_hiking_inpaints_blind_pixels_without_altering_source() -> None:
    z = np.full((36, 64), 1.25, dtype=np.float32)
    z[24, 20:24] = [0, 0.1, np.nan, np.inf]
    original = z.copy()
    image = Image.from_numpy(z, ImageFormat.DEPTH)
    np.testing.assert_allclose(hiking_depth(image), 0.5, atol=1e-5)
    np.testing.assert_equal(z, original)
    z.fill(4)
    np.testing.assert_equal(hiking_depth(image), 1.0)


def test_hiking_rejects_blind_camera_unknown_units_or_unexpected_crop() -> None:
    with pytest.raises(ValueError, match="no usable pixels"):
        hiking_depth(Image.from_numpy(np.zeros((18, 32), np.float32), ImageFormat.DEPTH))
    with pytest.raises(ValueError, match="Z16"):
        hiking_depth(Image.from_numpy(np.ones((18, 32), np.uint16), ImageFormat.GRAY16))
    with pytest.raises(ValueError, match="shape"):
        hiking_depth(Image.from_numpy(np.ones((480, 640), np.float32), ImageFormat.DEPTH))


class _LocalRPC(Mock, RPCSpec):
    """Keep simulated device construction local."""


@pytest.mark.self_hosted
def test_g1_mounted_lens_sees_optical_floor_depth_not_its_housing() -> None:
    pytest.importorskip("pxr")
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    path = Path(__file__).parents[3] / "sim2/mujoco/assets/scene.usda"
    root = path.read_text().replace(
        'def Scope "Geometry"', 'def Xform "g1" {}\n    def Scope "Geometry"', 1
    )
    with ExitStack() as stack:
        body = G1BodySim(
            attached_to="g1",
            instance_name="scene/g1/G1BodySim",
            kp=(2.0,) * 29,
            kd=(1.0,) * 29,
            rpc_transport=_LocalRPC,
        )
        stack.callback(body.stop)
        (atom,) = hiking_sim_camera(body.mounts.camera.name).blueprints
        camera = SimDepthCameraModule(
            instance_name="scene/g1/camera/simdepthcameramodule",
            rpc_transport=_LocalRPC,
            **atom.kwargs,
        )
        stack.callback(camera.stop)
        config = camera.camera_config(camera.config.renderer_name)
        world = compose_usds(
            [
                (root, None),
                (body.local_usd(), body.attached_to()),
                (camera.local_usd(), camera.attached_to()),
            ]
        )
        backend = MujocoBackend(world, [body.simulated_robot()])
        stack.callback(backend.close)
        lens = HikingDepthRenderer()
        stack.callback(lens.close)
        lens.load(world, (config,))
        _, depth = lens.render(backend.frame(), (config.frame_id,))[config.frame_id]
        assert depth.shape == (18, 32) and depth.dtype == np.float32
        data = lens.raycaster.geometry.data
        origin = data.site_xpos[lens.site]
        optical = data.site_xmat[lens.site].reshape(3, 3)
        torso = data.body(f"scene/g1/{G1_TORSO}")
        inv = torso.xmat.reshape(3, 3).T
        np.testing.assert_allclose(
            inv @ (origin - torso.xpos), [0.048798866, 0.015, 0.437802994], atol=1e-6
        )
        np.testing.assert_allclose(
            inv @ optical[:, 2], [0.66853966, 0.00355577, -0.74366799], atol=1e-6
        )
        # Intersect unnormalised rays with the Z=0 floor at their optical depth.
        focal = 18 / math.tan(math.radians(29))
        for row in (0, 8, 16):
            dz = optical[2] @ np.array([0.5 / focal, (row + 0.5) / focal, 1.0])
            assert depth[row, 16] == pytest.approx(-origin[2] / dz, abs=1e-5)
