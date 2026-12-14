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


"""Check metric optical poses against actually rendered, partially occluded USD."""

from contextlib import ExitStack

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("mujoco._usd")
pytest.importorskip("cv2")

from dimos.evals.environments.lib.scene_rgbd import SceneRGBD
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.fiducial.rgbd import DepthFiducials
from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.mujoco import build_scene
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.utils.usd_utils.pxr import load_pxr


@pytest.mark.self_hosted
def test_eccentric_rgbd_lens_preserves_metric_scale_and_rejects_occlusion() -> None:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    world = pxr.UsdGeom.Xform.Define(stage, "/world").GetPrim()
    stage.SetDefaultPrim(world)
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1)
    pxr.UsdGeom.SetStageUpAxis(stage, pxr.UsdGeom.Tokens.z)
    tag = PrintedTag(marker_id=2, offset_m=(0.50, -0.22, 0.3), size_m=0.15)
    tag.attach(world)
    PrintedTag(marker_id=3, offset_m=(-0.45, 0, 0.3), size_m=0.15).attach(world)
    box = pxr.UsdGeom.Cube.Define(stage, "/world/obstruction")
    box.CreateSizeAttr(0.25)
    box.AddTranslateOp().Set(pxr.Gf.Vec3d(-0.4, 0, 0.52))
    model = build_scene(UsdModel.from_layer(stage.GetRootLayer().ExportToString())).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    view = CameraIntrinsics(
        width=720,
        height=480,
        fx=538,
        fy=512,
        cx=333,
        cy=251,
        distortion=(-0.19, 0.029, 0.002, -0.003, 0.012),
    )
    pose = Registration(
        frame_id="room",
        optical_frame="station",
        origin_m=(0, 0, 1.53),
        rotation_xyzw=(1, 0, 0, 0),
        depth_bias_m=0.004,
    )
    with ExitStack() as stack:
        camera = SceneRGBD(
            stack, model, OpticalNoise(jitter_px=0, depth_sigma_m=0, missing_fraction=0), view, pose
        )
        assert not np.any(model.geom_contype | model.geom_conaffinity)
        detector = DepthFiducials(
            camera.info, pose.transform(), tag.size_m, depth_bias_m=pose.depth_bias_m
        )
        color, depth = camera.capture(data, 1.0)
        seen = detector.measure(color, depth)
        assert set(seen) == {tag.marker_id}
        assert np.allclose(seen[2].position_m, tag.offset_m, atol=0.002)
        assert seen[2].rotation.magnitude() < 0.02
        assert view.matches(camera.info)
        assert CameraIntrinsics.from_info(camera.info) == view
        changed = view.info("station")
        changed.D[0] += 0.01
        assert not view.matches(changed)
        changed.distortion_model = "equidistant"
        with pytest.raises(ValueError, match="plumb_bob"):
            CameraIntrinsics.from_info(changed)
