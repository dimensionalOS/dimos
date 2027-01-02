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

import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("av")
pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")

from dimos.real2sim.scenes.pose_fit import propose_pose
from dimos.real2sim.scenes.usd_scene import scene_revision, scene_usd
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.landmarks import CameraView
from dimos.real2sim.survey.video import Clip, VideoFrame, sha256
from dimos.utils.usd_utils.pxr import load_pxr


@pytest.fixture(params=["orient", "rotateZ", "layered_translation"])
def pose_case(tmp_path, request):
    src = tmp_path / "scene.usda"
    src.write_text("""#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world" {
    def Xform "box" {
        double3 xformOp:translate = (0, 0, 2)
        quatf xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
        def Cube "body" (
            prepend apiSchemas = ["PhysicsCollisionAPI"]
        ) {
            double size = 0.1
        }
    }
}
""")
    if request.param == "rotateZ":
        src.write_text(
            src.read_text()
            .replace("quatf xformOp:orient = (1, 0, 0, 0)", "float xformOp:rotateZ = 0")
            .replace("xformOp:orient", "xformOp:rotateZ")
        )
    if request.param == "layered_translation":
        (tmp_path / "body.usda").write_text(
            src.read_text()
            .replace("quatf xformOp:orient = (1, 0, 0, 0)", "")
            .replace(', "xformOp:orient"', "")
        )
        src.write_text("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z"; subLayers = [@body.usda@])
""")
    images = tmp_path / "images"
    images.mkdir()
    views = {}
    frames = []
    for i, x in enumerate((-0.4, 0.1, 0.4)):
        name = f"frame_{i:08d}.jpg"
        views[name] = CameraView(
            center=(x, 0, 0),
            camera_from_world=np.eye(3).tolist(),
            width=640,
            height=480,
            intrinsics=(420.0, 320, 240, 0.05),
        )
        (images / name).write_bytes(bytes([i]))
        frames.append(
            VideoFrame(
                image=name, sha256=sha256(images / name), frame_index=i, timestamp_s=i, sharpness=5
            )
        )
    clip = Clip(
        sha256="b" * 64, frames=tuple(frames), width=640, height=480, rotation_deg=0, requested_hz=1
    )
    (tmp_path / "clip.json").write_text(clip.model_dump_json())
    photos = PhotoSet(
        clip_sha256=sha256(tmp_path / "clip.json"),
        views=views,
        fit=tuple(views)[:2],
        check=tuple(views)[2:],
    )
    cal = tmp_path / "photos.json"
    cal.write_text(photos.model_dump_json())
    tracks = {}
    for i, local in enumerate(
        [(-0.05, -0.05, 0), (0.05, -0.05, 0), (0.05, 0.05, 0), (-0.05, 0.05, 0)]
    ):
        world = Rotation.from_euler("z", 5, degrees=True).apply(local) + np.array([0.03, -0.02, 2])
        tracks[f"p{i}"] = dict(
            local_m=local, pixels={k: views[k].project(world).tolist() for k in photos.fit}
        )
    plan = tmp_path / "plan.json"
    plan.write_text(
        json.dumps(
            dict(
                scene_revision=scene_revision(scene_usd(src).with_hashes()),
                calibration_sha256=sha256(cal),
                prim="/world/box",
                tracks=tracks,
                max_shift_m=0.1,
                max_yaw_deg=15,
            )
        )
    )
    return tmp_path, cal, src, plan, tmp_path / "candidate.usda"


def test_fit_reprojects_raw_distorted_pixels_moves_whole_body_and_preserves_input(pose_case):
    _, _, src, _, out = pose_case
    old = sha256(src)
    report = propose_pose(*pose_case)
    assert report["after_px"] < 1e-4
    assert report["yaw_delta_deg"] == pytest.approx(5, abs=1e-4)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(out))
    assert tuple(
        stage.GetPrimAtPath("/world/box").GetAttribute("xformOp:translate").Get()
    ) == pytest.approx((0.03, -0.02, 2))
    assert stage.GetPrimAtPath("/world/box/body").HasAPI(pxr.UsdPhysics.CollisionAPI)
    transformed = pxr.UsdGeom.Xformable(stage.GetPrimAtPath("/world/box")).GetLocalTransformation()
    assert transformed.TransformDir(pxr.Gf.Vec3d(1, 0, 0))[1] == pytest.approx(
        np.sin(np.deg2rad(5)), abs=1e-5
    )
    assert sha256(src) == old
    assert report["scene_revision"] == scene_revision(scene_usd(out).with_hashes())
    with pytest.raises(FileExistsError):
        propose_pose(*pose_case)


def test_refuse_check_image_before_any_candidate_is_created(pose_case):
    *_, plan, out = pose_case
    data = json.loads(plan.read_text())
    data["tracks"]["p0"]["pixels"]["frame_00000002.jpg"] = [20, 40]
    plan.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="Only fit"):
        propose_pose(*pose_case)
    assert not out.exists()


def test_refuse_correspondences_beyond_allowed_shift(pose_case):
    *_, plan, out = pose_case
    data = json.loads(plan.read_text())
    data["max_shift_m"] = 0.005
    plan.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="bound"):
        propose_pose(*pose_case)
    assert not out.exists()
