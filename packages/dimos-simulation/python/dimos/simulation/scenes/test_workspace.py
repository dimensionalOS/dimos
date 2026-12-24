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

from __future__ import annotations

import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
import pytest
from typer.testing import CliRunner

pytest.importorskip("dimos.registry.perception", reason="dimos-perception is not installed")

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from pxr import Gf, Usd, UsdGeom

from dimos.perception.survey.calibration import PhotoSet
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.video import Clip, VideoFrame, sha256
from dimos.simulation.scenes import author, workspace
from dimos.simulation.scenes.package import pack_scene
from dimos.simulation.subcommands.real2sim import app


@pytest.fixture
def work(tmp_path: Path) -> Path:
    survey = tmp_path / "survey"
    capture = survey / "capture"
    (capture / "images").mkdir(parents=True)
    view = CameraView(
        center=(1, 0, 2),
        camera_from_world=((0, 1, 0), (1, 0, 0), (0, 0, -1)),
        intrinsics=(50, 29, 34, 0),
        width=64,
        height=64,
    )
    frames = []
    cameras = {}
    for i in range(3):
        file = capture / "images" / f"frame_{i:08d}.jpg"
        cv2.imwrite(str(file), np.full((64, 64, 3), 50 * i, dtype=np.uint8))
        frames.append(
            VideoFrame(
                image=file.name, sha256=sha256(file), frame_index=i, timestamp_s=i, sharpness=10
            )
        )
        cameras[file.name] = view
    clip = Clip(
        sha256="a" * 64, frames=tuple(frames), width=64, height=64, rotation_deg=0, requested_hz=1
    )
    (capture / "clip.json").write_text(clip.model_dump_json())
    photos = PhotoSet(
        clip_sha256=sha256(capture / "clip.json"),
        views=cameras,
        fit=tuple(cameras)[:2],
        check=(frames[-1].image,),
    )
    (survey / "photos.json").write_text(photos.model_dump_json())
    np.save(survey / "points.npy", np.array([[1.0, 0.0, 0.2], [1, 0.1, 0.2], [1.1, 0.1, 0.2]]))
    root = tmp_path / "work"
    workspace.start_workspace(survey, root, views=1)
    return root


def test_survey_poses_are_directly_usable_by_the_author(work: Path) -> None:
    survey = work.parent / "survey"
    xyz = [0.35, -0.2, 0.6]
    pose = dict(position_m=xyz, yaw_rad=0.1, observations=[])
    (survey / "survey.json").write_text(json.dumps({"alignment": {"objects": {"crate": pose}}}))
    root = work.parent / "aligned"
    workspace.start_workspace(survey, root)
    objects = json.loads((root / "object_poses.json").read_bytes())
    stage = author.new_stage()
    crate = author.transform(stage, "/world/crate", **objects["crate"])
    np.testing.assert_allclose(crate.GetAttribute("xformOp:translate").Get(), xyz)
    assert np.deg2rad(crate.GetAttribute("xformOp:rotateZ").Get()) == pytest.approx(0.1)


def test_exported_pose_includes_parent_motion_and_wraps_yaw(work: Path) -> None:
    stage = author.new_stage()
    author.transform(stage, "/world/group", (1, 0, 1.5), yaw=np.pi / 2)
    author.transform(stage, "/world/group/bin", (0.25, 0, 0), yaw=np.deg2rad(95))
    author.solid_box(stage, "/world/group/bin/base", (0, 0, 0), (1, 1, 0.1), (0.2, 0.3, 0.4))
    archive = work / "scene.usdz"
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    pack_scene(work / "scene.usda", archive)
    item = workspace.SourceObject(
        description="bin", views=("frame_00000000.jpg",), prim="/world/group/bin"
    )
    pose = dict(xyz=[1, 0.25, 0], yaw=np.pi)
    errors = workspace._object_alignment(archive, {"crate": item}, {"crate": pose, "tag": pose})
    assert errors["crate"]["delta_xyz_m"] == pytest.approx([0, 0, 1.5])
    assert errors["crate"]["delta_yaw_rad"] == pytest.approx(np.deg2rad(5))
    assert errors["tag"] == {"prim": None, "fit": pose}


def test_camera_projection_and_fit_only(work: Path) -> None:
    stage = Usd.Stage.Open(str(work / "cameras.usda"))
    cameras = [p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
    assert [p.GetDisplayName() for p in cameras] == ["frame_00000000.jpg", "frame_00000001.jpg"]
    frustum = UsdGeom.Camera(cameras[0]).GetCamera(0).frustum
    ndc = (frustum.ComputeViewMatrix() * frustum.ComputeProjectionMatrix()).Transform(
        Gf.Vec3d(1.2, 0.4, 0)
    )
    assert ((ndc[0] + 1) * 32, (1 - ndc[1]) * 32) == pytest.approx((39, 39))
    assert workspace.Workspace.load(work).views == ("frame_00000000.jpg",)
    # Both fit views are indexed even when only one is graded. Exclude the third check view.
    overview = np.asarray(cv2.imread(str(work / "overview.jpg")))
    assert overview.shape == (360, 768, 3)
    np.testing.assert_allclose(overview[165, [192, 576], 0], [0, 50], atol=2)


def test_inventory_must_cite_registered_fit_observations(work: Path) -> None:
    (work / "inventory.json").write_text(
        json.dumps({"lid": {"description": "lid", "views": ["frame_00000002.jpg"]}})
    )
    with pytest.raises(ValueError, match="lid must cite fit photographs"):
        workspace.review_workspace(work, "initial")
    assert not list((work / "reviews").iterdir())


def test_failed_export_leaves_no_frozen_revision(work: Path) -> None:
    with pytest.raises(FileNotFoundError):
        workspace.review_workspace(work, "initial")
    assert not list((work / "reviews").iterdir())


def test_independent_author_and_reviewer(work: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    events: list[str] = []

    def launch(args: list[str], *, check: bool) -> None:
        assert check and args[1:5] == ["-m", "dimos.cli.entry", "agent", "run"]
        assert args[5:-1] == ["--profile", "general", "--cwd", str(work.resolve())]
        assert (work / "brief.txt").read_text() == "Fixture\n"
        assert str(work.resolve()) in args[-1]
        events.append(args[-1].split()[0])

    def freeze(root: Path, name: str, parent: str | None) -> dict[str, str]:
        assert root == work
        events.append(f"{name} from {parent}")
        frozen = root / "reviews" / name
        frozen.mkdir()
        (frozen / "review.json").write_text(json.dumps({"name": name}))
        return {"name": name}

    monkeypatch.setattr(subprocess, "run", launch)
    monkeypatch.setattr(workspace, "review_workspace", freeze)
    result = CliRunner().invoke(app, ["run", str(work), "--task", "Fixture"])
    assert result.exit_code == 0, result.exception
    assert events == [
        "/skill:real2sim",
        "initial from None",
        "/skill:real2sim-review",
        "refined from initial",
    ]
    events.clear()
    resumed = CliRunner().invoke(app, ["run", str(work), "--task", "Fixture"])
    assert resumed.exit_code == 0
    assert not events
    assert "initial" in resumed.stdout and "refined" in resumed.stdout


@pytest.mark.self_hosted
def test_reviewer_cannot_erase_an_omission_or_replace_the_evaluation(work: Path) -> None:
    stage = author.new_stage()
    author.box(stage, "/world/base", (1, 0, 0), (1, 1, 0.4), None)
    author.box(stage, "/world/solid", (1, 0, 0), (1, 1, 0.4), (0.8, 0.2, 0.1))
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    (work / "build.py").write_text("# original")
    item = {"description": "spool", "views": ["frame_00000001.jpg"], "prim": "/world/spool"}
    (work / "inventory.json").write_text(json.dumps({"spool": item}))
    fit = {"spool": {"position_m": [1, 0, 0.3], "yaw_rad": 0.0}}
    (work.parent / "survey/survey.json").write_text(json.dumps({"alignment": {"objects": fit}}))
    initial = workspace.review_workspace(work, "initial")
    assert initial["missing"] == ["spool"]
    assert "delta_xyz_m" not in initial["object_alignment"]["spool"]
    (work / "inventory.json").write_text("{}")
    (work / "build.py").write_text("# modified")
    author.transform(stage, "/world/spool", (1, 0, 0.3))
    author.box(stage, "/world/spool/solid", (0, 0, 0), (0.35, 0.35, 0.2), (0.1, 0.8, 0.4))
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    refined = workspace.review_workspace(work, "refined", parent="initial")
    assert (work / "reviews/initial/source/build.py").read_text() == "# original"
    assert initial["sha256"] != refined["sha256"]
    assert refined["object_alignment"]["spool"]["delta_xyz_m"] == pytest.approx((0, 0, 0))
    assert refined["delta"]["coverage_changes"]["spool"] == ["missing", "visible"]
    assert refined["coverage"]["spool"]["views"] == ["frame_00000000.jpg"]
    with pytest.raises(FileExistsError):
        workspace.review_workspace(work, "initial")
    (work / "probes/new.json").write_text("{}")
    with pytest.raises(ValueError, match="passage plans"):
        workspace.review_workspace(work, "another", parent="initial")
    (work / "reviews/refined/scene.usdz").write_bytes(b"edited")
    with pytest.raises(ValueError, match="replaced"):
        workspace.audit_workspace(work, "refined", work / "clip.mov", work / "audit")
