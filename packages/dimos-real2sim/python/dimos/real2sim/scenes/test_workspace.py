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

from __future__ import annotations

import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
import pytest
from typer.testing import CliRunner

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from pxr import Gf, Usd, UsdGeom

from dimos.real2sim.scenes import author, workspace
from dimos.real2sim.scenes.passage import Passage
from dimos.real2sim.scenes.usd_scene import compile_scene, scene_usd
from dimos.real2sim.subcommands.real2sim import app
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.landmarks import CameraView
from dimos.real2sim.survey.video import Clip, VideoFrame, sha256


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


def test_video_workspace_keeps_the_world_alignment_frozen(work: Path) -> None:
    survey = work.parent / "survey"
    (survey / "points.npy").unlink()
    report = survey / "survey.json"
    source = {
        "photos_sha256": sha256(survey / "photos.json"),
        "points_sha256": None,
        "alignment": {"method": "horizontal marker"},
    }
    report.write_text(json.dumps(source | {"photos_sha256": "0" * 64}))
    root = work.parent / "video"
    with pytest.raises(ValueError, match="Camera set differs"):
        workspace.start_workspace(survey, root)
    report.write_text(json.dumps(source))
    settings = workspace.start_workspace(survey, root)
    assert settings.lidar(root) is None
    report.write_text(json.dumps(source | {"alignment": {"method": "measured landmarks"}}))
    with pytest.raises(ValueError, match="Survey changed"):
        workspace.review_workspace(root, "changed")


def test_workspace_creation_can_be_retried_after_bad_survey(work: Path) -> None:
    survey = work.parent / "survey"
    root = work.parent / "retry"
    report = survey / "survey.json"
    report.write_text("{")
    with pytest.raises(json.JSONDecodeError):
        workspace.start_workspace(survey, root)
    assert not root.exists()
    report.write_text('{"alignment":{}}')
    workspace.start_workspace(survey, root)
    assert (root / "cameras.usda").is_file()
    with pytest.raises(FileExistsError):
        workspace.start_workspace(survey, root)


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


@pytest.mark.self_hosted
def test_review_freezes_measured_physics_for_render_and_release(work: Path) -> None:
    stage = author.new_stage()
    table = author.support(stage, "/world/table", (1, 0, 0), (1, 1), 0.1, (0.3, 0.4, 0.5))
    author.bind_friction(table, "/world/rubber", 0.6)
    item = author.transform(stage, "/world/item", (1, 0, 0.2))
    author.body(item, 0.1, 0, (0.001, 0.001, 0.001))
    author.solid_box(stage, "/world/item/box", (0, 0, 0), (0.1, 0.1, 0.1), (0.8, 0.2, 0.1))
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    plan = Passage(
        subject="/world/item", support="/world/table", waypoints=((1, 0, 0.2), (1, 0, 0.06))
    )
    (work / "probes/drop.json").write_text(plan.model_dump_json())
    physics = work / "measured.usda"
    physics.write_text("""#usda 1.0
over "world" {
    over "rubber" {
        float physics:dynamicFriction = 0.37
    }
    over "item" {
        float physics:mass = 0.25
    }
}
""")
    result = CliRunner().invoke(app, ["review", str(work), "measured", "--physics", str(physics)])
    assert result.exit_code == 0, result.output
    frozen = work / "reviews/measured"
    review = json.loads((frozen / "review.json").read_bytes())
    assert review["physics_sha256"] == sha256(physics)
    assert review["delivery"]["sliding_friction"]["/world/table/top_contact"] == pytest.approx(0.37)
    drop = review["probes"]["drop"]
    assert drop["status"] == "passed"
    assert drop["mass_kg"] == pytest.approx(0.25)
    assert (
        drop["scene_revision"] == review["scene_revision"] == review["delivery"]["scene_revision"]
    )
    physics.unlink()
    model = compile_scene(scene_usd(frozen / "scene.usdz"))
    assert model.geom("/world/table/top_contact").friction[0] == pytest.approx(0.37)


def test_independent_author_and_reviewer(work: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    events: list[str] = []
    measured = work / "measured.usda"
    measured.write_text("#usda 1.0\n")

    def launch(args: list[str], *, check: bool) -> None:
        assert check and args[1:5] == ["-m", "dimos.cli.entry", "agent", "run"]
        assert args[5:-1] == ["--profile", "general", "--cwd", str(work.resolve())]
        assert (work / "brief.txt").read_text() == "Fixture\n"
        events.append(args[-1].split()[0])

    def freeze(root: Path, name: str, parent: str | None, physics: Path) -> dict[str, str]:
        assert root == work
        assert physics == measured
        events.append(f"{name} from {parent}")
        frozen = root / "reviews" / name
        frozen.mkdir()
        record = {"name": name, "physics_sha256": sha256(physics)}
        (frozen / "review.json").write_text(json.dumps(record))
        return record

    monkeypatch.setattr(subprocess, "run", launch)
    monkeypatch.setattr(workspace, "review_workspace", freeze)
    args = ["run", str(work), "--task", "Fixture", "--physics", str(measured)]
    result = CliRunner().invoke(app, args)
    assert result.exit_code == 0, result.exception
    assert events == [
        "/skill:real2sim",
        "initial from None",
        "/skill:real2sim-review",
        "refined from initial",
    ]
    events.clear()
    resumed = CliRunner().invoke(app, args)
    assert resumed.exit_code == 0
    assert not events
    assert "initial" in resumed.stdout and "refined" in resumed.stdout
    measured.write_text('#usda 1.0\nover "world" {}\n')
    changed = CliRunner().invoke(app, args)
    assert changed.exit_code != 0
    assert "different physics" in changed.output


@pytest.mark.self_hosted
def test_reviewer_cannot_erase_an_omission_or_replace_the_evaluation(work: Path) -> None:
    stage = author.new_stage()
    author.box(stage, "/world/base", (1, 0, 0), (1, 1, 0.4), None)
    author.box(stage, "/world/solid", (1, 0, 0), (1, 1, 0.4), (0.8, 0.2, 0.1))
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    (work / "build.py").write_text("# original")
    item = {"description": "spool", "views": ["frame_00000001.jpg"], "prim": "/world/spool"}
    (work / "inventory.json").write_text(json.dumps({"spool": item}))
    initial = workspace.review_workspace(work, "initial")
    assert initial["missing"] == ["spool"]
    (work / "inventory.json").write_text("{}")
    (work / "build.py").write_text("# modified")
    author.box(stage, "/world/spool/solid", (1, 0, 0.3), (0.35, 0.35, 0.2), (0.1, 0.8, 0.4))
    stage.GetRootLayer().Export(str(work / "scene.usda"))
    refined = workspace.review_workspace(work, "refined", parent="initial")
    assert (work / "reviews/initial/source/build.py").read_text() == "# original"
    assert initial["sha256"] != refined["sha256"]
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


@pytest.mark.self_hosted
def test_compare_revisions_renders_the_same_reserved_pose_in_order(work: Path) -> None:
    survey = work.parent / "survey"
    scenes = []
    for name, paint in [("initial", 0.1), ("refined", 0.7)]:
        stage = author.new_stage()
        author.box(stage, "/world/table", (1, 0, 0), (1, 1, 0.1), None)
        author.box(stage, "/world/top", (1, 0, 0.1), (1, 1, 0.1), (paint, paint, paint))
        path = work / f"{name}.usda"
        stage.GetRootLayer().Export(str(path))
        scenes.append(path)
    output = work / "comparison"
    result = CliRunner().invoke(
        app,
        [
            "compare",
            str(survey / "capture"),
            str(survey / "photos.json"),
            str(scenes[0]),
            str(output),
            "--also",
            str(scenes[1]),
            "--check",
        ],
    )
    assert result.exit_code == 0, result.exception
    report = json.loads((output / "revisions.json").read_bytes())
    assert report == json.loads(result.stdout)
    assert report["split"] == "check"
    assert report["views"] == ["frame_00000002.jpg"]
    first, last = report["revisions"]
    assert [first["file"], last["file"]] == ["initial.usda", "refined.usda"]
    assert first["scene_revision"] != last["scene_revision"]
    assert first["mean_rgb_mae"] != last["mean_rgb_mae"]
    assert "refined.usda" in (output / "index.html").read_text()
    for i, revision in enumerate(report["revisions"]):
        scores = json.loads((output / str(i) / "scores.json").read_bytes())
        assert revision["view_rgb_mae"] == {"frame_00000002.jpg": scores["mean_rgb_mae"]}
        assert scores["calibration_sha256"] == report["calibration_sha256"]
