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


"""The same reviewed phone survey must work for people, agents and the simulator."""

import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from typer.testing import CliRunner

pytest.importorskip("av")
from dimos.cli.commands.real2sim import real2sim_app
from dimos.perception.survey.landmarks import CameraView, Reconstruction, Review
from dimos.perception.survey.planes import Draft, Patch
from dimos.perception.survey.room import RoomPlan, fit_room, refine_room
from dimos.perception.survey.video import Clip, VideoFrame, sha256


@pytest.fixture
def plan(tmp_path: Path) -> RoomPlan:
    frames = []
    views = {}
    (tmp_path / "images").mkdir()
    for i, x in enumerate(np.linspace(-0.8, 0.8, 8)):
        name = f"frame_{i:08d}.jpg"
        views[name] = CameraView(
            center=(x, -3, 2.4),
            camera_from_world=((1, 0, 0), (0, -0.6, -0.8), (0, 0.8, -0.6)),
            intrinsics=(340, 320, 240, 0.03),
            width=640,
            height=480,
        )
        image = tmp_path / "images" / name
        assert cv2.imwrite(str(image), np.full((480, 640, 3), 177 + i, np.uint8))
        frames.append(
            VideoFrame(
                image=name, sha256=sha256(image), frame_index=i, timestamp_s=i / 4, sharpness=0
            )
        )
    clip = Clip(
        sha256="b" * 64, frames=tuple(frames), width=640, height=480, rotation_deg=0, requested_hz=4
    )
    (tmp_path / "clip.json").write_text(clip.model_dump_json())
    model = Reconstruction(
        video_sha256=clip.sha256,
        clip_sha256=sha256(tmp_path / "clip.json"),
        colmap="test",
        model_id=0,
        total_views=8,
        points=1000,
        rms_point_error_px=0.2,
        views=views,
    )
    (tmp_path / "cameras.json").write_text(model.model_dump_json())
    tracks = tmp_path / "sparse/0/points3D.bin"
    tracks.parent.mkdir(parents=True)
    tracks.write_bytes(b"fixture")
    floor = Patch(kind="floor", center=(0, 0, 0), span=(5, 4), yaw=0, rms=0, tracks=400)
    reserved = tuple(sorted(views)[1::3])
    draft = Draft(
        camera_sha256=sha256(tmp_path / "cameras.json"),
        points_sha256=sha256(tracks),
        origin=(0, 0, 0),
        axes=np.eye(3).tolist(),
        tracks=1000,
        unassigned=600,
        patches={"floor": floor},
        check_images=reserved,
    )
    (tmp_path / "draft.json").write_text(draft.model_dump_json())
    observations = {}
    checks = {key: {} for key in reserved}
    entities = {}
    for name, x, z, w, d, yaw in (
        ("desk", -0.9, 0.75, 1, 0.7, 0),
        ("counter", 0.9, 0.8, 1.1, 0.85, 0),
        ("box", -0.9, 0.98, 0.3, 0.2, 0.17),
    ):
        patch = Patch(
            kind="horizontal", center=(x, 0.25, z), span=(w, d), yaw=yaw, tracks=40, rms=0
        )
        corners = [f"{name}_{i}" for i in range(4)]
        entities[name] = {"corners": corners}
        for key, xyz in zip(corners, patch.corners(), strict=True):
            pixels = {image: view.project(xyz).tolist() for image, view in views.items()}
            for image in reserved:
                checks[image][key] = pixels.pop(image)
            observations[key] = pixels
    entities["box"].update(mass_kg=0.65, support="desk")
    review = Review.model_validate(
        dict(
            camera_sha256=draft.camera_sha256,
            observations=observations,
            image_checks=checks,
            references=[dict(start="desk_0", end="desk_1", length_m=1.0, source="tape")],
            checks=[dict(start="counter_1", end="counter_2", length_m=0.85, source="independent")],
        )
    )
    (tmp_path / "review.json").write_text(review.model_dump_json())
    return RoomPlan.model_validate(
        dict(
            draft_sha256=sha256(tmp_path / "draft.json"),
            review_sha256=sha256(tmp_path / "review.json"),
            entities=entities,
            roles=dict(
                item="box",
                item_name="Parcel",
                source="desk",
                source_name="Pickup desk",
                destination="counter",
            ),
            approach_xy_m=[[-0.9, -1], [0.9, -1]],
            envelope_m=[0.4, 0.4, 1.4],
            uncertainty_m=0.02,
            assumptions="Solid boxes on a reviewed clear route",
            omissions=["Texture and hidden surfaces"],
        )
    )


def test_training_refit_is_unscaled_and_refuses_reserved_images(
    tmp_path: Path, plan: RoomPlan
) -> None:
    evidence = json.loads((tmp_path / "review.json").read_text())
    path = tmp_path / "edits.json"
    changes = {k: evidence[k] for k in ("camera_sha256", "observations")}
    path.write_text(json.dumps(changes))
    errors = refine_room(tmp_path, path, tmp_path / "iteration")
    assert set(errors) == {"box", "desk", "counter"}
    assert max(error for _, error in errors.values()) < 1.0e-6
    frame = next(iter(evidence["image_checks"]))
    changes["observations"]["desk_0"][frame] = [30, 40]
    path.write_text(json.dumps(changes))
    with pytest.raises(ValueError, match="reserved images"):
        refine_room(tmp_path, path, tmp_path / "invalid")


def test_file_changes_and_missing_measurements_abort_export(tmp_path: Path, plan: RoomPlan) -> None:
    (tmp_path / "review.json").unlink()
    with pytest.raises(ValueError, match="Unscaled draft"):
        fit_room(tmp_path, plan, tmp_path / "missing")
    (tmp_path / "review.json").write_text("{}")
    with pytest.raises(ValueError, match="different draft or review"):
        fit_room(tmp_path, plan, tmp_path / "stale")
    next((tmp_path / "images").iterdir()).write_bytes(b"altered")
    with pytest.raises(ValueError, match="changed after"):
        fit_room(tmp_path, plan, tmp_path / "changed")


def test_refuse_missing_or_reused_check_corners(tmp_path: Path, plan: RoomPlan) -> None:
    path = tmp_path / "review.json"
    data = json.loads(path.read_text())
    for marks in data["image_checks"].values():
        del marks["desk_0"]
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="reserved corner checks for desk"):
        fit_room(
            tmp_path,
            plan.model_copy(update={"review_sha256": sha256(path)}),
            tmp_path / "incomplete",
        )


@pytest.mark.self_hosted
def test_compare_exported_room_uses_reserved_photos(tmp_path: Path, plan: RoomPlan) -> None:
    pytest.importorskip("mujoco._usd")
    pytest.importorskip("pxr")
    plan_path = tmp_path / "plan.json"
    plan_path.write_text(plan.model_dump_json())
    runner = CliRunner()
    target = tmp_path / "world"
    exported = runner.invoke(
        real2sim_app, ["export", str(tmp_path), str(plan_path), str(target)], catch_exceptions=False
    )
    assert exported.exit_code == 0, exported.output
    output = tmp_path / "compared"
    args = [
        "compare",
        str(tmp_path),
        str(target / "room.json"),
        str(target / "scene.usda"),
        str(output),
        "--check",
    ]
    reviewed = runner.invoke(real2sim_app, args, catch_exceptions=False)
    assert reviewed.exit_code == 0, reviewed.output
    results = json.loads((output / "scores.json").read_text())
    assert results["split"] == "check"
    assert set(results["views"]) == set(
        Draft.model_validate_json((tmp_path / "draft.json").read_bytes()).check_images
    )
    for name in results["views"]:
        assert (output / f"{name}.sim.png").stat().st_size > 0
        assert np.load(output / f"{name}.depth.npy").shape == (480, 640)
    (tmp_path / "cameras.json").write_text((tmp_path / "cameras.json").read_text() + " ")
    rejected = runner.invoke(real2sim_app, args)
    assert rejected.exit_code != 0
    assert "camera revision disagree" in rejected.output


def test_export_verify_and_detect_changed_collider(tmp_path: Path, plan: RoomPlan) -> None:
    pytest.importorskip("mujoco._usd")
    pytest.importorskip("pxr")
    plan_path = tmp_path / "plan.json"
    plan_path.write_text(plan.model_dump_json())
    runner = CliRunner()
    target = tmp_path / "world"
    exported = runner.invoke(
        real2sim_app, ["export", str(tmp_path), str(plan_path), str(target)], catch_exceptions=False
    )
    assert exported.exit_code == 0, exported.output
    revision = json.loads(exported.stdout)["revision"]
    report = json.loads((target / "report.json").read_text())
    assert report["settling_drift_m"]["box"] < 0.005
    assert report["worst_landing_error_m"] < 0.005
    assert all(v["box"] > 0 for v in report["visible_pixels"].values())
    args = ["verify", str(target), revision]
    assert runner.invoke(real2sim_app, args).exit_code == 0
    (target / "scene.usda").write_text("#usda 1.0")
    changed = runner.invoke(real2sim_app, args)
    assert changed.exit_code != 0
    assert "Changed scene.usda" in changed.output


@pytest.mark.parametrize(
    "route",
    [
        ((-1.8, 0.25), (1.8, 0.25)),  # Endpoints clear but the swept body crosses both benches.
        ((-1.0, -0.407), (1.0, -0.407)),  # Within the uncertainty margin at the desk edge.
    ],
)
def test_blocked_or_uncertain_corridors_cannot_publish(
    tmp_path: Path, plan: RoomPlan, route
) -> None:
    pytest.importorskip("mujoco._usd")
    simulation = pytest.importorskip("dimos.simulation.scenes.survey")
    target = tmp_path / "blocked"
    room = fit_room(tmp_path, plan.model_copy(update={"approach_xy_m": route}), target)
    with pytest.raises(ValueError, match="approach"):
        simulation.export_room(room, target)
    assert not (target / "report.json").exists()
    assert not (target / "scene.usda").exists()


def test_pinned_mount_accepts_a_fitting_model_and_refuses_an_oversize_one(
    tmp_path: Path, plan: RoomPlan
) -> None:
    pytest.importorskip("mujoco._usd")
    simulation = pytest.importorskip("dimos.simulation.scenes.survey")
    runtime = pytest.importorskip("dimos.simulation.scenes.surveyed_room")
    description = pytest.importorskip("dimos.sim2.description")
    scene = pytest.importorskip("dimos.sim2.scene")
    layers = pytest.importorskip("dimos.utils.usd_utils.layers")
    output = tmp_path / "mounted"
    reviewed = plan.model_copy(update={"envelope_m": (0.82, 0.46, 1.35)})
    room = fit_room(tmp_path, reviewed, output)
    simulation.export_room(room, output)
    with pytest.raises(ValueError, match="Different room revision"):
        runtime.load_room(output, "0" * 64)
    revision = sha256(output / "report.json")
    config = runtime.load_room(output, revision)
    frame = runtime.SurveyedRoom.mounts.main.frame
    toy = scene.UsdModel.from_file(scene.TOY)
    fitting = layers.usd_under_namespace(toy.usd.replace("(9, 9, 9)", "(0,0,.12)"), frame)
    world = description.compose_usds([(config.usd.usd, None), (fitting, frame)])
    assert f"{frame}/{toy.root_link}" in world.frame_names()
    misplaced = layers.usd_under_namespace(toy.usd, frame)
    with pytest.raises(ValueError, match="too big for the spawn"):
        description.compose_usds([(config.usd.usd, None), (misplaced, frame)])
    occupancy = simulation.OccupancyGrid.lcm_decode((output / "occupancy.lcm").read_bytes())
    assert occupancy.frame_id == "world"
    assert set(np.unique(occupancy.grid)) == {-1, 0, 100}
    (output / "occupancy.lcm").write_bytes(b"edited")
    with pytest.raises(ValueError, match="Changed occupancy"):
        runtime.load_room(output, revision)


@pytest.mark.self_hosted
def test_g1_must_fit_with_its_grippers_and_sensors(tmp_path: Path, plan: RoomPlan) -> None:
    simulation = pytest.importorskip("dimos.simulation.scenes.survey")
    runner = CliRunner()
    for width in (0.50, 0.8):
        output = tmp_path / f"g1-{width}"
        spec = plan.model_copy(update={"envelope_m": (0.8, width, 1.52)})
        simulation.export_room(fit_room(tmp_path, spec, output), output)
        revision = sha256(output / "report.json")
        result = runner.invoke(
            real2sim_app,
            ["verify", str(output), revision, "--g1"],
            catch_exceptions=False,
        )
        if width == 0.50:
            assert result.exit_code != 0
            assert "attachments" in result.output
        else:
            assert result.exit_code == 0, result.output
            report = json.loads(result.stdout.splitlines()[-1])["g1_spawn"]
            assert report["parts"].count("Dex1Sim") == 2
            assert "LivoxSim" in report["parts"] and report["parts"].count("SimCamera") == 3
            assert report["pelvis_m"][:2] == pytest.approx(plan.approach_xy_m[0])
