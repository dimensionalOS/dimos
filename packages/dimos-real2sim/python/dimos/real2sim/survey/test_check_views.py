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

"""Run the installed optional feature extractor, PnP and metric transformation."""

from concurrent.futures import ProcessPoolExecutor
from contextlib import closing
from importlib.util import find_spec
import json
from pathlib import Path
import sqlite3

import cv2
import numpy as np
import pytest

av = pytest.importorskip("av")

from dimos.real2sim.survey.alignment import Alignment
from dimos.real2sim.survey.calibration import Anchors, PhotoSet, measure_markers
from dimos.real2sim.survey.check_views import _localize, _neighbors, _pose, _track, check_views
from dimos.real2sim.survey.demo_tagged import fixture
from dimos.real2sim.survey.prepare import Calibration, prepare
from dimos.real2sim.survey.registration import CameraIntrinsics
from dimos.real2sim.survey.video import load_colmap, sha256

if find_spec("pycolmap") is None:
    pytest.skip("No pycolmap wheel on this platform", allow_module_level=True)


def test_fit_references_bracket_the_query_even_when_the_thumbnails_disagree() -> None:
    times = np.array([0.0, 0.1, 0.2, 0.4, 0.7])
    distance = np.array([1.0, 2.0, 9.0, 8.0, 0.0])
    adjacent, refs = _neighbors(times, 0.35, distance, 4)
    assert adjacent == [3, 2]
    assert refs == [3, 2, 4, 0]
    assert _neighbors(times, 0.35, distance, 1) == ([3], [3])
    assert _neighbors(times, 0.8, distance, 2) == ([4], [4, 0])


@pytest.mark.parametrize(("total", "visible"), [(4, 4), (160, 32)])
def test_a_minimal_pnp_fit_or_points_behind_the_lens_do_not_register(
    colmap_worker: ProcessPoolExecutor, total: int, visible: int
) -> None:
    colmap_worker.submit(_pose_support, total, visible).result()


def _pose_support(total: int, visible: int) -> None:
    pc = load_colmap()
    camera = pc.Camera.create_from_model_name(1, "SIMPLE_RADIAL", 750.0, 1152, 768)
    xyz = np.random.default_rng(42).uniform([-1, -1, 3], [1, 1, 6], size=(total, 3))
    xy = camera.img_from_cam(xyz)
    # Reflected points have identical image coordinates but negative depth.
    xyz[visible:] *= -1
    view, report = _pose(pc, camera, xy, xyz, descriptors_matched=visible // 2)
    assert view is None
    assert report["status"] == "unregistered"
    assert report["inliers"] == report["mapper_inliers"] == visible
    assert report["mapper_inlier_ratio"] == pytest.approx(visible / total)
    assert report["mapper_inliers_by_source"] == {"sift": visible // 2, "flow": visible // 2}
    assert f"{visible}/{total}" in report["reason"]
    assert "support" in report["reason"]


def test_tracked_fit_landmarks_recover_a_known_camera_displacement(
    colmap_worker: ProcessPoolExecutor, tmp_path: Path
) -> None:
    colmap_worker.submit(_tracked_displacement, tmp_path).result()


def _tracked_displacement(tmp_path: Path) -> None:
    pc = load_colmap()
    camera = pc.Camera.create_from_model_name(1, "SIMPLE_RADIAL", 800.0, 960, 640)
    # A frontoparallel textured plane at 4 m. Moving the lens left by 4 cm
    # translates each image point eight pixels right.
    texture = np.random.default_rng(17).integers(0, 256, (640, 960), dtype=np.uint8)
    source, target = tmp_path / "source.jpg", tmp_path / "target.jpg"
    assert cv2.imwrite(str(source), texture)
    assert cv2.imwrite(str(target), np.roll(texture, 8, axis=1))
    xy = np.mgrid[160:801:80, 120:521:80].reshape(2, -1).T.astype(float)
    xyz = np.column_stack(((xy - [480, 320]) / 200, np.full(len(xy), 4.0)))
    points = pc.Point2DList([pc.Point2D(p, i) for i, p in enumerate(xy)])
    reference = pc.Image(name=source.name, camera_id=1, image_id=1, points2D=points)
    reference.camera = camera
    query = np.asarray(cv2.imread(str(target), cv2.IMREAD_REDUCED_GRAYSCALE_4), dtype=np.uint8)
    matches = _track(reference, source, query)
    view, report = _pose(pc, camera, np.array(list(matches.values())), xyz[list(matches)])
    assert report["status"] == "registered"
    assert view is not None
    np.testing.assert_allclose(view.center, [-0.04, 0, 0], atol=0.005)


def test_sift_and_flow_count_each_source_pixel_once(
    colmap_worker: ProcessPoolExecutor, tmp_path: Path
) -> None:
    colmap_worker.submit(_feature_votes, tmp_path).result()


def _feature_votes(tmp_path: Path) -> None:
    pc = load_colmap()
    # Flow lands a fraction of a pixel away from the SIFT match in the query.
    texture = np.random.default_rng(42).integers(0, 256, (320, 400), dtype=np.uint8)
    source, query = tmp_path / "source.jpg", tmp_path / "query.jpg"
    assert cv2.imwrite(str(source), texture)
    assert cv2.imwrite(str(query), np.roll(texture, 8, axis=1))
    extractor = pc.FeatureExtractor.create(device=pc.Device.cpu)
    keys, descriptors = extractor.extract_from_uint8_array(
        cv2.imread(str(source), cv2.IMREAD_GRAYSCALE)
    )
    locations: dict[tuple[float, float], list[int]] = {}
    for i, key in enumerate(keys):
        if 60 < key.x < 340 and 60 < key.y < 260:
            locations.setdefault((key.x, key.y), []).append(i)

    # Assign different 3D IDs to the two orientations at each of 18 locations.
    pairs = [indices for indices in locations.values() if len(indices) == 2][:18]
    model = pc.Reconstruction()
    points = pc.Point2DList()
    for pair in pairs:
        for i in pair:
            x, y = keys[i].x, keys[i].y
            xyz = np.array([(x - 200) / 100, (y - 160) / 100, 4.0])
            points.append(pc.Point2D([x, y], model.add_point3D(xyz, pc.Track())))
    reference = pc.Image(name=source.name, camera_id=1, image_id=1, points2D=points)
    camera = pc.Camera.create_from_model_name(1, "SIMPLE_RADIAL", 400.0, 400, 320)
    reference.camera = camera
    features = descriptors.data[np.ravel(pairs)]
    with closing(sqlite3.connect(":memory:")) as db:
        db.execute("CREATE TABLE descriptors (image_id, rows, cols, data)")
        db.execute(
            "INSERT INTO descriptors VALUES (1, ?, ?, ?)", (*features.shape, features.tobytes())
        )
        view, report = _localize(
            pc,
            query,
            [reference],
            [reference],
            tmp_path,
            model,
            db,
            extractor,
            cv2.BFMatcher(cv2.NORM_L2),
        )

    assert report["matches"] == 18
    assert view is None


@pytest.mark.self_hosted
def test_exclude_and_localize_without_updating_the_fit(
    colmap_worker: ProcessPoolExecutor, tmp_path: Path
) -> None:
    colmap_worker.submit(_frozen_survey, tmp_path).result()


def _frozen_survey(tmp_path: Path) -> None:
    folder = tmp_path / "inputs"
    fixture(folder, tmp_path / "truth.json", seed=62015)
    # Include a reserved view with no image evidence alongside two real queries.
    movie = folder / "queries.mkv"
    with av.open(str(folder / "walk.mp4")) as source, av.open(str(movie), "w") as stream:
        channel = stream.add_stream("ffv1", rate=4)
        channel.width, channel.height = 1152, 768
        channel.pix_fmt = "yuv420p"
        for frame in source.decode(video=0):
            stream.mux(channel.encode(frame))
        blank = av.VideoFrame.from_ndarray(np.zeros((768, 1152), dtype=np.uint8), format="gray")
        stream.mux(channel.encode(blank))
        stream.mux(channel.encode())
    fit = tmp_path / "fit"
    # Known rigid tag registration. Use no range information to locate held-out views.
    scan = folder / "points.npy"
    np.save(scan, np.array([[0, 0, 0], [1, 0, 0]], dtype=np.float32))
    lens = CameraIntrinsics(width=1152, height=768, fx=1010, fy=1010, cx=575.5, cy=383.5)
    plan = Calibration(
        intrinsics=lens,
        anchors=Anchors.model_validate_json((folder / "anchors.json").read_bytes()),
        lidar_from_tag=Alignment(rotation_xyzw=(0, 0, 0, 1), translation_m=(0, 0, 0)),
    )
    photos = prepare(movie, scan, fit, hz=4, calibration=plan, exclude=((9, 10), (20, 20)))
    assert {v.intrinsics for v in photos.views.values()} == {(1010.0, 576.0, 384.0, 0.0)}
    assert plan.anchors is not None
    square = measure_markers(fit / "capture", photos, plan.anchors.family, (plan.anchors.verify,))
    assert np.mean(square[plan.anchors.verify].sides_m) == pytest.approx(0.14, abs=0.003)
    other = plan.model_copy(update={"intrinsics": lens.model_copy(update={"cx": 600.0})})
    with pytest.raises(ValueError, match="Different intrinsics"):
        prepare(fit / "capture", scan, tmp_path / "repeat", calibration=other)
    query = tmp_path / "review"
    frozen = {p: sha256(p) for p in fit.rglob("*") if p.is_file()}
    result = check_views(movie, fit, query)
    assert (result["registered"], result["requested"]) == (2, 3)
    failure = result["views"]["frame_00000020.jpg"]
    assert failure["status"] == "unregistered"
    assert failure["matches"] == 0
    assert failure["sharpness"] == 0
    assert failure["reason"] == "Too few correspondences for PnP"
    assert all(sha256(path) == digest for path, digest in frozen.items())
    name = query / "photos.json"
    reviewed = PhotoSet.load(query / "capture", name)
    reviewed.frames(query / "capture")
    assert {v.intrinsics for v in reviewed.views.values()} == {(1010.0, 576.0, 384.0, 0.0)}
    assert reviewed.check == ("frame_00000009.jpg", "frame_00000010.jpg")
    assert set(reviewed.check).isdisjoint(photos.views)
    assert {k: reviewed.views[k] for k in photos.fit} == photos.views
    for index, key in enumerate(reviewed.check, 9):
        t = np.linspace(-1, 1, 20)[index]
        expected = [0.5 + 1.12 * t, -0.9 + 0.38 * t * t, 1.85 + 0.22 * np.cos(5 * t)]
        np.testing.assert_allclose(reviewed.views[key].center, expected, atol=0.03)
    assert json.loads((query / "registration.json").read_bytes())["photos_sha256"] == sha256(name)

    # The same walk can be frozen with just its marker measurements. The
    # rejected frame used to be the first temporal neighbor of frame 9.
    phone = tmp_path / "phone"
    rejected = "frame_00000008.jpg"
    calibration = Calibration(anchors=plan.anchors, reject_views={rejected: "bad pose"})
    prepared = prepare(fit / "capture", None, phone, calibration=calibration)
    assert rejected in photos.fit and rejected not in prepared.views
    assert not (phone / "points.npy").exists()
    result = check_views(movie, phone, tmp_path / "held", capture=fit / "capture")
    assert (result["registered"], result["requested"]) == (2, 3)
    assert result["fit_references"] == len(photos.fit) - 1
    assert result["rejected_references"] == [rejected]
    item = result["views"]["frame_00000009.jpg"]
    assert sum(item["mapper_inliers_by_source"].values()) == item["mapper_inliers"]
    assert item["adjacent_shared_tracks"] > 0
    assert set(item["adjacent"]) == {"frame_00000007.jpg", "frame_00000011.jpg"}
    for row in result["views"].values():
        assert set(row["references"]) <= set(prepared.fit)
        assert row["matches"] == row["descriptors_matched"] + row["tracked"]
        evidence = row["reference_matches"]
        assert row["tracked"] == sum(evidence[n]["flow_added"] for n in row["adjacent"])
        assert row["descriptors_matched"] <= sum(r["mutual_sift"] for r in evidence.values())
    assert all(sha256(path) == digest for path, digest in frozen.items())
    (phone / "survey.json").write_text('{"metres_per_unit": 1.0}')
    with pytest.raises(ValueError, match="prepare-video"):
        check_views(movie, phone, tmp_path / "invalid", capture=fit / "capture")
    with (fit / "capture" / "features.db").open("ab") as output:
        output.write(b"change")
    with pytest.raises(ValueError, match="triangulation changed"):
        check_views(movie, fit, tmp_path / "stale")
    index_path = fit / "capture" / "cameras.json"
    partial = json.loads(index_path.read_bytes())
    del partial["views"][rejected]
    index_path.write_text(json.dumps(partial))
    with pytest.raises(ValueError, match="Sparse solution and camera index disagree"):
        prepare(
            fit / "capture", None, tmp_path / "mixed", calibration=Calibration(anchors=plan.anchors)
        )
