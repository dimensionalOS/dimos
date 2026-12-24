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

"""Register reserved camera views against a frozen metric survey, without bundle adjustment."""

from __future__ import annotations

from collections import Counter
from contextlib import closing
import importlib
import json
from pathlib import Path
import shutil
import sqlite3
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.alignment import Alignment
from dimos.perception.survey.calibration import PhotoSet
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.planes import cameras
from dimos.perception.survey.prepare import arc_camera, basis_hashes
from dimos.perception.survey.video import Clip, extract_views, sha256, thumbnail


def _descriptors(db: sqlite3.Connection, image_id: int) -> NDArray[np.uint8]:
    # Database.open() in COLMAP changes even an existing file's SQLite header.
    # Read the pinned COLMAP SIFT descriptor table without modifying the fit.
    rows, cols, raw = db.execute(
        "SELECT rows, cols, data FROM descriptors WHERE image_id=?", (image_id,)
    ).fetchone()
    return np.frombuffer(raw, np.uint8).reshape(rows, cols)


def _localize(
    pc: Any,
    image: Path,
    references: list[Any],
    model: Any,
    database: sqlite3.Connection,
    extractor: Any,
    matcher: cv2.BFMatcher,
) -> tuple[CameraView | None, dict[str, Any]]:
    keypoints, descriptors = extractor.extract_from_uint8_array(
        cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    )
    votes: Counter[tuple[int, int]] = Counter()
    ratio = pc.SiftMatchingOptions().max_ratio
    # Match the same SIFT descriptors in OpenCV's vectorized L2 solver.
    # Only features tied to a triangulated point can contribute to PnP.
    for reference in references:
        tracked = [(i, p.point3D_id) for i, p in enumerate(reference.points2D) if p.has_point3D()]
        if len(tracked) < 2:
            continue
        features = _descriptors(database, reference.image_id)[[i for i, _ in tracked]]
        for best, other in matcher.knnMatch(descriptors.data, features, k=2):
            if best.distance < ratio * other.distance:
                votes[best.queryIdx, tracked[best.trainIdx][1]] += 1

    # One vote per feature and landmark in PnP. Observations seen in several
    # reference images take precedence over ambiguous single-view matches.
    pixels: dict[int, tuple[float, float]] = {}
    used = set()
    for (idx, landmark), _ in votes.most_common():
        if idx not in used and landmark not in pixels:
            used.add(idx)
            feature = keypoints[idx]
            pixels[landmark] = feature.x, feature.y

    report = {
        "references": [r.name for r in references],
        "matches": len(pixels),
        "status": "unregistered",
    }
    if len(pixels) < 3:
        return None, report
    xy = np.array(list(pixels.values()))
    xyz = np.array([model.point3D(k).xyz for k in pixels])
    camera = references[0].camera
    options = pc.AbsolutePoseEstimationOptions()
    options.ransac.max_error = 3.0
    options.ransac.random_seed = 218
    estimate = pc.estimate_and_refine_absolute_pose(xy, xyz, camera, options)
    if estimate is None:
        return None, report
    inliers = np.asarray(estimate["inlier_mask"], dtype=bool)
    pose = estimate["cam_from_world"]
    projection = camera.img_from_cam(pose * xyz[inliers])
    error = np.linalg.norm(projection - xy[inliers], axis=1)
    area = cv2.contourArea(cv2.convexHull(xy[inliers].astype(np.float32)))
    report.update(
        status="registered",
        inliers=int(inliers.sum()),
        median_px=float(np.median(error)),
        p95_px=float(np.percentile(error, 95)),
        image_fraction=area / (camera.width * camera.height),
    )
    return CameraView(
        center=pose.inverse().translation.tolist(),
        camera_from_world=pose.rotation.matrix().tolist(),
        intrinsics=camera.params.tolist(),
        width=camera.width,
        height=camera.height,
    ), report


def check_views(
    video: Path,
    survey: Path,
    output: Path,
    *,
    capture: Path | None = None,
    neighbors: int = 6,
) -> dict[str, Any]:
    """Localize the previously excluded intervals. Return every failure alongside the poses.

    Each query uses fit images only. The known lens, 3D tracks, fit poses and
    LiDAR similarity are fixed. Keep this output out of further authoring.
    """
    folder = capture or survey / "capture"
    fit = Clip.model_validate_json((folder / "clip.json").read_bytes())
    if not fit.excluded:
        raise ValueError("No reserved intervals. Supply --exclude before registering the video.")
    source = json.loads((survey / "survey.json").read_bytes())
    photos = PhotoSet.load(folder, survey / "photos.json")
    photos.frames(folder)
    reconstruction = cameras(folder)
    if (
        sha256(survey / "photos.json") != source["photos_sha256"]
        or basis_hashes(folder, reconstruction.model_id) != source["basis_sha256"]
    ):
        raise ValueError("Frozen camera fit or triangulation changed")
    transform = Alignment.model_validate(source["alignment"]["lidar_from_sfm"])
    output.mkdir(parents=True, exist_ok=False)
    target = output / "capture"
    reserved = extract_views(
        video,
        target,
        hz=fit.requested_hz,
        max_size=max(fit.width, fit.height),
        include=fit.excluded,
    )
    if reserved.sha256 != fit.sha256:
        raise ValueError("The review needs the original video used for the fit")
    fit_bytes = {frame.sha256 for frame in fit.frames}
    if any(frame.sha256 in fit_bytes for frame in reserved.frames):
        raise ValueError("A reserved frame repeats a fit image")

    pc = importlib.import_module("pycolmap")
    model = pc.Reconstruction(folder / "sparse" / str(reconstruction.model_id))
    registered = sorted((model.image(i) for i in model.reg_image_ids()), key=lambda im: im.name)
    thumbnails = np.stack([thumbnail(folder / "images" / im.name) for im in registered])
    extractor = pc.FeatureExtractor.create(device=pc.Device.cpu)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    checks: dict[str, CameraView] = {}
    results: dict[str, Any] = {}
    uri = (folder / "features.db").resolve().as_uri() + "?mode=ro&immutable=1"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        for frame in reserved.frames:
            image = target / "images" / frame.image
            distance = np.linalg.norm(thumbnails - thumbnail(image), axis=1)
            refs = [registered[i] for i in np.argsort(distance)[:neighbors]]
            view, results[frame.image] = _localize(pc, image, refs, model, db, extractor, matcher)
            if view is not None:
                checks[frame.image] = arc_camera(
                    transform.camera(view), frame.frame_index, source["alignment"].get("arcs", [])
                )

    # A review folder also contains the fit views for stereo comparisons.
    for frame in fit.frames:
        shutil.copyfile(folder / "images" / frame.image, target / "images" / frame.image)
    shutil.copyfile(folder / "cameras.json", target / "cameras.json")
    clip = fit.model_copy(
        update={
            "frames": tuple(sorted((*fit.frames, *reserved.frames), key=lambda f: f.frame_index)),
            "excluded": (),
        }
    )
    (target / "clip.json").write_text(clip.model_dump_json(indent=2))
    reviewed = PhotoSet(
        clip_sha256=sha256(target / "clip.json"),
        camera_sha256=photos.camera_sha256,
        frame=photos.frame,
        views=photos.views | checks,
        fit=photos.fit,
        check=tuple(checks),
    )
    (output / "photos.json").write_text(reviewed.model_dump_json(indent=2) + "\n")
    report = dict(
        survey_sha256=sha256(survey / "survey.json"),
        photos_sha256=sha256(output / "photos.json"),
        reserved=fit.excluded,
        registered=len(checks),
        requested=len(reserved.frames),
        views=results,
    )
    (output / "registration.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report
